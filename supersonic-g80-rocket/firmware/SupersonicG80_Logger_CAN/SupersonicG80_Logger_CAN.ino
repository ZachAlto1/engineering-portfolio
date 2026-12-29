/*
  Supersonic G80 flight logger  -  firmware v1.0
  ------------------------------------------------
  Board : Adafruit RP2040 CAN Bus Feather (product 5724)
          + Adafruit microSD SPI/SDIO breakout (product 4682) on the header SPI pins
  Core  : Earle Philhower "Raspberry Pi Pico/RP2040" Arduino core
          (Board Manager URL:
           https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json)
          Tools > Board > "Adafruit Feather RP2040 CAN"
  Libs  : Adafruit ADXL375, Adafruit ADXL343, Adafruit BMP5xx,
          Adafruit BusIO, Adafruit Unified Sensor (Library Manager).
          SdFat is bundled with the core - do NOT install a second SdFat.

  microSD breakout wiring (SPI = RP2040 spi1, shared with the on-board MCP25625
  CAN controller, which this firmware holds deselected and in reset):
    breakout 3V  -> Feather 3V          breakout GND -> Feather GND
    breakout CLK -> Feather SCK (GPIO14) breakout SI  -> Feather MO (GPIO15)
    breakout SO  -> Feather MI (GPIO8)   breakout CS  -> Feather D10 (GPIO10)

  Sensors (both on the STEMMA QT / I2C1 bus, GPIO2 = SDA, GPIO3 = SCL):
    ADXL375  +/-200 g accelerometer, I2C 0x53, 400 Hz output data rate (200 Hz bandwidth = Nyquist of the 400 Hz sampling)
    BMP580   barometer, I2C 0x47 or 0x46 (auto-detected), 50 Hz, OSR P16/T2

  Architecture:
    Core 1 : reads the sensors on a fixed 2.5 ms (400 Hz) schedule and pushes
             fixed-size samples into a lock-free queue. Core 1 never touches
             the SD card, so SD write stalls cannot delay sampling.
    Core 0 : pops samples, writes CSV lines to the microSD card, syncs the
             file every second, and drives the status LED.

  Logging starts at power-on and runs until power is removed. There is no
  launch detection to get wrong. Each power-up creates a new file FLT000.CSV,
  FLT001.CSV, ... A 100 mAh battery at the measured current gives the
  runtime written in the build instructions (measure it - Phase 4.c).

  Status LED (red LED next to USB, GPIO13):
    1 short blink per second  = logging OK
    rapid blinking (10 Hz)    = SD card error (no card / cannot create file)
    2 blinks, pause           = accelerometer not found
    3 blinks, pause           = barometer not found
    solid on                  = sample queue overflowed at least once (data gap)
  DO NOT FLY unless the LED shows 1 short blink per second.
*/

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SdFat.h>
#include <Adafruit_ADXL375.h>
#include <Adafruit_BMP5xx.h>
#include <pico/util/queue.h>

// ---------------- configuration ----------------
static const char*    FW_VERSION      = "1.0";
static const uint32_t SAMPLE_PERIOD_US = 2500;   // 400 Hz accelerometer sampling
static const uint32_t BARO_EVERY_N     = 8;      // 400/8 = 50 Hz barometer reads (sensor ODR 50 Hz)
static const uint32_t I2C_CLOCK_HZ     = 400000; // ADXL375 max I2C clock (datasheet Table 14)
static const uint32_t SYNC_PERIOD_MS   = 1000;   // flush file to card every second
static const uint8_t  ADXL375_ADDR     = 0x53;
static const uint8_t  ADXL_REG_DATA_FORMAT = 0x31;
static const uint8_t  ADXL_DATA_FORMAT_VAL = 0x0B; // D3,D1,D0 = 1 (fixed per datasheet), right-justified
static const int      QUEUE_DEPTH      = 4096;   // 4096 x 20 B = 80 kB = 10 s of buffering
static const uint8_t  SD_CS_PIN        = 10;     // D10 = GPIO10 -> breakout CS
static const uint32_t SD_SPI_HZ        = SD_SCK_MHZ(12); // conservative for hand-wired leads

// ---------------- shared data ----------------
struct Sample {
  uint32_t t_us;        // micros() at accelerometer read
  int16_t  ax, ay, az;  // raw ADXL375 counts (49 mg/LSB nominal)
  uint16_t flags;       // bit0 new baro value, bit1 accel read error, bit2 baro read error
  float    p_Pa;        // last barometer pressure, Pa
  float    T_C;         // last barometer temperature, deg C
};
static_assert(sizeof(Sample) == 20, "Sample must be 20 bytes");

static queue_t sampleQueue;
static volatile bool     sensorsReady = false;  // core1 -> core0
static volatile bool     accelOK = false, baroOK = false;
static volatile uint8_t  baroAddr = 0;
static volatile uint32_t droppedSamples = 0;    // written by core1 only
static volatile bool     startSampling = false; // core0 -> core1

Adafruit_ADXL375 accel(12345, &Wire);
Adafruit_BMP5xx  baro;

SdFs   sd;
FsFile logFile;
bool   sdOK = false;
char   fileName[16];

// ---------------- core 0 : SD + LED ----------------
static void blinkPattern(uint8_t n) {           // n blinks then a pause (blocking; error states only)
  for (uint8_t i = 0; i < n; i++) { digitalWrite(PIN_LED, HIGH); delay(150); digitalWrite(PIN_LED, LOW); delay(150); }
  delay(800);
}

static bool openNewLogFile() {
  for (int i = 0; i < 1000; i++) {
    snprintf(fileName, sizeof(fileName), "FLT%03d.CSV", i);
    if (!sd.exists(fileName)) {
      return logFile.open(fileName, O_WRONLY | O_CREAT | O_EXCL);
    }
  }
  return false;
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);
  Serial.begin(115200);                         // USB serial for bench tests; never waited on

  queue_init(&sampleQueue, sizeof(Sample), QUEUE_DEPTH);

  // The on-board MCP25625 CAN controller shares the SPI bus. Keep it off the bus:
  pinMode(PIN_CAN_CS, OUTPUT);      digitalWrite(PIN_CAN_CS, HIGH);      // GPIO19: deselected
  pinMode(PIN_CAN_RESET, OUTPUT);   digitalWrite(PIN_CAN_RESET, LOW);    // GPIO18: held in reset
  pinMode(PIN_CAN_STANDBY, OUTPUT); digitalWrite(PIN_CAN_STANDBY, HIGH); // GPIO16: transceiver standby
  pinMode(NEOPIXEL_POWER, OUTPUT);  digitalWrite(NEOPIXEL_POWER, LOW);   // GPIO20: NeoPixel unpowered
  pinMode(SD_CS_PIN, OUTPUT);       digitalWrite(SD_CS_PIN, HIGH);

  // microSD breakout: SPI object = RP2040 spi1 on GPIO14 (SCK) / GPIO15 (MOSI) / GPIO8 (MISO)
  SdSpiConfig sdCfg(SD_CS_PIN, DEDICATED_SPI, SD_SPI_HZ, &SPI);
  sdOK = sd.begin(sdCfg) && openNewLogFile();

  // wait for core 1 to finish sensor setup (max 3 s)
  uint32_t t0 = millis();
  while (!sensorsReady && millis() - t0 < 3000) { delay(1); }

  if (sdOK) {
    logFile.printf("# Supersonic G80 logger v%s\n", FW_VERSION);
    logFile.printf("# accel ADXL375 addr 0x%02X ok=%d ODR 400 Hz, raw counts, 49 mg/LSB nominal\n", ADXL375_ADDR, accelOK);
    logFile.printf("# baro BMP580 addr 0x%02X ok=%d ODR 50 Hz OSR_P 16x OSR_T 2x IIR coeff 1\n", baroAddr, baroOK);
    logFile.printf("# sample period %lu us, baro every %lu samples\n", (unsigned long)SAMPLE_PERIOD_US, (unsigned long)BARO_EVERY_N);
    logFile.println("t_us,ax_raw,ay_raw,az_raw,flags,p_Pa,T_C,dropped");
    logFile.sync();
  }
  Serial.printf("SD %s file %s | accel %s | baro %s (0x%02X)\n",
                sdOK ? "OK" : "FAIL", sdOK ? fileName : "-",
                accelOK ? "OK" : "FAIL", baroOK ? "OK" : "FAIL", baroAddr);
  digitalWrite(PIN_LED, LOW);
  startSampling = true;                         // release core 1
}

void loop() {
  static char line[96];
  static uint32_t lastSync = 0, lastBlink = 0, lastPrint = 0;
  static uint32_t lines = 0;
  static Sample last = {0, 0, 0, 0, 0, NAN, NAN};
  Sample s;
  bool healthy = sdOK && accelOK && baroOK;

  if (!sdOK || !accelOK || !baroOK) {           // error states: keep signalling, never "OK" blink
    if (!sdOK)          { digitalWrite(PIN_LED, (millis() / 50) & 1); }
    else if (!accelOK)  { blinkPattern(2); }
    else                { blinkPattern(3); }
    // still write whatever data exists so a partial failure is visible in the file
    if (!sdOK) { while (queue_try_remove(&sampleQueue, &s)) {} return; }
  }

  // drain the queue in batches
  int n = 0;
  while ((n < 64 || !healthy) && queue_try_remove(&sampleQueue, &s)) {
    last = s;
    int len = snprintf(line, sizeof(line), "%lu,%d,%d,%d,%u,%.1f,%.2f,%lu\n",
                       (unsigned long)s.t_us, s.ax, s.ay, s.az, s.flags,
                       s.p_Pa, s.T_C, (unsigned long)droppedSamples);
    logFile.write(line, len);
    n++; lines++;
  }

  uint32_t now = millis();
  if (now - lastSync >= SYNC_PERIOD_MS) {       // make data durable once per second
    logFile.sync();
    lastSync = now;
  }
  if (accelOK && baroOK) {
    if (droppedSamples > 0) {
      digitalWrite(PIN_LED, HIGH);              // solid = data gap occurred
    } else if (now - lastBlink >= 1000) {
      lastBlink = now;
      digitalWrite(PIN_LED, HIGH);
    } else if (now - lastBlink >= 60) {
      digitalWrite(PIN_LED, LOW);
    }
  }
  if (Serial && now - lastPrint >= 500) {       // bench monitor (only when USB is connected)
    lastPrint = now;
    Serial.printf("lines %lu  ax %d ay %d az %d  p %.1f Pa  T %.2f C  dropped %lu\n",
                  (unsigned long)lines, last.ax, last.ay, last.az, last.p_Pa, last.T_C, (unsigned long)droppedSamples);
  }
}

// ---------------- core 1 : sensors ----------------
void setup1() {
  Wire.begin();                                 // CAN Feather variant: Wire = i2c1 on GPIO2/GPIO3 (STEMMA QT)
  Wire.setClock(I2C_CLOCK_HZ);

  accelOK = accel.begin(ADXL375_ADDR);
  if (accelOK) {
    accel.writeRegister(ADXL_REG_DATA_FORMAT, ADXL_DATA_FORMAT_VAL);
    accel.setDataRate(ADXL3XX_DATARATE_400_HZ); // bandwidth 200 Hz = Nyquist of 400 Hz sampling (limits aliasing)
  }

  // BMP580: library begin() configures normal mode, 50 Hz, OSR P16/T2, IIR 1
  // (OSR16/OSR2 allows up to 80 Hz per BMP580 datasheet Table 7).
  if (baro.begin(0x47, &Wire))      { baroOK = true; baroAddr = 0x47; }
  else if (baro.begin(0x46, &Wire)) { baroOK = true; baroAddr = 0x46; }

  sensorsReady = true;
  while (!startSampling) { tight_loop_contents(); }
}

void loop1() {
  static uint32_t next = micros();
  static uint32_t k = 0;
  static float p = NAN, T = NAN;
  Sample s;

  // fixed-rate schedule; if we ever fall behind, resynchronise instead of bursting
  while ((int32_t)(micros() - next) < 0) { tight_loop_contents(); }
  if ((int32_t)(micros() - next) > (int32_t)SAMPLE_PERIOD_US) next = micros();
  next += SAMPLE_PERIOD_US;

  s.t_us = micros();
  s.flags = 0;
  int16_t x = 0, y = 0, z = 0;
  if (accelOK && accel.getXYZ(x, y, z)) { s.ax = x; s.ay = y; s.az = z; }
  else { s.ax = s.ay = s.az = 0; s.flags |= 0x2; }

  if (baroOK && (k % BARO_EVERY_N) == 0) {
    if (baro.performReading()) { p = baro.pressure * 100.0f; T = baro.temperature; s.flags |= 0x1; }
    else { s.flags |= 0x4; }
  }
  s.p_Pa = p; s.T_C = T;
  k++;

  if (!queue_try_add(&sampleQueue, &s)) { droppedSamples = droppedSamples + 1; }
}
