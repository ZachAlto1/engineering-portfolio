# Supersonic G80 rocket

A 305 g, 530 mm minimum-diameter rocket designed to pass **Mach 1 and one mile** on a single commercial AeroTech G80 motor, carrying a custom flight logger to measure how well the predictions hold up.

**Team:** Zachary Alto, Kevin Jiang, Reed Totherow

**Status (December 2026):** design v1.6 frozen and signed off. Manufacturing and ground testing come next. **It has not flown yet, and the firmware compiles but has not been run on the board. Every performance number below is a prediction.**

![Vehicle layout](images/vehicle_layout.png)

## Predicted performance

| Quantity (nominal, OpenRocket) | Predicted | Requirement |
|---|---|---|
| Apogee | 1,750 m | at least 1,609 m (1 mile) |
| Maximum speed | 363.9 m/s, Mach 1.07 | at least 343 m/s, Mach 1 |
| Minimum static margin in flight | 1.74 cal | at least 1.0 cal |
| Maximum acceleration | 33.3 g | sensor range ±200 g |
| Fin flutter speed, beveled fins | 622 m/s | at least 1.5 × maximum speed |

![Predicted flight](images/predicted_flight.png)

## Engineering highlights

- **Mass is the binding constraint.** Each extra gram costs about 0.85 m/s of peak speed. In the defined worst case (unbeveled fins, heavy nose, 4.5 m/s wind) the rocket still reaches 343.7 m/s, only 0.7 m/s above the goal, so every part is weighed before assembly.
- **Independent check on stability.** A Barrowman hand calculation puts the subsonic center of pressure at 411.0 mm, matching OpenRocket.
- **Fly-away rail guide.** Fixed rail buttons would cost 128 m of apogee and 11 m/s, so a 3D-printed guide drops off after the rail.
- **Dual-core avionics.** One RP2040 core samples a ±200 g accelerometer at 400 Hz and a barometer at 50 Hz; the other writes to microSD, so card delays cannot interrupt sampling.
- **Transonic data handling.** The analysis ignores the barometer above Mach 0.6, where shock waves near the vent holes corrupt pressure, and gets peak Mach from the integrated accelerometer.

![Avionics bay](images/avionics_bay.png)

## What is in this folder

| Folder | Contents |
|---|---|
| [`docs/`](docs/) | Full development plan: requirements, design, simulation, build and test procedures |
| [`firmware/`](firmware/) | Arduino (RP2040) flight-logger source |
| [`matlab/`](matlab/) | Log reader, accelerometer calibration, flight analysis |
| [`openrocket/`](openrocket/) | Simulation files, v1.0 to v1.3 (v1.3 is the frozen design) |
| [`cad/`](cad/) | STEP and STL files for the printed parts |

## Try the flight analysis

The example logs are **synthetic**, generated from an earlier design's simulation (v1.1) with sensor noise and errors added, to test the software before a real flight.

```matlab
cd matlab/example
addpath('..')
cal = adxl_calibrate('FLT000.CSV');
R = analyze_flight('FLT003.CSV', 'sim', '../or_nominal.csv', 'T_air_C', 11.1);
```

Expected: apogee about 1,746 m, maximum speed about 367 m/s, Mach 1.09. Checked in GNU Octave 8.4.
