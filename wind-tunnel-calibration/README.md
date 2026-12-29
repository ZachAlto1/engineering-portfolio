# Wind-tunnel calibration

**Question:** what is the true test-section speed at each fan setting, and which instrument should be trusted?

*AEE 361, Arizona State University, fall 2026.*

## Approach

- Calibrated a pressure transducer and a Scanivalve against a micromanometer using least-squares regression
- Measured test-section velocity three independent ways from 15 to 50 Hz: Pitot tube, static pressure, and pressure drop across the contraction
- Propagated instrument uncertainty through every velocity

## Results

| Instrument | Calibration (Pa) | R² |
|---|---|---|
| Pressure transducer | P = 1329.49 V − 18.27 | 0.9995 |
| Scanivalve | P = −635.94 V − 38.77 | 0.9974 |

![Pressure transducer calibration](images/transducer_calibration.png)

![Velocity against fan setting](images/velocity_vs_setting.png)

- The Pitot and contraction methods agree closely: 44.37 and 44.44 m/s at 50 Hz.
- The Scanivalve method was the outlier, reading 29.5 m/s at 30 Hz where the others gave about 25. Its high R² did not prevent that, which is why the independent cross-check matters.

**Tools:** MATLAB, Pitot-static probe, Scanivalve, micromanometer, pressure transducer
