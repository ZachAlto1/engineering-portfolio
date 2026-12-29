# Airfoil drag from wake surveys

**Question:** how much drag do the NACA 0012 and NACA 4412 produce at zero lift, measured only from the momentum missing in their wakes?

*AEE 361, Arizona State University, fall 2026.*

## Approach

1. Calibrated a hot-wire anemometer against a Pitot tube with a power-law fit.
2. Traversed the wake 6.35 mm behind the trailing edge with a stepper motor.
3. Integrated the velocity deficit in MATLAB to get momentum thickness θ, then C<sub>d</sub> = 2θ/c.

![Hot-wire calibration](images/hot_wire_calibration.png)

## Results

| Airfoil | Reynolds number | θ (m) | C<sub>d</sub> |
|---|---|---|---|
| NACA 0012 | 2.17 × 10⁵ | 7.106 × 10⁻⁴ | 0.0142 |
| NACA 4412 | 2.18 × 10⁵ | 1.235 × 10⁻³ | 0.0247 |

![Wake velocity profiles: NACA 0012 left, NACA 4412 right](images/wake_profiles.png)

*Left: NACA 0012. Right: NACA 4412.*

## How far to trust it

Published values are near 0.006 for both airfoils, so these results are 2.4 and 4.1 times higher. The published tests ran at Re = 3 × 10⁶, about 14 times ours, which explains part of the gap. A hot wire this close to the trailing edge also reads speed without direction, and its calibration drifts with air temperature. Correcting for temperature and repeating the traverse would be the first improvements.

**Tools:** MATLAB, hot-wire anemometry, Pitot-static probe, stepper traverse
