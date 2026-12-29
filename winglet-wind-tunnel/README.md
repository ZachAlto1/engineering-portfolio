# Winglet wind-tunnel study

**Question:** how do winglet location, size, and cant angle change the lift and drag of a low-aspect-ratio wing, and which design is best?

*AEE 361, Arizona State University, fall 2026. Testing was done with a lab team, and the force data were pooled across lab sections. The analysis and report are mine.*

**[Full report and MATLAB code](https://github.com/ZachAlto1/Airfoil_Force_Analysis)**

## Approach

- Eppler 212 wing (chord 0.1397 m, aspect ratio 1.09), bare and with nine winglet configurations
- Force-balance sweeps from about −16° to 19° at Re = 150,000 and 300,000
- 32 runs from 16 lab sessions, with tunnel-off readings subtracted to remove model weight
- Uncertainty combines instrument error with the scatter between sessions

## Results at Re = 300,000

| | Bare wing | 60° winglet | Change |
|---|---|---|---|
| Lift-curve slope (1/rad) | 1.348 | 1.925 | +43% |
| C<sub>D</sub> at C<sub>L</sub> = 0.4 | 0.0809 | 0.0601 | −26% |
| Zero-lift drag C<sub>D,0</sub> | 0.0115 | 0.0164 | +43% |
| Maximum L/D | 7.48 | 7.69 | within uncertainty |

![Drag polars by winglet angle](images/drag_polar_angle_Re300k.png)

**Selected design: the 60° winglet.** Winglets add profile drag, so they cost drag at low lift and save it at high lift. Every configuration beat the bare wing at C<sub>L</sub> = 0.4, by 12 to 26%.

The front and middle positions outperformed the rear one, the opposite of the transonic guidance from Whitcomb's work. That guidance avoids high local speeds on the wing's upper surface, which is not a concern at these low speeds.

![Drag polars by winglet location](images/drag_polar_location_Re300k.png)

![Lift curves by winglet angle](images/lift_curve_angle_Re300k.png)

## Limits

- The bare wing was tested in one session, so its uncertainty leaves out session-to-session scatter.
- Differences in maximum L/D were within measurement error, so the choice rests on drag at moderate and high lift.

**Tools:** MATLAB, force balance, LabVIEW data acquisition, LaTeX
