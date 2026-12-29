These two files are SYNTHETIC test data, not a real flight.

FLT003.CSV  A logger file generated from the OpenRocket v1.1 nominal flight
            (Supersonic_G80_v1.1.ork) with sensor noise, quantization, offsets,
            scale errors, a 32-bit timer wrap, a false transonic pressure error,
            and a deliberately truncated last line.
FLT000.CSV  A synthetic six-position tumble recording for adxl_calibrate.m.

Purpose: confirming that MATLAB runs the scripts before real data exists.
    cd matlab/example
    addpath('..')
    cal = adxl_calibrate('FLT000.CSV');
    R = analyze_flight('FLT003.CSV', 'sim', '../or_nominal.csv', 'T_air_C', 11.1);
Expected result: calibration PASS; apogee about 1746 m, vmax about 367 m/s,
Mach about 1.09, ejection about +0.2 s after apogee. (T_air_C = 11.1 matches the
standard atmosphere used to generate the file. The Mach number is slightly above
the sea-level OpenRocket value of 1.082 because the synthetic site is about 600 m
up, where the air is colder.)
Tested in GNU Octave 8.4 on 2026-12-13; not yet run in MATLAB.
