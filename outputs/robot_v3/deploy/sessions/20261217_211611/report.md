# Hanging test 20261217_211611

- hanging_test walk place=floor model=v3r5 build=20261215_211651 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 30.0 s, voltage stop 5.5 V, heading_error=0, ON THE FLOOR (hand catching)
- result: WALK 30.0 s done, STAND
- samples: 2185 over 43.7 s
- tracking error uses 2185 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 3.95 | 1.12 | 6.2 | 7.33 | 33 | 82 | 355 | 0.53 | 2.31 | 71 | 295 | 0.74 |
| left_hip_pitch | 8.33 | 0.68 | 6.5 | 7.43 | 30 | 55 | 340 | 0.36 | 2.21 | 48 | 388 | 0.85 |
| left_knee | 6.30 | 1.48 | 6.2 | 7.34 | 31 | 119 | 591 | 0.77 | 3.84 | 101 | 485 | 3.47 |
| left_ankle_pitch | 4.89 | 0.84 | 6.3 | 7.39 | 31 | 54 | 294 | 0.35 | 1.91 | 53 | 314 | 2.38 |
| right_hip_roll | 4.03 | 1.15 | 7.7 | 7.87 | 34 | 87 | 420 | 0.57 | 2.73 | 77 | 324 | 1.03 |
| right_hip_pitch | 4.23 | 0.68 | 6.7 | 7.54 | 30 | 66 | 256 | 0.43 | 1.66 | 52 | 230 | 0.52 |
| right_knee | 8.12 | 1.44 | 7.4 | 7.75 | 32 | 138 | 687 | 0.90 | 4.47 | 105 | 612 | 0.90 |
| right_ankle_pitch | 6.82 | 0.79 | 6.9 | 7.57 | 30 | 49 | 346 | 0.32 | 2.25 | 47 | 586 | 3.81 |
| tail_yaw | 12.36 | 3.30 | 6.1 | 7.21 | 32 | 107 | 540 | 0.70 | 3.51 | 163 | 835 | 15.30 |
| tail_pitch | 9.44 | 1.07 | 5.8 | 7.27 | 33 | 110 | 576 | 0.71 | 3.74 | 83 | 792 | 23.24 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 5.8 / 7.21 V |
| summed current mean / peak (raw) | 867 / 2159 |
| summed current mean / peak (A*, unverified) | 5.64 / 14.03 A |
