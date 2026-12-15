# Hanging test 20261215_174837

- hanging_test walk place=floor model=v3r5 build=20261215_172813 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 20.0 s, voltage stop 6.5 V, ON THE FLOOR (hand catching)
- result: WALK 20.0 s done, STAND
- samples: 2108 over 42.1 s
- tracking error uses 2108 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak |
|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.51 | 0.65 | 6.7 | 7.28 | 31 | 51 | 274 | 0.33 | 1.78 | 44 | 199 |
| left_hip_pitch | 2.81 | 0.49 | 6.8 | 7.27 | 31 | 41 | 278 | 0.27 | 1.81 | 34 | 223 |
| left_knee | 3.83 | 0.64 | 6.7 | 7.29 | 32 | 58 | 404 | 0.38 | 2.63 | 45 | 313 |
| left_ankle_pitch | 3.20 | 0.56 | 6.7 | 7.28 | 32 | 38 | 297 | 0.25 | 1.93 | 35 | 223 |
| right_hip_roll | 2.58 | 0.71 | 7.5 | 7.59 | 33 | 73 | 319 | 0.48 | 2.07 | 53 | 223 |
| right_hip_pitch | 2.69 | 0.48 | 7.1 | 7.45 | 31 | 60 | 296 | 0.39 | 1.92 | 40 | 210 |
| right_knee | 3.05 | 0.62 | 7.4 | 7.53 | 32 | 69 | 318 | 0.45 | 2.07 | 51 | 239 |
| right_ankle_pitch | 3.24 | 0.31 | 7.2 | 7.50 | 32 | 33 | 300 | 0.22 | 1.95 | 23 | 239 |
| tail_yaw | 3.37 | 1.29 | 6.6 | 7.18 | 31 | 55 | 268 | 0.36 | 1.74 | 69 | 241 |
| tail_pitch | 4.15 | 0.73 | 6.5 | 7.23 | 32 | 78 | 364 | 0.51 | 2.37 | 57 | 324 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.5 / 7.18 V |
| summed current mean / peak (raw) | 557 / 1610 |
| summed current mean / peak (A*, unverified) | 3.62 / 10.46 A |
