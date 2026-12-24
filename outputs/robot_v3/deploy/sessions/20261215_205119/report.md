# Hanging test 20261215_205119

- hanging_test walk place=hang model=v3r5 build=20261215_195652 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 1.0 s, voltage stop 5.5 V
- result: WALK 1.0 s done, STAND
- samples: 130 over 2.6 s
- tracking error uses 130 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.99 | 0.64 | 6.4 | 7.51 | 24 | 52 | 232 | 0.33 | 1.51 | 46 | 213 | 0.73 |
| left_hip_pitch | 4.74 | 0.65 | 6.6 | 7.52 | 25 | 29 | 152 | 0.19 | 0.99 | 33 | 230 | 0.40 |
| left_knee | 3.86 | 0.75 | 6.5 | 7.58 | 25 | 53 | 351 | 0.34 | 2.28 | 53 | 308 | 3.29 |
| left_ankle_pitch | 6.12 | 0.80 | 6.2 | 7.51 | 27 | 52 | 593 | 0.34 | 3.85 | 52 | 568 | 2.65 |
| right_hip_roll | 3.16 | 0.53 | 7.6 | 7.80 | 25 | 55 | 196 | 0.36 | 1.27 | 37 | 174 | 1.00 |
| right_hip_pitch | 3.67 | 0.87 | 6.9 | 7.65 | 24 | 41 | 287 | 0.27 | 1.87 | 48 | 196 | 0.76 |
| right_knee | 4.52 | 0.89 | 7.4 | 7.79 | 24 | 63 | 515 | 0.41 | 3.35 | 59 | 410 | 0.30 |
| right_ankle_pitch | 10.94 | 0.95 | 7.1 | 7.68 | 26 | 55 | 402 | 0.36 | 2.61 | 61 | 820 | 1.86 |
| tail_yaw | 12.22 | 2.08 | 6.3 | 7.40 | 25 | 90 | 505 | 0.59 | 3.28 | 107 | 579 | 11.35 |
| tail_pitch | 6.70 | 2.04 | 6.2 | 7.43 | 24 | 129 | 454 | 0.84 | 2.95 | 134 | 602 | 23.17 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.2 / 7.39 V |
| summed current mean / peak (raw) | 620 / 2984 |
| summed current mean / peak (A*, unverified) | 4.03 / 19.40 A |
