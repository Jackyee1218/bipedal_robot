# Hanging test 20261217_205815

- hanging_test walk place=hang model=g2c build=20261217_205623 WALK vx=0.05 m/s freq=1.5 Hz clearance=0.0 m for 1.0 s, voltage stop 6.5 V
- result: WALK 1.0 s done, STAND
- samples: 131 over 2.6 s
- tracking error uses 131 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.99 | 0.52 | 7.0 | 7.64 | 26 | 29 | 190 | 0.19 | 1.23 | 30 | 152 | 1.48 |
| left_hip_pitch | 4.57 | 0.74 | 7.2 | 7.66 | 27 | 36 | 215 | 0.23 | 1.40 | 43 | 289 | 3.48 |
| left_knee | 12.14 | 1.51 | 7.0 | 7.64 | 28 | 53 | 516 | 0.34 | 3.35 | 73 | 514 | 14.32 |
| left_ankle_pitch | 6.15 | 1.03 | 7.1 | 7.69 | 28 | 56 | 313 | 0.36 | 2.03 | 62 | 355 | 15.29 |
| right_hip_roll | 2.57 | 0.46 | 7.8 | 7.96 | 28 | 29 | 222 | 0.19 | 1.44 | 25 | 188 | 0.00 |
| right_hip_pitch | 3.52 | 0.59 | 7.4 | 7.76 | 27 | 31 | 235 | 0.20 | 1.53 | 32 | 191 | 2.72 |
| right_knee | 10.90 | 1.31 | 7.6 | 7.87 | 27 | 74 | 623 | 0.48 | 4.05 | 72 | 602 | 18.28 |
| right_ankle_pitch | 5.48 | 1.20 | 7.5 | 7.78 | 27 | 58 | 465 | 0.38 | 3.02 | 71 | 442 | 15.73 |
| tail_yaw | 6.81 | 1.32 | 6.9 | 7.52 | 28 | 79 | 425 | 0.51 | 2.76 | 81 | 433 | 1.97 |
| tail_pitch | 4.15 | 1.32 | 6.9 | 7.57 | 28 | 105 | 342 | 0.68 | 2.22 | 96 | 276 | 16.23 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.9 / 7.52 V |
| summed current mean / peak (raw) | 550 / 2011 |
| summed current mean / peak (A*, unverified) | 3.57 / 13.07 A |
