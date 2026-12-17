# Hanging test 20261217_210855

- hanging_test walk place=floor model=g2c build=20261217_205623 WALK vx=0.05 m/s freq=1.5 Hz clearance=0.0 m for 10.0 s, voltage stop 6.5 V, ON THE FLOOR (hand catching)
- result: FAULT after 0.99 s (see console.log)
- samples: 527 over 10.6 s
- tracking error uses 526 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.66 | 0.25 | 6.5 | 7.56 | 29 | 40 | 205 | 0.26 | 1.33 | 23 | 204 | 1.62 |
| left_hip_pitch | 5.12 | 0.47 | 6.6 | 7.57 | 29 | 73 | 264 | 0.48 | 1.72 | 43 | 260 | 3.59 |
| left_knee | 11.88 | 0.73 | 6.5 | 7.56 | 28 | 88 | 409 | 0.57 | 2.66 | 58 | 537 | 14.45 |
| left_ankle_pitch | 6.13 | 0.48 | 6.5 | 7.57 | 29 | 70 | 754 | 0.46 | 4.90 | 45 | 644 | 15.54 |
| right_hip_roll | 2.61 | 0.33 | 7.8 | 7.93 | 30 | 64 | 190 | 0.42 | 1.23 | 32 | 126 | 0.00 |
| right_hip_pitch | 3.99 | 0.29 | 6.8 | 7.67 | 28 | 34 | 299 | 0.22 | 1.94 | 27 | 225 | 2.69 |
| right_knee | 4.03 | 0.51 | 7.6 | 7.79 | 28 | 63 | 428 | 0.41 | 2.78 | 45 | 299 | 18.17 |
| right_ankle_pitch | 3.58 | 0.56 | 6.9 | 7.67 | 29 | 89 | 268 | 0.58 | 1.74 | 51 | 236 | 15.89 |
| tail_yaw | 6.46 | 0.28 | 6.4 | 7.45 | 29 | 9 | 254 | 0.06 | 1.65 | 10 | 297 | 2.13 |
| tail_pitch | 4.24 | 1.16 | 6.4 | 7.46 | 30 | 164 | 306 | 1.07 | 1.99 | 106 | 332 | 16.30 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.4 / 7.45 V |
| summed current mean / peak (raw) | 695 / 1857 |
| summed current mean / peak (A*, unverified) | 4.52 / 12.07 A |
