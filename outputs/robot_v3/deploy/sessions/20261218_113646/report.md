# Hanging test 20261218_113646

- hanging_test walk place=floor model=g2c build=20261217_205623 WALK vx=0.05 m/s freq=1.5 Hz clearance=0.0 m for 20.0 s, voltage stop 5.5 V, ON THE FLOOR (hand catching)
- result: FAULT after 0.99 s (see console.log)
- samples: 1448 over 29.0 s
- tracking error uses 1447 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.57 | 0.12 | 6.6 | 7.69 | 24 | 8 | 246 | 0.05 | 1.60 | 5 | 233 | 1.67 |
| left_hip_pitch | 6.86 | 0.50 | 6.7 | 7.59 | 27 | 82 | 536 | 0.53 | 3.48 | 48 | 452 | 3.57 |
| left_knee | 11.60 | 0.30 | 6.5 | 7.69 | 27 | 39 | 402 | 0.25 | 2.61 | 26 | 498 | 14.47 |
| left_ankle_pitch | 6.02 | 0.60 | 6.5 | 7.59 | 28 | 95 | 488 | 0.62 | 3.17 | 56 | 348 | 15.44 |
| right_hip_roll | 2.86 | 0.37 | 7.6 | 7.80 | 29 | 78 | 211 | 0.51 | 1.37 | 37 | 180 | 0.00 |
| right_hip_pitch | 6.57 | 0.23 | 7.0 | 7.69 | 26 | 23 | 438 | 0.15 | 2.85 | 17 | 479 | 2.60 |
| right_knee | 4.16 | 0.68 | 7.4 | 7.80 | 28 | 88 | 372 | 0.57 | 2.42 | 63 | 332 | 18.08 |
| right_ankle_pitch | 4.26 | 0.36 | 7.2 | 7.74 | 28 | 70 | 441 | 0.45 | 2.87 | 36 | 330 | 15.85 |
| tail_yaw | 6.46 | 0.15 | 6.4 | 7.50 | 26 | 4 | 540 | 0.03 | 3.51 | 4 | 462 | 3.00 |
| tail_pitch | 4.24 | 1.05 | 6.4 | 7.51 | 27 | 151 | 399 | 0.98 | 2.59 | 99 | 326 | 16.35 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.4 / 7.49 V |
| summed current mean / peak (raw) | 638 / 2372 |
| summed current mean / peak (A*, unverified) | 4.15 / 15.42 A |
