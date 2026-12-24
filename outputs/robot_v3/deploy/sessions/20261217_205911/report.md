# Hanging test 20261217_205911

- hanging_test walk place=floor model=g2c build=20261217_205623 WALK vx=0.05 m/s freq=1.5 Hz clearance=0.0 m for 10.0 s, voltage stop 6.5 V, ON THE FLOOR (hand catching)
- result: FAULT after 5.20 s (see console.log)
- samples: 3038 over 60.8 s
- tracking error uses 3037 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 4.41 | 0.25 | 6.5 | 7.73 | 31 | 39 | 273 | 0.25 | 1.77 | 22 | 254 | 1.64 |
| left_hip_pitch | 8.02 | 0.23 | 6.6 | 7.71 | 28 | 15 | 381 | 0.10 | 2.48 | 13 | 583 | 3.63 |
| left_knee | 13.71 | 0.45 | 6.5 | 7.74 | 30 | 50 | 914 | 0.32 | 5.94 | 36 | 769 | 14.46 |
| left_ankle_pitch | 7.51 | 0.25 | 6.5 | 7.76 | 28 | 17 | 683 | 0.11 | 4.44 | 13 | 554 | 15.58 |
| right_hip_roll | 4.48 | 0.20 | 7.7 | 7.99 | 31 | 26 | 330 | 0.17 | 2.15 | 16 | 295 | 0.00 |
| right_hip_pitch | 10.12 | 0.34 | 6.8 | 7.79 | 28 | 23 | 763 | 0.15 | 4.96 | 20 | 722 | 2.58 |
| right_knee | 13.62 | 0.34 | 7.4 | 7.93 | 28 | 22 | 893 | 0.15 | 5.80 | 20 | 888 | 18.05 |
| right_ankle_pitch | 7.50 | 0.24 | 7.0 | 7.79 | 28 | 14 | 734 | 0.09 | 4.77 | 11 | 571 | 15.92 |
| tail_yaw | 7.39 | 0.38 | 6.3 | 7.60 | 30 | 32 | 621 | 0.21 | 4.04 | 26 | 614 | 2.81 |
| tail_pitch | 4.21 | 0.99 | 6.4 | 7.66 | 32 | 149 | 376 | 0.97 | 2.44 | 92 | 291 | 16.37 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.3 / 7.60 V |
| summed current mean / peak (raw) | 387 / 2755 |
| summed current mean / peak (A*, unverified) | 2.52 / 17.91 A |
