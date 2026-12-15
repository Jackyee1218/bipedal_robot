# Hanging test 20261215_215035

- hanging_test walk place=floor model=v3r5 build=20261215_211651 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 10.0 s, voltage stop 5.5 V, heading_error=0, ON THE FLOOR (hand catching)
- result: stopped: FAULT while standing (see console.log)
- samples: 1309 over 26.2 s
- tracking error uses 1273 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 4.35 | 0.64 | 6.5 | 7.47 | 26 | 53 | 484 | 0.35 | 3.15 | 42 | 366 | 0.83 |
| left_hip_pitch | 5.58 | 0.41 | 6.7 | 7.48 | 27 | 26 | 327 | 0.17 | 2.13 | 25 | 290 | 1.05 |
| left_knee | 5.24 | 0.79 | 6.6 | 7.51 | 29 | 57 | 451 | 0.37 | 2.93 | 53 | 399 | 3.40 |
| left_ankle_pitch | 5.28 | 0.70 | 6.6 | 7.47 | 30 | 82 | 594 | 0.54 | 3.86 | 56 | 433 | 2.22 |
| right_hip_roll | 4.96 | 0.98 | 7.5 | 7.72 | 29 | 118 | 499 | 0.77 | 3.24 | 77 | 424 | 1.24 |
| right_hip_pitch | 3.36 | 0.46 | 6.9 | 7.58 | 27 | 38 | 249 | 0.25 | 1.62 | 34 | 232 | 0.48 |
| right_knee | 8.54 | 0.77 | 7.3 | 7.66 | 29 | 65 | 1013 | 0.42 | 6.58 | 53 | 771 | 1.04 |
| right_ankle_pitch | 9.20 | 0.64 | 6.9 | 7.57 | 29 | 63 | 719 | 0.41 | 4.67 | 50 | 674 | 1.84 |
| tail_yaw | 11.87 | 1.85 | 6.4 | 7.37 | 26 | 58 | 548 | 0.38 | 3.56 | 87 | 898 | 16.97 |
| tail_pitch | 7.48 | 0.71 | 6.3 | 7.42 | 27 | 68 | 459 | 0.44 | 2.98 | 51 | 386 | 23.65 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.3 / 7.36 V |
| summed current mean / peak (raw) | 628 / 2798 |
| summed current mean / peak (A*, unverified) | 4.09 / 18.19 A |
