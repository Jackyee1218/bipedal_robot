# Hanging test 20261218_143533

- hanging_test walk place=floor model=g2r build=20261218_143300 WALK vx=0.05 m/s freq=1.5 Hz clearance=0.0 m for 30.0 s, voltage stop 5.5 V, ON THE FLOOR (hand catching)
- result: WALK 30.0 s done, STAND
- samples: 3183 over 63.6 s
- tracking error uses 3183 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 4.36 | 0.82 | 6.3 | 7.42 | 29 | 73 | 547 | 0.48 | 3.56 | 59 | 375 | 3.63 |
| left_hip_pitch | 5.70 | 0.85 | 6.6 | 7.50 | 28 | 67 | 410 | 0.44 | 2.67 | 57 | 456 | 4.84 |
| left_knee | 10.26 | 1.83 | 6.3 | 7.43 | 29 | 140 | 870 | 0.91 | 5.65 | 123 | 889 | 16.17 |
| left_ankle_pitch | 7.61 | 1.02 | 6.4 | 7.43 | 30 | 107 | 873 | 0.69 | 5.67 | 80 | 739 | 17.14 |
| right_hip_roll | 4.81 | 0.80 | 7.5 | 7.77 | 31 | 90 | 499 | 0.59 | 3.24 | 62 | 401 | 0.18 |
| right_hip_pitch | 4.83 | 0.84 | 6.9 | 7.58 | 28 | 72 | 513 | 0.47 | 3.33 | 58 | 384 | 0.59 |
| right_knee | 9.92 | 1.65 | 7.2 | 7.71 | 31 | 142 | 1099 | 0.92 | 7.14 | 111 | 829 | 16.13 |
| right_ankle_pitch | 7.85 | 0.83 | 7.1 | 7.60 | 30 | 86 | 965 | 0.56 | 6.27 | 65 | 792 | 17.19 |
| tail_yaw | 7.90 | 1.46 | 6.2 | 7.38 | 29 | 60 | 677 | 0.39 | 4.40 | 75 | 662 | 0.22 |
| tail_pitch | 4.01 | 0.88 | 6.3 | 7.37 | 29 | 114 | 535 | 0.74 | 3.48 | 77 | 326 | 16.70 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.2 / 7.36 V |
| summed current mean / peak (raw) | 951 / 3677 |
| summed current mean / peak (A*, unverified) | 6.18 / 23.90 A |
