# Hanging test 20261215_192201

- hanging_test walk place=hang model=v3r5 build=20261215_181629 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 5.0 s, voltage stop 6.5 V
- result: FAULT after 0.93 s (see console.log)
- samples: 45 over 0.9 s
- tracking error uses 44 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.99 | 0.97 | 6.7 | 7.43 | 25 | 37 | 146 | 0.24 | 0.95 | 49 | 149 | 0.84 |
| left_hip_pitch | 4.13 | 1.58 | 6.9 | 7.46 | 26 | 73 | 165 | 0.48 | 1.07 | 87 | 180 | 0.65 |
| left_knee | 3.05 | 1.41 | 6.8 | 7.44 | 26 | 59 | 166 | 0.39 | 1.08 | 69 | 157 | 3.09 |
| left_ankle_pitch | 2.06 | 0.60 | 6.9 | 7.45 | 27 | 50 | 244 | 0.33 | 1.59 | 44 | 168 | 1.94 |
| right_hip_roll | 2.18 | 0.86 | 7.7 | 7.82 | 26 | 62 | 149 | 0.41 | 0.97 | 47 | 141 | 1.02 |
| right_hip_pitch | 5.31 | 1.58 | 7.1 | 7.59 | 25 | 93 | 225 | 0.60 | 1.46 | 95 | 260 | 0.49 |
| right_knee | 8.02 | 2.59 | 7.4 | 7.72 | 27 | 197 | 549 | 1.28 | 3.57 | 177 | 525 | 1.02 |
| right_ankle_pitch | 9.10 | 2.11 | 7.3 | 7.67 | 25 | 119 | 515 | 0.77 | 3.35 | 134 | 589 | 1.63 |
| tail_yaw | 13.45 | 3.50 | 6.5 | 7.26 | 26 | 140 | 713 | 0.91 | 4.63 | 184 | 786 | 9.50 |
| tail_pitch | 4.26 | 3.28 | 6.4 | 7.27 | 26 | 201 | 388 | 1.31 | 2.52 | 195 | 295 | 23.86 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.4 / 7.25 V |
| summed current mean / peak (raw) | 1032 / 2022 |
| summed current mean / peak (A*, unverified) | 6.71 / 13.14 A |
