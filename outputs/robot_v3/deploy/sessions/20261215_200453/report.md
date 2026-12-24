# Hanging test 20261215_200453

- hanging_test walk place=floor model=v3r5 build=20261215_195652 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 10.0 s, voltage stop 6.5 V, ON THE FLOOR (hand catching)
- result: FAULT after 0.93 s (see console.log)
- samples: 660 over 13.2 s
- tracking error uses 659 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 3.01 | 0.41 | 6.3 | 7.58 | 27 | 73 | 326 | 0.48 | 2.12 | 39 | 226 | 0.68 |
| left_hip_pitch | 3.36 | 0.33 | 6.6 | 7.59 | 27 | 58 | 208 | 0.38 | 1.35 | 32 | 187 | 0.34 |
| left_knee | 5.62 | 0.84 | 6.3 | 7.58 | 28 | 129 | 381 | 0.84 | 2.48 | 77 | 390 | 3.14 |
| left_ankle_pitch | 2.38 | 0.39 | 6.4 | 7.58 | 29 | 65 | 245 | 0.42 | 1.59 | 37 | 165 | 2.58 |
| right_hip_roll | 2.40 | 0.90 | 7.7 | 7.90 | 28 | 153 | 237 | 0.99 | 1.54 | 84 | 162 | 1.08 |
| right_hip_pitch | 4.68 | 0.36 | 6.9 | 7.69 | 27 | 52 | 401 | 0.34 | 2.61 | 34 | 365 | 0.75 |
| right_knee | 4.16 | 0.84 | 7.4 | 7.79 | 28 | 118 | 182 | 0.77 | 1.18 | 75 | 152 | 0.01 |
| right_ankle_pitch | 5.41 | 0.59 | 7.1 | 7.69 | 28 | 101 | 289 | 0.66 | 1.88 | 55 | 280 | 1.89 |
| tail_yaw | 9.08 | 0.24 | 6.1 | 7.48 | 26 | 6 | 328 | 0.04 | 2.13 | 7 | 408 | 14.56 |
| tail_pitch | 5.22 | 1.16 | 5.9 | 7.57 | 26 | 162 | 778 | 1.05 | 5.06 | 107 | 716 | 23.20 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 5.9 / 7.48 V |
| summed current mean / peak (raw) | 919 / 2311 |
| summed current mean / peak (A*, unverified) | 5.97 / 15.02 A |
