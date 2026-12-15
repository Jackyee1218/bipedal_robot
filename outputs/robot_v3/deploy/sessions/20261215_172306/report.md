# Hanging test 20261215_172306

- hanging_test walk place=hang model=v3r5 build=20261215_171825 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 6.0 s, voltage stop 6.5 V
- result: FAULT after 0.13 s (see console.log)
- samples: 3 over 0.1 s
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak |
|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.05 | 0.71 | 5.0 | 6.67 | 26 | 104 | 293 | 0.68 | 1.90 | 99 | 298 |
| left_hip_pitch | 3.60 | 2.10 | 5.5 | 6.83 | 26 | 88 | 259 | 0.57 | 1.68 | 84 | 252 |
| left_knee | 33.75 | 13.12 | 5.0 | 6.67 | 27 | 284 | 761 | 1.85 | 4.95 | 279 | 782 |
| left_ankle_pitch | 30.06 | 11.34 | 5.2 | 6.73 | 28 | 206 | 518 | 1.34 | 3.37 | 196 | 517 |
| right_hip_roll | 2.34 | 0.84 | 7.3 | 7.57 | 27 | 101 | 300 | 0.66 | 1.95 | 117 | 350 |
| right_hip_pitch | 3.52 | 1.68 | 6.1 | 7.10 | 25 | 48 | 144 | 0.31 | 0.94 | 44 | 132 |
| right_knee | 33.84 | 11.35 | 6.9 | 7.37 | 26 | 30 | 47 | 0.20 | 0.31 | 13 | 20 |
| right_ankle_pitch | 30.23 | 11.09 | 6.3 | 7.17 | 26 | 191 | 491 | 1.24 | 3.19 | 154 | 423 |
| tail_yaw | 3.00 | 1.06 | 4.8 | 6.53 | 26 | 82 | 246 | 0.54 | 1.60 | 92 | 276 |
| tail_pitch | 21.00 | 7.29 | 4.5 | 6.43 | 25 | 335 | 865 | 2.18 | 5.62 | 363 | 1000 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 4.5 / 6.43 V |
| summed current mean / peak (raw) | 1470 / 3881 |
| summed current mean / peak (A*, unverified) | 9.56 / 25.23 A |
