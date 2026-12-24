# Hanging test 20261215_205910

- hanging_test walk place=floor model=v3r5 build=20261215_195652 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 10.0 s, voltage stop 5.5 V, ON THE FLOOR (hand catching)
- result: WALK 10.0 s done, STAND
- samples: 1777 over 35.5 s
- tracking error uses 1777 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 3.63 | 0.56 | 5.8 | 7.59 | 26 | 59 | 350 | 0.38 | 2.27 | 42 | 264 | 0.67 |
| left_hip_pitch | 6.17 | 0.40 | 6.1 | 7.55 | 26 | 51 | 388 | 0.33 | 2.52 | 32 | 363 | 0.97 |
| left_knee | 6.55 | 0.70 | 5.8 | 7.55 | 27 | 91 | 1235 | 0.59 | 8.03 | 59 | 918 | 3.16 |
| left_ankle_pitch | 8.54 | 0.54 | 5.9 | 7.56 | 28 | 66 | 661 | 0.43 | 4.30 | 46 | 563 | 2.61 |
| right_hip_roll | 3.51 | 0.53 | 7.4 | 7.79 | 28 | 71 | 315 | 0.46 | 2.05 | 41 | 256 | 0.97 |
| right_hip_pitch | 6.49 | 0.45 | 6.4 | 7.66 | 26 | 48 | 950 | 0.31 | 6.17 | 35 | 621 | 1.03 |
| right_knee | 9.64 | 0.76 | 7.1 | 7.75 | 27 | 84 | 893 | 0.54 | 5.80 | 59 | 617 | 0.28 |
| right_ankle_pitch | 11.20 | 0.68 | 6.7 | 7.70 | 27 | 54 | 957 | 0.35 | 6.22 | 43 | 905 | 2.62 |
| tail_yaw | 12.88 | 1.18 | 5.6 | 7.45 | 25 | 45 | 476 | 0.29 | 3.09 | 59 | 673 | 14.99 |
| tail_pitch | 13.48 | 0.88 | 5.6 | 7.48 | 25 | 97 | 608 | 0.63 | 3.95 | 70 | 808 | 22.64 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 5.6 / 7.45 V |
| summed current mean / peak (raw) | 665 / 3998 |
| summed current mean / peak (A*, unverified) | 4.32 / 25.99 A |
