# Hanging test 20261215_213441

- hanging_test walk place=floor model=v3r5 build=20261215_211651 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 10.0 s, voltage stop 5.5 V, heading_error=0, ON THE FLOOR (hand catching)
- result: WALK 10.0 s done, STAND
- samples: 2167 over 43.3 s
- tracking error uses 2167 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 4.01 | 0.49 | 5.6 | 7.50 | 28 | 48 | 344 | 0.31 | 2.24 | 36 | 282 | 0.70 |
| left_hip_pitch | 7.20 | 0.36 | 6.0 | 7.43 | 29 | 44 | 648 | 0.28 | 4.21 | 31 | 612 | 0.52 |
| left_knee | 11.38 | 0.80 | 5.7 | 7.50 | 29 | 95 | 924 | 0.62 | 6.01 | 66 | 816 | 3.15 |
| left_ankle_pitch | 11.04 | 0.53 | 5.7 | 7.43 | 30 | 60 | 681 | 0.39 | 4.43 | 42 | 681 | 2.38 |
| right_hip_roll | 3.25 | 0.56 | 7.4 | 7.76 | 30 | 66 | 350 | 0.43 | 2.27 | 43 | 258 | 1.13 |
| right_hip_pitch | 6.98 | 0.68 | 6.4 | 7.59 | 28 | 92 | 436 | 0.60 | 2.83 | 59 | 453 | 0.74 |
| right_knee | 11.06 | 0.69 | 7.0 | 7.74 | 29 | 73 | 677 | 0.47 | 4.40 | 54 | 953 | 1.39 |
| right_ankle_pitch | 9.43 | 0.43 | 6.6 | 7.61 | 30 | 49 | 932 | 0.32 | 6.06 | 33 | 836 | 4.52 |
| tail_yaw | 11.42 | 1.14 | 5.5 | 7.40 | 27 | 39 | 762 | 0.26 | 4.95 | 56 | 859 | 16.86 |
| tail_pitch | 9.59 | 0.98 | 5.5 | 7.40 | 28 | 128 | 633 | 0.83 | 4.11 | 84 | 687 | 23.46 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 5.5 / 7.39 V |
| summed current mean / peak (raw) | 694 / 3792 |
| summed current mean / peak (A*, unverified) | 4.51 / 24.65 A |
