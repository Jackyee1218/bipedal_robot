# Hanging test 20261217_211455

- hanging_test walk place=floor model=v3r5 build=20261215_211651 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 10.0 s, voltage stop 5.5 V, heading_error=0, ON THE FLOOR (hand catching)
- result: WALK 10.0 s done, STAND
- samples: 1960 over 39.2 s
- tracking error uses 1960 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 3.76 | 0.71 | 6.4 | 7.51 | 31 | 86 | 354 | 0.56 | 2.30 | 56 | 300 | 0.76 |
| left_hip_pitch | 8.44 | 0.48 | 6.8 | 7.56 | 29 | 58 | 322 | 0.38 | 2.09 | 40 | 388 | 0.85 |
| left_knee | 6.00 | 0.93 | 6.4 | 7.51 | 29 | 104 | 569 | 0.68 | 3.70 | 73 | 466 | 3.49 |
| left_ankle_pitch | 5.16 | 0.61 | 6.5 | 7.53 | 30 | 70 | 381 | 0.46 | 2.48 | 49 | 340 | 2.45 |
| right_hip_roll | 4.04 | 0.54 | 7.8 | 7.90 | 32 | 56 | 370 | 0.36 | 2.40 | 41 | 284 | 1.08 |
| right_hip_pitch | 4.22 | 0.48 | 7.0 | 7.65 | 29 | 58 | 463 | 0.37 | 3.01 | 42 | 351 | 0.48 |
| right_knee | 8.41 | 0.95 | 7.5 | 7.78 | 30 | 110 | 773 | 0.71 | 5.02 | 77 | 586 | 0.89 |
| right_ankle_pitch | 6.49 | 0.40 | 7.2 | 7.67 | 29 | 26 | 323 | 0.17 | 2.10 | 22 | 335 | 3.37 |
| tail_yaw | 12.14 | 1.30 | 6.3 | 7.40 | 30 | 43 | 424 | 0.28 | 2.76 | 63 | 831 | 15.36 |
| tail_pitch | 9.43 | 0.91 | 6.3 | 7.45 | 32 | 110 | 471 | 0.71 | 3.06 | 76 | 567 | 23.10 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.3 / 7.40 V |
| summed current mean / peak (raw) | 720 / 2002 |
| summed current mean / peak (A*, unverified) | 4.68 / 13.01 A |
