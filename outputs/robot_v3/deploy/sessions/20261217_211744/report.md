# Hanging test 20261217_211744

- hanging_test walk place=floor model=v3r5 build=20261215_211651 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 20.0 s, voltage stop 5.5 V, ON THE FLOOR (hand catching)
- result: WALK 20.0 s done, STAND
- samples: 3385 over 67.7 s
- tracking error uses 3385 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 3.70 | 0.64 | 6.3 | 7.44 | 33 | 66 | 319 | 0.43 | 2.07 | 47 | 234 | 0.92 |
| left_hip_pitch | 6.94 | 0.56 | 6.5 | 7.52 | 31 | 74 | 538 | 0.48 | 3.50 | 49 | 590 | 1.20 |
| left_knee | 5.32 | 0.88 | 6.2 | 7.45 | 32 | 102 | 509 | 0.66 | 3.31 | 71 | 420 | 3.69 |
| left_ankle_pitch | 4.70 | 0.59 | 6.4 | 7.50 | 32 | 64 | 336 | 0.42 | 2.18 | 46 | 303 | 2.27 |
| right_hip_roll | 4.10 | 0.62 | 7.6 | 7.88 | 36 | 68 | 401 | 0.44 | 2.61 | 47 | 319 | 1.25 |
| right_hip_pitch | 4.56 | 0.53 | 6.7 | 7.62 | 32 | 63 | 388 | 0.41 | 2.52 | 47 | 376 | 0.64 |
| right_knee | 7.48 | 1.03 | 7.3 | 7.77 | 35 | 119 | 917 | 0.77 | 5.96 | 85 | 673 | 0.13 |
| right_ankle_pitch | 8.28 | 0.47 | 6.8 | 7.64 | 33 | 52 | 679 | 0.34 | 4.41 | 36 | 704 | 2.33 |
| tail_yaw | 9.85 | 1.48 | 6.1 | 7.33 | 35 | 52 | 615 | 0.34 | 4.00 | 74 | 649 | 13.76 |
| tail_pitch | 8.76 | 0.84 | 6.0 | 7.39 | 35 | 98 | 732 | 0.64 | 4.76 | 71 | 659 | 23.26 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.0 / 7.33 V |
| summed current mean / peak (raw) | 757 / 2775 |
| summed current mean / peak (A*, unverified) | 4.92 / 18.04 A |
