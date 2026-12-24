# Hanging test 20261215_200136

- hanging_test walk place=hang model=v3r5 build=20261215_195652 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 10.0 s, voltage stop 6.5 V
- result: WALK 10.0 s done, STAND
- samples: 576 over 11.5 s
- tracking error uses 576 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.89 | 1.02 | 7.1 | 7.55 | 24 | 46 | 167 | 0.30 | 1.09 | 57 | 164 | 0.54 |
| left_hip_pitch | 2.81 | 0.64 | 7.2 | 7.57 | 25 | 37 | 194 | 0.24 | 1.26 | 39 | 186 | 0.00 |
| left_knee | 3.87 | 0.76 | 7.2 | 7.56 | 25 | 41 | 162 | 0.27 | 1.05 | 45 | 177 | 2.92 |
| left_ankle_pitch | 2.91 | 0.77 | 7.2 | 7.55 | 27 | 47 | 163 | 0.30 | 1.06 | 48 | 146 | 2.60 |
| right_hip_roll | 2.05 | 0.94 | 7.8 | 7.91 | 25 | 44 | 154 | 0.29 | 1.00 | 50 | 135 | 0.95 |
| right_hip_pitch | 2.49 | 0.61 | 7.4 | 7.70 | 24 | 33 | 294 | 0.21 | 1.91 | 36 | 194 | 0.85 |
| right_knee | 5.02 | 1.09 | 7.6 | 7.80 | 24 | 57 | 351 | 0.37 | 2.28 | 58 | 330 | 1.20 |
| right_ankle_pitch | 6.74 | 1.11 | 7.5 | 7.71 | 26 | 60 | 449 | 0.39 | 2.92 | 65 | 464 | 1.92 |
| tail_yaw | 10.04 | 3.10 | 7.0 | 7.43 | 25 | 123 | 417 | 0.80 | 2.71 | 156 | 432 | 11.69 |
| tail_pitch | 4.10 | 1.23 | 7.0 | 7.52 | 24 | 107 | 379 | 0.69 | 2.46 | 87 | 308 | 23.08 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 7.0 / 7.43 V |
| summed current mean / peak (raw) | 594 / 1917 |
| summed current mean / peak (A*, unverified) | 3.86 / 12.46 A |
