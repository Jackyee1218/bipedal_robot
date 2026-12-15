# Hanging test 20261215_213021

- hanging_test walk place=hang model=v3r5 build=20261215_211651 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 10.0 s, voltage stop 6.5 V
- result: WALK 10.0 s done, STAND
- samples: 577 over 11.5 s
- tracking error uses 577 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 3.08 | 1.13 | 7.1 | 7.53 | 25 | 50 | 197 | 0.33 | 1.28 | 63 | 162 | 0.75 |
| left_hip_pitch | 4.18 | 0.64 | 7.2 | 7.49 | 25 | 34 | 181 | 0.22 | 1.18 | 38 | 183 | 0.61 |
| left_knee | 6.30 | 1.04 | 7.2 | 7.54 | 26 | 47 | 263 | 0.30 | 1.71 | 59 | 333 | 3.29 |
| left_ankle_pitch | 5.03 | 0.76 | 7.1 | 7.48 | 27 | 44 | 232 | 0.28 | 1.51 | 46 | 229 | 2.45 |
| right_hip_roll | 2.80 | 1.12 | 7.7 | 7.78 | 25 | 52 | 250 | 0.34 | 1.62 | 59 | 175 | 0.99 |
| right_hip_pitch | 2.86 | 0.53 | 7.3 | 7.62 | 24 | 33 | 303 | 0.22 | 1.97 | 33 | 194 | 0.57 |
| right_knee | 4.87 | 0.98 | 7.6 | 7.75 | 26 | 55 | 368 | 0.36 | 2.39 | 55 | 350 | 0.92 |
| right_ankle_pitch | 6.16 | 0.75 | 7.4 | 7.63 | 26 | 45 | 385 | 0.29 | 2.50 | 45 | 415 | 1.85 |
| tail_yaw | 11.30 | 3.62 | 7.0 | 7.42 | 25 | 133 | 423 | 0.87 | 2.75 | 180 | 500 | 12.54 |
| tail_pitch | 4.96 | 1.09 | 6.9 | 7.42 | 24 | 91 | 448 | 0.59 | 2.91 | 74 | 311 | 23.54 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.9 / 7.41 V |
| summed current mean / peak (raw) | 584 / 2191 |
| summed current mean / peak (A*, unverified) | 3.80 / 14.24 A |
