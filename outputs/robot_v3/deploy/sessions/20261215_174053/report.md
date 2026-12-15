# Hanging test 20261215_174053

- hanging_test walk place=hang model=v3r5 build=20261215_172813 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 3.0 s, voltage stop 6.5 V
- result: WALK 3.0 s done, STAND
- samples: 230 over 4.6 s
- tracking error uses 230 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak |
|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.15 | 0.69 | 6.9 | 7.35 | 27 | 30 | 116 | 0.19 | 0.75 | 36 | 117 |
| left_hip_pitch | 2.46 | 0.58 | 7.0 | 7.33 | 27 | 32 | 160 | 0.21 | 1.04 | 36 | 180 |
| left_knee | 3.05 | 0.73 | 6.9 | 7.35 | 28 | 39 | 181 | 0.25 | 1.18 | 47 | 225 |
| left_ankle_pitch | 2.17 | 0.52 | 7.0 | 7.34 | 29 | 40 | 133 | 0.26 | 0.86 | 37 | 159 |
| right_hip_roll | 1.82 | 0.62 | 7.5 | 7.60 | 28 | 48 | 160 | 0.31 | 1.04 | 41 | 160 |
| right_hip_pitch | 2.56 | 0.60 | 7.2 | 7.45 | 26 | 30 | 190 | 0.20 | 1.23 | 34 | 183 |
| right_knee | 2.12 | 0.56 | 7.4 | 7.54 | 28 | 32 | 126 | 0.21 | 0.82 | 32 | 159 |
| right_ankle_pitch | 2.89 | 0.41 | 7.3 | 7.52 | 28 | 36 | 199 | 0.23 | 1.29 | 33 | 204 |
| tail_yaw | 3.19 | 1.70 | 6.8 | 7.24 | 27 | 83 | 277 | 0.54 | 1.80 | 97 | 233 |
| tail_pitch | 4.13 | 1.25 | 6.8 | 7.27 | 27 | 105 | 332 | 0.68 | 2.16 | 89 | 308 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.8 / 7.24 V |
| summed current mean / peak (raw) | 475 / 1515 |
| summed current mean / peak (A*, unverified) | 3.09 / 9.85 A |
