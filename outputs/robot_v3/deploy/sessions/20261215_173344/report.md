# Hanging test 20261215_173344

- hanging_test walk place=hang model=v3r5 build=20261215_172813 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 3.0 s, voltage stop 6.5 V
- result: WALK 3.0 s done, STAND
- samples: 231 over 4.6 s
- tracking error uses 231 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak |
|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.82 | 0.62 | 6.9 | 7.34 | 26 | 31 | 205 | 0.20 | 1.33 | 34 | 172 |
| left_hip_pitch | 2.38 | 0.64 | 7.0 | 7.34 | 27 | 34 | 176 | 0.22 | 1.14 | 40 | 185 |
| left_knee | 3.05 | 0.97 | 6.9 | 7.35 | 26 | 42 | 188 | 0.27 | 1.22 | 55 | 167 |
| left_ankle_pitch | 2.90 | 0.72 | 6.9 | 7.34 | 28 | 57 | 240 | 0.37 | 1.56 | 51 | 222 |
| right_hip_roll | 2.45 | 0.49 | 7.5 | 7.61 | 26 | 35 | 233 | 0.23 | 1.51 | 31 | 175 |
| right_hip_pitch | 2.38 | 0.82 | 7.2 | 7.46 | 24 | 39 | 292 | 0.25 | 1.90 | 45 | 194 |
| right_knee | 2.88 | 0.90 | 7.4 | 7.55 | 26 | 46 | 175 | 0.30 | 1.14 | 50 | 172 |
| right_ankle_pitch | 3.06 | 0.76 | 7.3 | 7.51 | 27 | 43 | 188 | 0.28 | 1.22 | 47 | 152 |
| tail_yaw | 3.80 | 1.78 | 6.7 | 7.23 | 26 | 88 | 339 | 0.57 | 2.20 | 100 | 276 |
| tail_pitch | 5.29 | 1.49 | 6.7 | 7.25 | 26 | 144 | 403 | 0.94 | 2.62 | 112 | 355 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.7 / 7.23 V |
| summed current mean / peak (raw) | 559 / 1942 |
| summed current mean / peak (A*, unverified) | 3.64 / 12.62 A |
