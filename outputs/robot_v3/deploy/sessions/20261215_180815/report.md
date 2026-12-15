# Hanging test 20261215_180815

- hanging_test walk place=hang model=v3r5 build=20261215_172813 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 3.0 s, voltage stop 6.5 V
- result: WALK 3.0 s done, STAND
- samples: 228 over 4.5 s
- tracking error uses 228 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak |
|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.33 | 0.62 | 6.9 | 7.25 | 26 | 30 | 140 | 0.19 | 0.91 | 34 | 172 |
| left_hip_pitch | 1.45 | 0.50 | 7.0 | 7.25 | 28 | 29 | 155 | 0.19 | 1.01 | 32 | 124 |
| left_knee | 3.15 | 0.58 | 6.9 | 7.25 | 29 | 27 | 185 | 0.17 | 1.20 | 32 | 160 |
| left_ankle_pitch | 2.87 | 0.63 | 6.9 | 7.24 | 29 | 40 | 181 | 0.26 | 1.18 | 42 | 155 |
| right_hip_roll | 1.99 | 0.51 | 7.5 | 7.59 | 26 | 37 | 223 | 0.24 | 1.45 | 32 | 168 |
| right_hip_pitch | 2.41 | 0.55 | 7.2 | 7.42 | 25 | 32 | 247 | 0.21 | 1.61 | 33 | 172 |
| right_knee | 2.74 | 0.61 | 7.4 | 7.52 | 27 | 44 | 203 | 0.28 | 1.32 | 39 | 201 |
| right_ankle_pitch | 2.89 | 0.64 | 7.3 | 7.49 | 28 | 38 | 193 | 0.25 | 1.25 | 40 | 209 |
| tail_yaw | 3.54 | 1.74 | 6.8 | 7.15 | 26 | 82 | 307 | 0.53 | 2.00 | 96 | 265 |
| tail_pitch | 4.27 | 1.05 | 6.9 | 7.24 | 25 | 90 | 312 | 0.59 | 2.03 | 78 | 254 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.8 / 7.15 V |
| summed current mean / peak (raw) | 448 / 1871 |
| summed current mean / peak (A*, unverified) | 2.91 / 12.16 A |
