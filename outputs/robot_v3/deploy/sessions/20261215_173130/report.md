# Hanging test 20261215_173130

- hanging_test walk place=hang model=v3r5 build=20261215_172813 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 1.0 s, voltage stop 6.5 V
- result: WALK 1.0 s done, STAND
- samples: 130 over 2.6 s
- tracking error uses 130 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak |
|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.39 | 0.52 | 6.9 | 7.39 | 26 | 36 | 200 | 0.24 | 1.30 | 35 | 170 |
| left_hip_pitch | 1.93 | 0.48 | 7.0 | 7.38 | 26 | 27 | 136 | 0.17 | 0.88 | 30 | 117 |
| left_knee | 3.05 | 0.61 | 6.9 | 7.39 | 27 | 40 | 288 | 0.26 | 1.87 | 42 | 230 |
| left_ankle_pitch | 2.74 | 0.52 | 7.0 | 7.39 | 28 | 51 | 203 | 0.33 | 1.32 | 38 | 160 |
| right_hip_roll | 2.11 | 0.40 | 7.6 | 7.63 | 26 | 29 | 138 | 0.19 | 0.90 | 22 | 112 |
| right_hip_pitch | 2.34 | 0.61 | 7.2 | 7.50 | 24 | 23 | 151 | 0.15 | 0.98 | 30 | 133 |
| right_knee | 2.70 | 0.58 | 7.4 | 7.57 | 26 | 28 | 172 | 0.18 | 1.12 | 31 | 125 |
| right_ankle_pitch | 2.97 | 0.58 | 7.3 | 7.54 | 26 | 38 | 179 | 0.25 | 1.16 | 40 | 186 |
| tail_yaw | 3.76 | 0.96 | 6.8 | 7.28 | 26 | 59 | 327 | 0.38 | 2.13 | 58 | 252 |
| tail_pitch | 5.29 | 1.72 | 6.8 | 7.29 | 25 | 155 | 437 | 1.01 | 2.84 | 123 | 350 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.8 / 7.27 V |
| summed current mean / peak (raw) | 486 / 1829 |
| summed current mean / peak (A*, unverified) | 3.16 / 11.89 A |
