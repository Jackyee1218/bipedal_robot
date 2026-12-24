# Hanging test 20261218_084533

- hanging_test walk place=floor model=g2c build=20261217_205623 WALK vx=0.05 m/s freq=1.5 Hz clearance=0.0 m for 1.0 s, voltage stop 6.5 V, ON THE FLOOR (hand catching)
- result: stopped: cancelled before WALK
- samples: 1958 over 39.1 s
- tracking error uses 1958 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 0.26 | 0.18 | 7.6 | 7.62 | 36 | 37 | 68 | 0.24 | 0.44 | 20 | 38 | — |
| left_hip_pitch | 0.52 | 0.28 | 7.6 | 7.61 | 35 | 58 | 95 | 0.38 | 0.62 | 30 | 57 | — |
| left_knee | 0.19 | 0.19 | 7.6 | 7.64 | 35 | 28 | 49 | 0.18 | 0.32 | 20 | 28 | — |
| left_ankle_pitch | 0.97 | 0.72 | 7.6 | 7.70 | 36 | 122 | 184 | 0.79 | 1.20 | 68 | 102 | — |
| right_hip_roll | 0.35 | 0.03 | 7.8 | 7.85 | 35 | 2 | 63 | 0.01 | 0.41 | 1 | 36 | — |
| right_hip_pitch | 0.44 | 0.04 | 7.7 | 7.70 | 33 | 1 | 92 | 0.01 | 0.60 | 0 | 54 | — |
| right_knee | 0.45 | 0.23 | 7.8 | 7.83 | 36 | 27 | 85 | 0.18 | 0.55 | 23 | 52 | — |
| right_ankle_pitch | 0.28 | 0.17 | 7.7 | 7.80 | 35 | 33 | 73 | 0.22 | 0.47 | 15 | 38 | — |
| tail_yaw | 0.26 | 0.16 | 7.5 | 7.51 | 36 | 25 | 68 | 0.16 | 0.44 | 18 | 38 | — |
| tail_pitch | 1.14 | 1.14 | 7.5 | 7.58 | 37 | 173 | 178 | 1.12 | 1.16 | 108 | 108 | — |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 7.5 / 7.51 V |
| summed current mean / peak (raw) | 505 / 645 |
| summed current mean / peak (A*, unverified) | 3.28 / 4.19 A |
