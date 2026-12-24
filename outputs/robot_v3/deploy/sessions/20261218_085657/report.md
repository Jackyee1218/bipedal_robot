# Hanging test 20261218_085657

- hanging_test walk place=floor model=g2c build=20261217_205623 WALK vx=0.05 m/s freq=1.5 Hz clearance=0.0 m for 1.0 s, voltage stop 6.5 V, ON THE FLOOR (hand catching)
- result: stopped: cancelled before WALK
- samples: 3110 over 62.2 s
- tracking error uses 3110 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 0.79 | 0.44 | 7.6 | 7.64 | 35 | 71 | 144 | 0.46 | 0.94 | 39 | 81 | — |
| left_hip_pitch | 0.34 | 0.19 | 7.6 | 7.62 | 35 | 37 | 72 | 0.24 | 0.47 | 22 | 41 | — |
| left_knee | 0.19 | 0.19 | 7.6 | 7.64 | 35 | 26 | 32 | 0.17 | 0.21 | 20 | 25 | — |
| left_ankle_pitch | 0.54 | 0.40 | 7.6 | 7.63 | 37 | 72 | 106 | 0.47 | 0.69 | 39 | 52 | — |
| right_hip_roll | 0.61 | 0.55 | 7.8 | 7.82 | 39 | 91 | 122 | 0.59 | 0.79 | 54 | 65 | — |
| right_hip_pitch | 0.61 | 0.21 | 7.7 | 7.71 | 35 | 38 | 108 | 0.24 | 0.70 | 23 | 65 | — |
| right_knee | 0.54 | 0.30 | 7.8 | 7.80 | 37 | 45 | 93 | 0.29 | 0.60 | 30 | 52 | — |
| right_ankle_pitch | 0.36 | 0.12 | 7.7 | 7.72 | 35 | 14 | 71 | 0.09 | 0.46 | 11 | 46 | — |
| tail_yaw | 0.26 | 0.16 | 7.5 | 7.53 | 36 | 24 | 79 | 0.16 | 0.51 | 17 | 38 | — |
| tail_pitch | 1.14 | 1.14 | 7.5 | 7.61 | 38 | 166 | 172 | 1.08 | 1.12 | 108 | 108 | — |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 7.5 / 7.53 V |
| summed current mean / peak (raw) | 585 / 710 |
| summed current mean / peak (A*, unverified) | 3.80 / 4.62 A |
