# Hanging test 20261218_084229

- hanging_test walk place=floor model=g2c build=20261217_205623 WALK vx=0.05 m/s freq=1.5 Hz clearance=0.0 m for 1.0 s, voltage stop 6.5 V, ON THE FLOOR (hand catching)
- result: stopped: cancelled before WALK
- samples: 2832 over 56.6 s
- tracking error uses 2832 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 0.88 | 0.16 | 7.7 | 7.78 | 34 | 22 | 155 | 0.15 | 1.01 | 13 | 89 | — |
| left_hip_pitch | 0.78 | 0.15 | 7.6 | 7.69 | 34 | 20 | 143 | 0.13 | 0.93 | 12 | 86 | — |
| left_knee | 0.37 | 0.09 | 7.6 | 7.75 | 33 | 6 | 71 | 0.04 | 0.46 | 4 | 41 | — |
| left_ankle_pitch | 0.97 | 0.11 | 7.6 | 7.71 | 34 | 11 | 180 | 0.07 | 1.17 | 7 | 102 | — |
| right_hip_roll | 0.88 | 0.20 | 7.9 | 7.92 | 37 | 40 | 156 | 0.26 | 1.01 | 20 | 84 | — |
| right_hip_pitch | 0.53 | 0.20 | 7.7 | 7.79 | 34 | 31 | 106 | 0.20 | 0.69 | 20 | 62 | — |
| right_knee | 0.42 | 0.11 | 7.8 | 7.84 | 33 | 14 | 96 | 0.09 | 0.62 | 7 | 46 | — |
| right_ankle_pitch | 0.71 | 0.12 | 7.7 | 7.81 | 34 | 16 | 108 | 0.11 | 0.70 | 9 | 68 | — |
| tail_yaw | 0.26 | 0.10 | 7.5 | 7.63 | 34 | 8 | 64 | 0.05 | 0.42 | 6 | 38 | — |
| tail_pitch | 0.88 | 0.67 | 7.6 | 7.72 | 36 | 101 | 133 | 0.66 | 0.86 | 65 | 84 | — |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 7.5 / 7.63 V |
| summed current mean / peak (raw) | 270 / 766 |
| summed current mean / peak (A*, unverified) | 1.75 / 4.98 A |
