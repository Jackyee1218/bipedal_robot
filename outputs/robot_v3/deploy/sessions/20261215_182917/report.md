# Hanging test 20261215_182917

- hanging_test walk place=hang model=v3r5 build=20261215_181629 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 3.0 s, voltage stop 6.5 V
- result: FAULT after 0.12 s (see console.log)
- samples: 3 over 0.1 s
- tracking error uses 2 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.31 | 1.71 | 6.6 | 6.83 | 28 | 108 | 189 | 0.70 | 1.23 | 116 | 180 | 0.86 |
| left_hip_pitch | 1.11 | 0.93 | 6.7 | 6.93 | 29 | 85 | 138 | 0.55 | 0.90 | 72 | 168 | 1.15 |
| left_knee | 2.48 | 1.88 | 6.6 | 6.83 | 29 | 157 | 242 | 1.02 | 1.57 | 135 | 225 | 3.76 |
| left_ankle_pitch | 2.22 | 1.62 | 6.6 | 6.87 | 30 | 86 | 119 | 0.56 | 0.77 | 91 | 154 | 2.22 |
| right_hip_roll | 2.03 | 1.57 | 7.4 | 7.47 | 29 | 125 | 231 | 0.81 | 1.50 | 108 | 168 | 0.96 |
| right_hip_pitch | 2.49 | 1.89 | 7.1 | 7.23 | 29 | 162 | 287 | 1.05 | 1.87 | 129 | 194 | 0.41 |
| right_knee | 0.25 | 0.16 | 7.3 | 7.37 | 28 | 19 | 55 | 0.12 | 0.36 | 9 | 28 | 0.00 |
| right_ankle_pitch | 1.71 | 1.40 | 7.2 | 7.30 | 29 | 94 | 222 | 0.61 | 1.44 | 92 | 168 | 1.53 |
| tail_yaw | 2.31 | 1.71 | 6.4 | 6.73 | 29 | 91 | 143 | 0.59 | 0.93 | 90 | 162 | 1.60 |
| tail_pitch | 3.54 | 2.94 | 6.5 | 6.80 | 28 | 259 | 312 | 1.69 | 2.03 | 217 | 324 | 21.19 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.4 / 6.73 V |
| summed current mean / peak (raw) | 1186 / 1874 |
| summed current mean / peak (A*, unverified) | 7.71 / 12.18 A |
