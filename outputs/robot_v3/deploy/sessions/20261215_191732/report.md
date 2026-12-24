# Hanging test 20261215_191732

- hanging_test walk place=hang model=v3r5 build=20261215_181629 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 1.0 s, voltage stop 6.5 V
- result: WALK 1.0 s done, STAND
- samples: 128 over 2.5 s
- tracking error uses 128 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 3.22 | 0.64 | 6.8 | 7.63 | 26 | 41 | 128 | 0.27 | 0.83 | 38 | 150 | 0.73 |
| left_hip_pitch | 3.67 | 0.59 | 7.0 | 7.62 | 24 | 27 | 162 | 0.18 | 1.05 | 30 | 179 | 0.61 |
| left_knee | 3.15 | 0.69 | 6.9 | 7.64 | 25 | 27 | 202 | 0.18 | 1.31 | 32 | 155 | 3.32 |
| left_ankle_pitch | 2.57 | 0.56 | 6.9 | 7.63 | 26 | 41 | 223 | 0.27 | 1.45 | 38 | 202 | 2.46 |
| right_hip_roll | 2.32 | 0.54 | 7.8 | 7.89 | 27 | 52 | 150 | 0.34 | 0.97 | 35 | 125 | 1.00 |
| right_hip_pitch | 5.24 | 0.87 | 7.3 | 7.73 | 24 | 38 | 224 | 0.25 | 1.46 | 44 | 245 | 0.65 |
| right_knee | 7.25 | 1.14 | 7.6 | 7.83 | 25 | 46 | 301 | 0.30 | 1.96 | 51 | 315 | 1.43 |
| right_ankle_pitch | 8.09 | 0.99 | 7.4 | 7.80 | 25 | 48 | 402 | 0.31 | 2.61 | 51 | 365 | 1.86 |
| tail_yaw | 13.06 | 2.03 | 6.5 | 7.50 | 25 | 104 | 929 | 0.67 | 6.04 | 112 | 966 | 9.24 |
| tail_pitch | 4.10 | 1.75 | 6.6 | 7.53 | 25 | 119 | 319 | 0.77 | 2.07 | 113 | 252 | 23.46 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.5 / 7.50 V |
| summed current mean / peak (raw) | 542 / 1825 |
| summed current mean / peak (A*, unverified) | 3.53 / 11.86 A |
