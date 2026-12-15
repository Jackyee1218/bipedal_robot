# Hanging test 20261215_172053

- hanging_test play place=hang model=v3r5 build=20261215_171825 PLAY 0.5 x1: gait 8.1 s, about 11.1 s with the ramps
- result: PLAY done v_min=7.2 max_err_deg left_hip_roll=1.10 left_hip_pitch=2.18 left_knee=3.36 left_ankle_pitch=3.10 right_hip_roll=1.29 right_hip_pitch=1.97 right_knee=2.96 right_ankle_pitch=2.87 tail_yaw=4.12 tail_pitch=3.77
- samples: 554 over 11.1 s
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak |
|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 1.10 | 0.46 | 7.3 | 7.44 | 27 | 32 | 100 | 0.21 | 0.65 | 22 | 80 |
| left_hip_pitch | 2.18 | 0.54 | 7.3 | 7.41 | 27 | 21 | 112 | 0.14 | 0.73 | 18 | 79 |
| left_knee | 3.36 | 0.70 | 7.3 | 7.44 | 27 | 39 | 162 | 0.25 | 1.05 | 25 | 144 |
| left_ankle_pitch | 3.09 | 0.97 | 7.4 | 7.48 | 28 | 56 | 147 | 0.37 | 0.96 | 53 | 187 |
| right_hip_roll | 1.29 | 0.47 | 7.6 | 7.65 | 28 | 43 | 129 | 0.28 | 0.84 | 23 | 57 |
| right_hip_pitch | 1.98 | 0.55 | 7.4 | 7.53 | 26 | 23 | 129 | 0.15 | 0.84 | 18 | 118 |
| right_knee | 2.96 | 0.72 | 7.6 | 7.60 | 27 | 45 | 203 | 0.30 | 1.32 | 22 | 60 |
| right_ankle_pitch | 2.87 | 0.82 | 7.4 | 7.52 | 27 | 41 | 122 | 0.27 | 0.79 | 32 | 182 |
| tail_yaw | 4.12 | 1.66 | 7.2 | 7.35 | 27 | 65 | 235 | 0.42 | 1.53 | 31 | 233 |
| tail_pitch | 3.77 | 0.49 | 7.3 | 7.40 | 26 | 34 | 130 | 0.22 | 0.84 | 24 | 106 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 7.2 / 7.35 V |
| summed current mean / peak (raw) | 401 / 887 |
| summed current mean / peak (A*, unverified) | 2.61 / 5.77 A |
