# Hanging test 20261215_174506

- hanging_test walk place=floor model=v3r5 build=20261215_172813 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 1.0 s, voltage stop 6.5 V, ON THE FLOOR (hand catching)
- result: WALK 1.0 s done, STAND
- samples: 1508 over 30.1 s
- tracking error uses 1508 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak |
|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 2.53 | 0.38 | 6.9 | 7.33 | 30 | 69 | 188 | 0.45 | 1.22 | 37 | 133 |
| left_hip_pitch | 2.34 | 0.24 | 6.9 | 7.29 | 30 | 40 | 277 | 0.26 | 1.80 | 25 | 202 |
| left_knee | 2.53 | 0.58 | 6.9 | 7.33 | 31 | 87 | 314 | 0.56 | 2.04 | 55 | 218 |
| left_ankle_pitch | 2.54 | 0.47 | 6.9 | 7.31 | 32 | 73 | 286 | 0.48 | 1.86 | 46 | 194 |
| right_hip_roll | 2.62 | 0.92 | 7.5 | 7.60 | 32 | 150 | 220 | 0.97 | 1.43 | 87 | 165 |
| right_hip_pitch | 2.86 | 0.40 | 7.2 | 7.44 | 30 | 61 | 306 | 0.40 | 1.99 | 39 | 216 |
| right_knee | 3.39 | 0.53 | 7.4 | 7.52 | 31 | 67 | 191 | 0.43 | 1.24 | 50 | 179 |
| right_ankle_pitch | 3.24 | 0.28 | 7.3 | 7.50 | 31 | 56 | 204 | 0.36 | 1.33 | 30 | 199 |
| tail_yaw | 3.16 | 0.17 | 6.8 | 7.23 | 28 | 5 | 242 | 0.03 | 1.57 | 6 | 220 |
| tail_pitch | 4.07 | 0.92 | 6.8 | 7.28 | 30 | 125 | 308 | 0.81 | 2.00 | 83 | 243 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.8 / 7.23 V |
| summed current mean / peak (raw) | 731 / 1752 |
| summed current mean / peak (A*, unverified) | 4.75 / 11.39 A |
