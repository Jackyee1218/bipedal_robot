# Hanging test 20261215_202414

- hanging_test walk place=hang model=v3r5 build=20261215_195652 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 10.0 s, voltage stop 6.5 V
- result: FAULT after 1.00 s (see console.log)
- samples: 46 over 0.9 s
- tracking error uses 45 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 3.62 | 1.11 | 6.4 | 7.35 | 23 | 47 | 134 | 0.30 | 0.87 | 56 | 188 | 0.74 |
| left_hip_pitch | 2.56 | 1.37 | 6.6 | 7.40 | 23 | 67 | 189 | 0.43 | 1.23 | 79 | 188 | 0.61 |
| left_knee | 3.39 | 1.55 | 6.4 | 7.38 | 25 | 81 | 281 | 0.53 | 1.83 | 108 | 256 | 3.39 |
| left_ankle_pitch | 3.28 | 0.86 | 6.5 | 7.37 | 26 | 52 | 190 | 0.34 | 1.23 | 49 | 208 | 2.52 |
| right_hip_roll | 2.42 | 0.95 | 7.7 | 7.80 | 23 | 65 | 147 | 0.42 | 0.96 | 50 | 144 | 1.05 |
| right_hip_pitch | 4.50 | 1.78 | 7.0 | 7.58 | 22 | 59 | 284 | 0.38 | 1.85 | 77 | 274 | 0.70 |
| right_knee | 5.44 | 1.99 | 7.4 | 7.73 | 23 | 76 | 265 | 0.49 | 1.72 | 86 | 295 | 1.13 |
| right_ankle_pitch | 7.38 | 1.48 | 7.2 | 7.66 | 23 | 102 | 585 | 0.67 | 3.80 | 98 | 609 | 1.87 |
| tail_yaw | 10.14 | 3.28 | 6.2 | 7.22 | 23 | 223 | 699 | 1.45 | 4.54 | 224 | 836 | 13.73 |
| tail_pitch | 4.64 | 2.75 | 6.2 | 7.23 | 22 | 204 | 386 | 1.33 | 2.51 | 184 | 304 | 23.35 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 6.2 / 7.21 V |
| summed current mean / peak (raw) | 976 / 2439 |
| summed current mean / peak (A*, unverified) | 6.34 / 15.85 A |
