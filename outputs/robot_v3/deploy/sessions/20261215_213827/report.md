# Hanging test 20261215_213827

- hanging_test walk place=floor model=v3r5 build=20261215_211651 WALK vx=0.045 m/s freq=1.0 Hz clearance=0.0 m for 10.0 s, voltage stop 5.5 V, heading_error=0, ON THE FLOOR (hand catching)
- result: FAULT after 1.44 s (see console.log)
- samples: 1272 over 25.5 s
- tracking error uses 1271 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 4.02 | 0.20 | 5.4 | 7.33 | 28 | 23 | 289 | 0.15 | 1.88 | 15 | 240 | 0.56 |
| left_hip_pitch | 6.86 | 0.49 | 5.8 | 7.28 | 30 | 81 | 548 | 0.53 | 3.56 | 47 | 444 | 0.48 |
| left_knee | 8.40 | 1.67 | 5.4 | 7.34 | 31 | 240 | 924 | 1.56 | 6.01 | 154 | 938 | 4.30 |
| left_ankle_pitch | 9.55 | 0.23 | 5.6 | 7.27 | 30 | 23 | 519 | 0.15 | 3.37 | 17 | 586 | 2.76 |
| right_hip_roll | 4.21 | 0.38 | 7.3 | 7.70 | 31 | 72 | 267 | 0.47 | 1.74 | 36 | 280 | 1.01 |
| right_hip_pitch | 6.16 | 0.69 | 6.3 | 7.48 | 30 | 104 | 528 | 0.68 | 3.43 | 65 | 377 | 0.90 |
| right_knee | 10.62 | 1.44 | 6.9 | 7.69 | 31 | 204 | 866 | 1.33 | 5.63 | 129 | 706 | 2.20 |
| right_ankle_pitch | 8.65 | 1.08 | 6.5 | 7.51 | 31 | 160 | 716 | 1.04 | 4.65 | 99 | 897 | 3.08 |
| tail_yaw | 10.71 | 0.24 | 4.5 | 7.23 | 31 | 11 | 673 | 0.07 | 4.37 | 13 | 800 | 15.97 |
| tail_pitch | 10.27 | 1.87 | 4.2 | 7.20 | 30 | 256 | 719 | 1.66 | 4.67 | 169 | 794 | 22.83 |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 4.2 / 7.20 V |
| summed current mean / peak (raw) | 1173 / 3668 |
| summed current mean / peak (A*, unverified) | 7.62 / 23.84 A |
