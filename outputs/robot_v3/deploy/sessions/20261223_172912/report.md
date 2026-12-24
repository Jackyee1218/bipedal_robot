# Hanging test 20261223_172912

- hanging_test walk place=hang model=g2t2 build=20261223_172453 WALK vx=0.1 m/s freq=1.5 Hz clearance=0.0 m for 10.0 s, voltage stop 6.5 V
- result: stopped: cancelled during the countdown
- samples: 397 over 7.9 s
- tracking error uses 397 samples with active targets; voltage and current include all samples
- A* = current_raw x 6.5 mA (HLS factor, **not verified** for HD-1910)

| joint | max err deg | mean err deg | V min | V mean | temp max C | I mean raw | I peak raw | I mean A* | I peak A* | load mean | load peak | max rate-limit delta deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| left_hip_roll | 0.26 | 0.08 | 7.5 | 7.59 | 29 | 8 | 74 | 0.05 | 0.48 | 4 | 38 | — |
| left_hip_pitch | 0.27 | 0.18 | 7.4 | 7.50 | 30 | 30 | 55 | 0.19 | 0.36 | 20 | 38 | — |
| left_knee | 0.25 | 0.25 | 7.5 | 7.52 | 31 | 44 | 46 | 0.29 | 0.30 | 28 | 28 | — |
| left_ankle_pitch | 0.08 | 0.08 | 7.5 | 7.57 | 30 | 1 | 3 | 0.01 | 0.02 | 0 | 0 | — |
| right_hip_roll | 0.26 | 0.10 | 7.7 | 7.70 | 31 | 8 | 46 | 0.05 | 0.30 | 4 | 38 | — |
| right_hip_pitch | 0.27 | 0.17 | 7.6 | 7.60 | 30 | 26 | 60 | 0.17 | 0.39 | 19 | 38 | — |
| right_knee | 0.16 | 0.16 | 7.6 | 7.64 | 31 | 43 | 46 | 0.28 | 0.30 | 20 | 20 | — |
| right_ankle_pitch | 0.17 | 0.08 | 7.6 | 7.60 | 30 | 2 | 49 | 0.01 | 0.32 | 0 | 25 | — |
| tail_yaw | 0.26 | 0.10 | 7.3 | 7.39 | 31 | 7 | 56 | 0.04 | 0.36 | 4 | 38 | — |
| tail_pitch | 1.14 | 0.88 | 7.4 | 7.45 | 31 | 137 | 177 | 0.89 | 1.15 | 84 | 108 | — |

| whole robot | value |
|---|---|
| bus voltage min / mean (lowest servo each tick) | 7.3 / 7.39 V |
| summed current mean / peak (raw) | 305 / 415 |
| summed current mean / peak (A*, unverified) | 1.98 / 2.70 A |
