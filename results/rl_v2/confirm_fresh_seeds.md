
### identified (500 fresh episodes, seeds 60000-60499)

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate steady RMSE (cm) | Jerk | Effort \|ω\| (rad/s) | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 8.50 ± 3.76 | 5.78 ± 2.89 | 2.95 | 7.52 | 0.0043 | 0.0227 | 100.0 % |
| MPC (field) | 8.87 ± 4.31 | 6.68 ± 4.15 | 2.22 | 7.03 | 0.0167 | 0.0255 | 100.0 % |
| RL ppo_onion_s1 (Dec field) | 8.24 ± 4.02 | 5.59 ± 3.12 | 2.92 | 7.51 | 0.0047 | 0.0366 | 100.0 % |
| RL onion_v2 | 7.22 ± 3.16 | 4.81 ± 2.46 | 2.76 | 6.32 | 0.0078 | 0.0266 | 100.0 % |

### hard entry (500 fresh episodes, seeds 60000-60499)

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate steady RMSE (cm) | Jerk | Effort \|ω\| (rad/s) | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 10.68 ± 5.11 | 6.23 ± 3.15 | 3.72 | 8.29 | 0.0045 | 0.0274 | 100.0 % |
| MPC (field) | 11.05 ± 5.56 | 7.28 ± 4.44 | 2.70 | 7.23 | 0.0170 | 0.0280 | 100.0 % |
| RL ppo_onion_s1 (Dec field) | 10.87 ± 6.07 | 6.29 ± 4.06 | 3.49 | 7.83 | 0.0046 | 0.0390 | 99.8 % |
| RL onion_v2 | 9.35 ± 4.96 | 5.03 ± 2.60 | 3.52 | 6.79 | 0.0112 | 0.0313 | 100.0 % |

### sluggish (500 fresh episodes, seeds 60000-60499)

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate steady RMSE (cm) | Jerk | Effort \|ω\| (rad/s) | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 10.75 ± 4.70 | 8.23 ± 3.59 | 3.49 | 10.45 | 0.0044 | 0.0325 | 100.0 % |
| MPC (field) | 10.30 ± 5.00 | 7.72 ± 4.46 | 2.53 | 7.89 | 0.0167 | 0.0297 | 100.0 % |
| RL ppo_onion_s1 (Dec field) | 10.25 ± 5.19 | 7.72 ± 3.78 | 3.37 | 9.78 | 0.0041 | 0.0466 | 100.0 % |
| RL onion_v2 | 8.84 ± 3.93 | 6.30 ± 2.80 | 3.15 | 8.44 | 0.0083 | 0.0357 | 100.0 % |

### responsive (500 fresh episodes, seeds 60000-60499)

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate steady RMSE (cm) | Jerk | Effort \|ω\| (rad/s) | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 6.95 ± 3.06 | 4.42 ± 2.64 | 2.45 | 5.57 | 0.0042 | 0.0147 | 100.0 % |
| MPC (field) | 7.95 ± 3.92 | 6.11 ± 3.99 | 1.96 | 6.37 | 0.0169 | 0.0228 | 100.0 % |
| RL ppo_onion_s1 (Dec field) | 6.91 ± 3.28 | 4.53 ± 2.96 | 2.36 | 5.65 | 0.0053 | 0.0248 | 100.0 % |
| RL onion_v2 | 6.16 ± 2.71 | 4.08 ± 2.43 | 2.43 | 5.31 | 0.0076 | 0.0196 | 100.0 % |

### old model (onion_nov) (500 fresh episodes, seeds 60000-60499)

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate steady RMSE (cm) | Jerk | Effort \|ω\| (rad/s) | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 10.41 ± 5.16 | 7.59 ± 3.85 | 5.24 | 9.29 | 0.0055 | 0.0176 | 100.0 % |
| MPC (field) | 9.56 ± 5.40 | 6.79 ± 4.25 | 3.26 | 8.75 | 0.0176 | 0.0227 | 100.0 % |
| RL ppo_onion_s1 (Dec field) | 8.85 ± 5.04 | 5.17 ± 3.21 | 4.53 | 7.41 | 0.0051 | 0.0209 | 100.0 % |
| RL onion_v2 | 11.27 ± 4.79 | 10.03 ± 4.45 | 8.34 | 11.39 | 0.0172 | 0.0353 | 100.0 % |
