## Simulated, 200 held-out episodes per controller (true error)

### onion_dec

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 8.44 | 5.47 | 2.99 | 7.52 | 0.0043 | 0.0236 | 100.0 % |
| MPC (field setting) | 8.77 | 6.42 | 2.21 | 6.92 | 0.0168 | 0.0259 | 100.0 % |
| RL r2_du25_w0.3_s1 [v2] | 7.06 | 4.47 | 2.74 | 6.19 | 0.0079 | 0.0272 | 100.0 % |
| RL r3_w0.3_s2 [v2] | 7.85 | 5.28 | 2.76 | 6.96 | 0.0135 | 0.0357 | 99.5 % |
| RL r3_w0.5_s1 [v2] | 8.64 | 5.64 | 2.81 | 7.09 | 0.0091 | 0.0250 | 100.0 % |

### sluggish

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 10.78 | 8.00 | 3.51 | 10.47 | 0.0044 | 0.0333 | 100.0 % |
| MPC (field setting) | 10.37 | 7.52 | 2.52 | 7.73 | 0.0168 | 0.0299 | 100.0 % |
| RL r2_du25_w0.3_s1 [v2] | 8.74 | 5.99 | 3.15 | 8.41 | 0.0082 | 0.0364 | 100.0 % |
| RL r3_w0.3_s2 [v2] | 9.65 | 7.27 | 3.11 | 9.83 | 0.0204 | 0.0451 | 97.0 % |
| RL r3_w0.5_s1 [v2] | 11.15 | 8.55 | 3.16 | 10.17 | 0.0160 | 0.0324 | 99.0 % |

### responsive

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 6.74 | 4.02 | 2.43 | 5.46 | 0.0042 | 0.0152 | 100.0 % |
| MPC (field setting) | 7.76 | 5.87 | 1.93 | 6.33 | 0.0170 | 0.0228 | 100.0 % |
| RL r2_du25_w0.3_s1 [v2] | 5.95 | 3.74 | 2.38 | 5.24 | 0.0076 | 0.0200 | 100.0 % |
| RL r3_w0.3_s2 [v2] | 6.66 | 4.42 | 2.43 | 6.01 | 0.0111 | 0.0281 | 99.5 % |
| RL r3_w0.5_s1 [v2] | 6.89 | 4.18 | 2.43 | 5.56 | 0.0067 | 0.0185 | 100.0 % |

### onion_nov (old model)

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 10.19 | 7.36 | 5.16 | 9.17 | 0.0055 | 0.0181 | 100.0 % |
| MPC (field setting) | 9.19 | 6.46 | 3.21 | 8.46 | 0.0177 | 0.0234 | 100.0 % |
| RL r2_du25_w0.3_s1 [v2] | 11.01 | 9.71 | 8.02 | 11.21 | 0.0162 | 0.0351 | 100.0 % |
| RL r3_w0.3_s2 [v2] | 11.96 | 11.50 | 10.24 | 12.85 | 0.0127 | 0.0484 | 100.0 % |
| RL r3_w0.5_s1 [v2] | 10.66 | 8.82 | 7.50 | 10.38 | 0.0144 | 0.0343 | 100.0 % |

## Real field estimates replayed open-loop (5476 FOLLOW scans, 1 beds)

| Controller | Effort ×pursuit | Jerk ×pursuit | Peak \|ω\| (rad/s) |
|---|---|---|---|
| pure pursuit | 1.00 | 1.00 | 0.064 |
| MPC (field setting) | 1.89 | 7.21 | 0.126 |
| RL r2_du25_w0.3_s1 [v2] | 1.42 | 2.15 | 0.185 |
| RL r3_w0.3_s2 [v2] | 2.70 | 3.46 | 0.203 |
| RL r3_w0.5_s1 [v2] | 1.50 | 1.98 | 0.143 |
