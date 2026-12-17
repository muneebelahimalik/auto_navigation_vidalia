## Simulated, 200 held-out episodes per controller (true error)

### onion_dec

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 8.44 | 5.47 | 2.99 | 7.52 | 0.0043 | 0.0236 | 100.0 % |
| MPC (field setting) | 8.77 | 6.42 | 2.21 | 6.92 | 0.0168 | 0.0259 | 100.0 % |
| RL ppo2_ce6_s0 [v2] | 7.59 | 4.55 | 2.66 | 5.99 | 0.0096 | 0.0317 | 100.0 % |
| RL r2_du25_w0.0_s0 [v2] | 8.34 | 6.29 | 3.05 | 9.34 | 0.0244 | 0.0391 | 95.0 % |
| RL r2_du25_w0.3_s1 [v2] | 7.06 | 4.47 | 2.74 | 6.19 | 0.0079 | 0.0272 | 100.0 % |
| RL r2_du8_w0.3_s0 [v2] | 9.34 | 6.92 | 3.06 | 9.19 | 0.0253 | 0.0363 | 96.5 % |

### sluggish

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 10.78 | 8.00 | 3.51 | 10.47 | 0.0044 | 0.0333 | 100.0 % |
| MPC (field setting) | 10.37 | 7.52 | 2.52 | 7.73 | 0.0168 | 0.0299 | 100.0 % |
| RL ppo2_ce6_s0 [v2] | 9.25 | 6.10 | 3.13 | 7.92 | 0.0126 | 0.0433 | 100.0 % |
| RL r2_du25_w0.0_s0 [v2] | 9.99 | 8.05 | 3.40 | 11.61 | 0.0269 | 0.0476 | 94.0 % |
| RL r2_du25_w0.3_s1 [v2] | 8.74 | 5.99 | 3.15 | 8.41 | 0.0082 | 0.0364 | 100.0 % |
| RL r2_du8_w0.3_s0 [v2] | 11.75 | 9.99 | 3.30 | 12.68 | 0.0350 | 0.0439 | 93.5 % |

### responsive

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 6.74 | 4.02 | 2.43 | 5.46 | 0.0042 | 0.0152 | 100.0 % |
| MPC (field setting) | 7.76 | 5.87 | 1.93 | 6.33 | 0.0170 | 0.0228 | 100.0 % |
| RL ppo2_ce6_s0 [v2] | 6.51 | 4.06 | 2.25 | 5.18 | 0.0086 | 0.0226 | 100.0 % |
| RL r2_du25_w0.0_s0 [v2] | 6.98 | 5.03 | 2.84 | 7.82 | 0.0206 | 0.0329 | 96.5 % |
| RL r2_du25_w0.3_s1 [v2] | 5.95 | 3.74 | 2.38 | 5.24 | 0.0076 | 0.0200 | 100.0 % |
| RL r2_du8_w0.3_s0 [v2] | 7.39 | 4.81 | 2.79 | 7.18 | 0.0188 | 0.0294 | 97.5 % |

### onion_nov (old model)

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 10.19 | 7.36 | 5.16 | 9.17 | 0.0055 | 0.0181 | 100.0 % |
| MPC (field setting) | 9.19 | 6.46 | 3.21 | 8.46 | 0.0177 | 0.0234 | 100.0 % |
| RL ppo2_ce6_s0 [v2] | 9.74 | 7.62 | 7.08 | 9.45 | 0.0162 | 0.0338 | 100.0 % |
| RL r2_du25_w0.0_s0 [v2] | 16.11 | 16.46 | 16.65 | 17.53 | 0.0340 | 0.0524 | 78.0 % |
| RL r2_du25_w0.3_s1 [v2] | 11.01 | 9.71 | 8.02 | 11.21 | 0.0162 | 0.0351 | 100.0 % |
| RL r2_du8_w0.3_s0 [v2] | 11.68 | 10.53 | 9.66 | 11.85 | 0.0146 | 0.0465 | 100.0 % |

## Real field estimates replayed open-loop (11111 FOLLOW scans, 2 beds)

| Controller | Effort ×pursuit | Jerk ×pursuit | Peak \|ω\| (rad/s) |
|---|---|---|---|
| pure pursuit | 1.00 | 1.00 | 0.064 |
| MPC (field setting) | 1.82 | 6.23 | 0.157 |
| RL ppo2_ce6_s0 [v2] | 1.93 | 2.56 | 0.123 |
| RL r2_du25_w0.0_s0 [v2] | 2.66 | 4.22 | 0.277 |
| RL r2_du25_w0.3_s1 [v2] | 1.56 | 2.17 | 0.185 |
| RL r2_du8_w0.3_s0 [v2] | 1.86 | 2.66 | 0.167 |
