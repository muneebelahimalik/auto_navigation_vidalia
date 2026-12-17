## Simulated, 200 held-out episodes per controller (true error)

### onion_dec

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 8.44 | 5.47 | 2.99 | 7.52 | 0.0043 | 0.0236 | 100.0 % |
| MPC (field setting) | 8.77 | 6.42 | 2.21 | 6.92 | 0.0168 | 0.0259 | 100.0 % |
| RL ppo_onion_s1 | 8.10 | 5.19 | 2.98 | 7.49 | 0.0047 | 0.0383 | 100.0 % |
| RL follow_onion | 7.19 | 4.90 | 3.07 | 7.75 | 0.0084 | 0.0485 | 100.0 % |
| RL ppo2_ce2_s0 [v2] | 8.06 | 5.41 | 2.38 | 6.66 | 0.0080 | 0.0269 | 100.0 % |
| RL ppo2_ce6_s0 [v2] | 7.59 | 4.55 | 2.66 | 5.99 | 0.0096 | 0.0317 | 100.0 % |
| RL ppo2_ce6_s1 [v2] | 7.84 | 4.65 | 2.75 | 6.45 | 0.0098 | 0.0333 | 100.0 % |
| RL ppo2_ce12_s0 [v2] | 7.50 | 5.29 | 2.42 | 6.52 | 0.0194 | 0.0508 | 99.5 % |

### sluggish

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 10.78 | 8.00 | 3.51 | 10.47 | 0.0044 | 0.0333 | 100.0 % |
| MPC (field setting) | 10.37 | 7.52 | 2.52 | 7.73 | 0.0168 | 0.0299 | 100.0 % |
| RL ppo_onion_s1 | 10.16 | 7.22 | 3.38 | 9.54 | 0.0041 | 0.0469 | 100.0 % |
| RL follow_onion | 8.74 | 6.45 | 3.63 | 10.01 | 0.0082 | 0.0683 | 100.0 % |
| RL ppo2_ce2_s0 [v2] | 9.39 | 6.46 | 2.76 | 8.00 | 0.0081 | 0.0346 | 100.0 % |
| RL ppo2_ce6_s0 [v2] | 9.25 | 6.10 | 3.13 | 7.92 | 0.0126 | 0.0433 | 100.0 % |
| RL ppo2_ce6_s1 [v2] | 9.75 | 6.70 | 3.07 | 8.14 | 0.0140 | 0.0403 | 100.0 % |
| RL ppo2_ce12_s0 [v2] | 8.68 | 6.18 | 2.67 | 7.54 | 0.0200 | 0.0530 | 99.0 % |

### responsive

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 6.74 | 4.02 | 2.43 | 5.46 | 0.0042 | 0.0152 | 100.0 % |
| MPC (field setting) | 7.76 | 5.87 | 1.93 | 6.33 | 0.0170 | 0.0228 | 100.0 % |
| RL ppo_onion_s1 | 6.65 | 4.23 | 2.35 | 5.64 | 0.0053 | 0.0254 | 100.0 % |
| RL follow_onion | 6.14 | 3.99 | 2.29 | 5.43 | 0.0078 | 0.0255 | 100.0 % |
| RL ppo2_ce2_s0 [v2] | 7.18 | 4.95 | 2.03 | 5.98 | 0.0082 | 0.0205 | 100.0 % |
| RL ppo2_ce6_s0 [v2] | 6.51 | 4.06 | 2.25 | 5.18 | 0.0086 | 0.0226 | 100.0 % |
| RL ppo2_ce6_s1 [v2] | 6.55 | 3.90 | 2.42 | 5.56 | 0.0087 | 0.0260 | 100.0 % |
| RL ppo2_ce12_s0 [v2] | 6.89 | 5.06 | 2.39 | 6.45 | 0.0217 | 0.0545 | 100.0 % |

### onion_nov (old model)

| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | Self-estimate RMSE (cm) | Jerk | Effort \|ω\| | Success |
|---|---|---|---|---|---|---|---|
| pure pursuit | 10.19 | 7.36 | 5.16 | 9.17 | 0.0055 | 0.0181 | 100.0 % |
| MPC (field setting) | 9.19 | 6.46 | 3.21 | 8.46 | 0.0177 | 0.0234 | 100.0 % |
| RL ppo_onion_s1 | 8.57 | 4.95 | 4.44 | 7.28 | 0.0050 | 0.0216 | 100.0 % |
| RL follow_onion | 7.94 | 4.23 | 4.52 | 6.70 | 0.0088 | 0.0232 | 100.0 % |
| RL ppo2_ce2_s0 [v2] | 10.11 | 7.96 | 5.37 | 9.65 | 0.0132 | 0.0259 | 100.0 % |
| RL ppo2_ce6_s0 [v2] | 9.74 | 7.62 | 7.08 | 9.45 | 0.0162 | 0.0338 | 100.0 % |
| RL ppo2_ce6_s1 [v2] | 9.54 | 6.73 | 5.72 | 8.61 | 0.0120 | 0.0253 | 100.0 % |
| RL ppo2_ce12_s0 [v2] | 12.02 | 10.82 | 7.15 | 12.44 | 0.0329 | 0.0359 | 100.0 % |

## Real field estimates replayed open-loop (11111 FOLLOW scans, 2 beds)

| Controller | Effort ×pursuit | Jerk ×pursuit | Peak \|ω\| (rad/s) |
|---|---|---|---|
| pure pursuit | 1.00 | 1.00 | 0.064 |
| MPC (field setting) | 1.82 | 6.23 | 0.157 |
| RL ppo_onion_s1 | 1.96 | 1.33 | 0.083 |
| RL follow_onion | 2.24 | 2.44 | 0.163 |
| RL ppo2_ce2_s0 [v2] | 2.06 | 2.50 | 0.154 |
| RL ppo2_ce6_s0 [v2] | 1.93 | 2.56 | 0.123 |
| RL ppo2_ce6_s1 [v2] | 2.00 | 1.99 | 0.153 |
| RL ppo2_ce12_s0 [v2] | 3.54 | 5.11 | 0.225 |
