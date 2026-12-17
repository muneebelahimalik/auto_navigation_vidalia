# Change log and rollback guide — since the 2026-10-29 field visit

Purpose: keep track of every change made after the last field visit where
the perception loop ran at full speed (~7.9 scans/s), so that each one can be
switched off or rolled back if the field says so.

## Field reference points

| Date | Code | Loop rate | Notes |
|---|---|---|---|
| 2026-10-29 | `7e6cbc4` generation (before the SLAM rework) | **7.9 scans/s** | 180 m onion row; SLAM map collapsed to 7.9 m |
| 2026-11-06 | `43968a1` | **4.0 scans/s** | 3 beds + 2 U-turns, 446 m; 4 of 5 saved scans missing a whole left or right half of the forward view; self-reported lateral RMSE 9.6 cm (was 4–6 cm); SLAM heading wrong (turns read 563° / −443°) |

## Every change, newest first

| Commit | Date | Change | Affects driving? | Field status | Switch off without a code change |
|---|---|---|---|---|---|
| (this commit) | 2026-11-13 | **Wheel odometry kept listening**: the canbus subscription was wrapped in a 5 s timeout that cancelled a WORKING stream, so distances, row length, U-turn arc and approach distance all used the COMMANDED speed (2026-11-13 run: `odom_src=cmd` on all 19 267 scans). Now only the first message is timed out (same as the IMU heading); a failed subscription prints a line | Yes: distances become measured, not commanded | Unit-tested (old code fails the new tests); check for `[odometry] wheel speed available` and `odom_src=wheel` | roll back this commit |
| (this commit) | 2026-11-14 | **Each bed judged on its own relief after a U-turn** (`RowDetector.end_turn` → `_new_bed_memory`): the bed-presence and bed-end baselines survived U-turns, so a bed start with less relief than the previous bed read as `no-bed` → FOLLOW lost → APPROACH crept 3 m blind → DONE. Field: after the 2nd U-turn, MPC 11-13, MPC 11-14 and RL 11-14 stopped; pursuit 11-13 and 11-14 got through by luck (bed-3 entry relief ~7 cm vs ~4 cm). Real scans of the MPC 11-14 bed-3 entry: with bed 2's baseline 6/22 scans 'bed present', after the fix 22/22. Also: a turn ending straight in FOLLOW now resets the controller (MPC observer, RL integrator, pursuit integral) like the APPROACH path | Yes (U-turn re-entry) | Sim test + real-scan replay; not yet driven | roll back this commit |
| `90fe77f` | 2026-11-13 | **Odometry pose logged** for rebuilding the map offline with live SLAM off: telemetry `odom_x/odom_y/odom_th_deg/v_meas/w_meas/odom_src`, scan `index.csv` gains `mono` + the pose | No (logging only) | Unit-tested; first field use 2026-11-13 | — |
| `090a151` | 2026-11-10 | **LiDAR reader thread**: every packet is read in a background thread; navigation takes the newest *complete* scan, so a slow loop skips whole scans instead of getting half-scans | Yes (input data) | Lab test only: fake LiDAR + slow consumer → 0 of 8 scans partial (old path: 7 of 8) | `--lidar-reader inline` |
| `090a151` | 2026-11-10 | **numpy on one CPU core** (`OPENBLAS_NUM_THREADS=1` etc., set at the top of `row_follow.py`) — suspected cause of the 2× slowdown since the SLAM rework | Speed only | Not field-tested | prefix the command with `OPENBLAS_NUM_THREADS=6 OMP_NUM_THREADS=6` |
| `090a151` | 2026-11-10 | **SLAM rate limit** `--slam-hz 2` (mapping only) | Speed only | Not field-tested | `--slam-hz 0` |
| `090a151` | 2026-11-10 | **Half-scan guard** (bed mode): a scan with one side of the swath empty is skipped, the estimate held (≤ 5 in a row; after that it is used with confidence capped at 0.30, so a broken reader stops the robot instead of driving 26 cm off) | Yes (perception) | Sim: 4 of 5 halved → lateral max 16 cm without, < 1.1 cm with, all stages; real scans classified correctly | `--no-half-scan-guard` |
| `090a151` | 2026-11-10 | **Scan-health logging**: telemetry `pkts`, `scan_age_ms`, `lidar_skipped`, `scan_partial`, `fwd_cov`, `half_scan`, `loop_ms`; `summary.json` → `scan_health`; one line in the printed summary | No | — | — |
| `43968a1` | 2026-11-06 | Bed end: follow bare bed past the last onion (far-half absolute 2 cm relief floor) | Yes (row end) | Ran in the 3-bed run; rows 2–3 were 172 m (earlier same day 154 m). **Confirm it turned at the real bed end** | none (code) — roll back to `b1d002a` |
| `b1d002a` | 2026-11-06 | `--headland-arc-cap` (default 3 = unchanged) | Only if set | Turn 1 on 11-06 needed 10.2 m of wheel arc (> old 8.6 m limit) | omit the flag |
| `31c3293` | 2026-11-06 | `scripts/turn_gps_check.py` (offline analysis) | No | Used on 11-06 | — |
| `2937106` | 2026-11-06 | Telemetry `mono` + manifest clock stamps (logging) | No | OK | — |
| `261ec2c` | 2026-11-06 | `scripts/gnss_logger.py` (separate read-only process) | No (separate program) | Ran on 11-06; RTK never FIXED | don't start it |
| `ec5f300` | 2026-10-30 | **SLAM rework**: wheel odometry fed to SLAM, along-track limit, BLAS distance maths (5–6× cheaper on x86) | Mapping only, but **prime suspect for the 2× slowdown** (multi-core BLAS) | First field use 11-06: loop 4 scans/s; map heading still wrong | `--no-slam` (or the one-core setting above) |
| `7e6cbc4` | 2026-10-29 | Detect a leftover run holding the LiDAR port | No | Worked 11-06 | — |
| `cbaf03b` | 2026-10-29 | LiDAR startup check times out with a diagnosis | No | OK | — |
| `c3c5050` | 2026-10-29 | Raised-mount calibration 1.035 m / 15.7° / 0.9° | Yes | Used since; yaw ±1° uncertain | `--lidar-height/--lidar-tilt/--lidar-yaw` |

## Getting back to an earlier state

**1. Flags only (no code change) — "behave like 2026-11-06":**

```bash
OPENBLAS_NUM_THREADS=6 OMP_NUM_THREADS=6 python3 scripts/row_follow.py --auto --preset onion \
    --lidar-reader inline --slam-hz 0 --no-half-scan-guard  … (your usual flags)
```

**2. Whole code version (on the Brain):**

```bash
cd ~/auto_navigation_vidalia
git fetch origin
git checkout 43968a1      # exactly the code that ran on 2026-11-06
git checkout 7e6cbc4      # before the SLAM rework (≈ the 2026-10-29 generation;
                          # loses the bed-end fix, arc cap, GPS logger, scan-health)
git checkout 090a151      # the 2026-11-10 fixes (= main until the next change)
git checkout main         # back to the newest
```

Optional, so the names are easy to remember (tags could not be pushed from
the development session, so create them on the Brain once):

```bash
git tag field-2026-11-06 43968a1
git tag pre-slam-rework  7e6cbc4
```

## Field result 2026-11-13 — speed test (`runs/speedtest_20261113_194101/`)

Robot parked on an onion bed, perception only, 40 s per configuration.
(The first attempt logged no scans because the Brain had lost its LiDAR
address after a reboot. Fix: `sudo bash scripts/setup_lidar_network.sh` after
every power-up.)

| Configuration | scans/s | loop ms | incomplete % | half-scans % |
|---|---|---|---|---|
| 1 new defaults (thread reader, 1-core numpy, SLAM 2 Hz) | 3.6 | 225 | 1 | 1 |
| 2 old inline reader | 8.7 | 124 | **50** | **35** |
| 3 numpy on all cores | 2.9 | 328 | 2 | 1 |
| 4 SLAM unlimited | 4.0 | 203 | 1 | 1 |
| **5 no SLAM** | **7.7** | **119** | **1** | **1** |
| 6 as on Nov 6 | 4.7 | 197 | 72 | 52 |

Conclusions:
- **The SLAM thread is what halves the loop.** Throttled to 2 Hz it still
  costs ~100 ms per loop on the Jetson, presumably GIL contention with the
  driving loop. Without it, the loop runs at 7.7 scans/s.
- **Numpy on all cores makes it worse** (2.9 vs 3.6 scans/s), so the one-core
  setting stays.
- **The reader thread fixes the half-scans** (1 % vs 35–52 %). The old inline
  reader is fast only because it hands over broken scans.
- Decision for driving: **`--no-slam`** with the new defaults. Keep
  `--save-scans 2` so the map can be rebuilt offline from the saved scans.
  To do: move SLAM out of the driving process (separate process or offline).

## Field result 2026-11-13 — 3 onion beds, pure pursuit, `--no-slam` (`run_pursuit_20261113_201426`)

Command: `--auto --preset onion --controller pursuit --speed 0.20 --beds-left 2
--beds-right 0 --headland-arc-cap 4.5 --record --no-slam --save-scans 2`.

- 3 of 3 beds, 534 m of bed (172 / 183 / 179 m; commanded-speed odometry, see
  the odometry fix above; the summary's 717 m double-counted the last bed — fixed),
  49 min, **both U-turns completed on the IMU** (L 177.8°, R 178.0°; 8.0 m and
  7.3 m of arc, ~30 s each). First onion U-turns in the field.
- Loop 6.5 scans/s while driving (146 ms), **0 % half-scans**, 0.01 %
  incomplete; 0 obstacle stops, 0 FOLLOW losses mid-row; speed 0.19 ± 0.02 m/s.
- Self-reported tracking (the detector's own estimate, not ground truth):
  lateral RMSE 7.6 cm (rows 5.6 / 8.3 / 8.4), median |lateral| 1.9–4.0 cm,
  heading RMSE 2.1°.  The 41 cm maxima are at bed ends and post-turn re-entry;
  mid-row values over 20 cm are 1–8-scan spikes at confidence ~0.5.
- Re-entry after turn 2 was marginal: FOLLOW lost after 1.3 m (bed-presence
  gate read `no-bed`), APPROACH crept straight for 2.66 m of its 3.0 m limit
  before re-locking.  To investigate from the saved scans.
- `dropout_scans` (1 525) counts scans with no crop points; in bed-shape mode
  that is normal (young onions invisible), not LiDAR dropouts.

## Controller choice for the 2026-11-13 MPC / RL runs (same 3 beds)

All steady FOLLOW scans of the pursuit run (17 983 scans, 3 beds) replayed
open-loop through each controller; the pursuit replay reproduces the logged
command exactly (|ω| 0.0089 = 0.0089).  Ratios are to pursuit on the same
estimates; sim = onion profile, 200 held-out test episodes.

| Controller | Real: effort ×pursuit | Real: jerk ×pursuit | Real: peak rad/s | Sim xtrack cm | Sim jerk |
|---|---|---|---|---|---|
| pure pursuit | 1.00 | 1.0 | 0.110 | 9.7 | 0.010 |
| MPC, preset (noise 0.20, temp 0.3) | 2.9 | 8.7 | 0.19 | 8.1 | 0.031 |
| **MPC, noise 0.10, temp 0.1** | **2.1** | **4.9** | **0.15** | **8.5** | **0.018** |
| RL `follow_onion` (deployed ES) + slew 0.12 | 3.5 | 3.3 | 0.22 | 8.0 | 0.016 |
| **RL `ppo_onion_s1` + slew 0.12** | **2.7** | **0.9** | **0.09** | **8.6** | **0.007** |

Choice: MPC `--mpc-noise 0.10 --mpc-temp 0.1`; RL
`--policy policies/trainers/ppo_onion_s1.npz` (calmest learned policy on the
real estimates: lower peak and jerk than pursuit, better sim tracking).  The
preset is unchanged until these are confirmed in the field.  (MPC noise 0.07
was calmer still but lost the tracking edge in the sim — 9.3 cm.)

## GNSS logs from 2026-11-06 — no RTK fix, not usable as ground truth

`gnss_20261106_192425.jsonl` (15 min) and `gnss_20261106_194930.jsonl`
(52 min), logged read-only by `scripts/gnss_logger.py` (topics `/pvt`,
`/relposned`, `/ecef` on the gps service, 2.5 Hz).

- **No RTK solution at any time**: the status flags show only `diff_soln`
  (differential GPS), with no carrier-phase float or fixed flag.  Reported
  horizontal accuracy 0.4–0.8 m (first file), median 1.35 m (second file; 9 %
  of fixes with no position at all).  Base–rover accuracy (`/relposned`)
  0.4–1.1 m.  8–11 satellites.
- Along straight beds the track scatters 40 cm to 3 m about a straight line
  and wanders by metres over minutes (`results/gnss/gnss_tracks_20261106.png`),
  so it cannot measure a 5–10 cm cross-track error.
- To use it as ground truth later, the receiver must report a FIXED carrier
  solution, and FIXED must be checked: rover static on a marked point for
  10 min (scatter < 2 cm), then two marked points a taped distance apart.
- Field ground truth for the controller comparison: tire-track tape
  measurements at flagged stations (offset = (dL − dR)/2 from the outer onion
  rows).

## RL retrained on the November-refit onion simulator (2026-11-14) — no change of field policy

Simulator profile `onion_nov` (refit on the 11-13 and 11-14 pure-pursuit
runs, `a76551c`); PPO (gSDE) and ES, 3 seeds each, reward c_u 0.8 / c_du 8.0.
Scored by `scripts/select_onion_policy.py`: 200 held-out sim episodes, plus the
two MPC runs (11-13, 11-14; NOT used for the fit, 23 499 FOLLOW scans, 4 beds)
replayed open-loop through every controller.

| Controller | Sim xtrack cm | Sim heading ° | Sim jerk | Real \|ω\| ×pursuit | Real jerk ×pursuit | Real peak rad/s |
|---|---|---|---|---|---|---|
| pure pursuit | 9.37 | 4.64 | 0.0074 | 1.00 | 1.00 | 0.074 |
| MPC (noise 0.10, temp 0.1) | 8.34 | 3.62 | 0.0196 | 1.67 | 4.51 | 0.143 |
| **RL `ppo_onion_s1` (field policy)** | **8.60** | 4.45 | 0.0049 | 2.77 | **0.81** | **0.074** |
| RL `follow_onion` (ES, Oct) | 7.99 | 4.52 | 0.0082 | 3.41 | 3.66 | 0.228 |
| ES `onion_nov` s0 / s1 / s2 | **7.74 / 7.78 / 7.88** | 4.09 / 3.99 / 4.22 | 0.011 / 0.009 / 0.012 | 3.9 / 4.2 / 3.8 | 2.4 / 2.2 / 1.9 | 0.26 / 0.21 / 0.23 |
| PPO `onion_nov` s0 / s1 / s2 | 8.95 / 8.61 / 8.96 | 4.28 / 4.52 / 4.25 | 0.004 / 0.005 / 0.004 | 2.7 / 3.2 / 3.6 | 0.62 / 1.05 / 1.07 | 0.079 / 0.080 / 0.079 |

- No retrained policy beats `ppo_onion_s1` on both counts, so it stays the
  field RL policy.  On the field-fitted simulator it tracks better than pure
  pursuit (8.6 vs 9.4 cm) with lower jerk, and on unseen real estimates its
  jerk and peak steering are at or below pursuit's.
- The new ES policies track best in simulation (7.7–7.9 cm, better than MPC's
  8.3) but steer 4× pursuit's effort with 3× its peak on the real estimates,
  so they are an "aggressive" option only.
- Every learned policy steers 2.7–4× pursuit's effort on the real estimates:
  open-loop they react to estimate noise that pursuit's 2 m look-ahead filters.

## Field 2026-12-03 — frozen IMU heading during a U-turn

RL run `run_rl_20261203_203344` (left-first): bed 1 tracked well (165 m,
8.6 cm RMSE, 2.3° heading), then the first U-turn never ended.  Telemetry:
`turn_src=imu` but `turn_rot_deg` stayed **0.0 for the whole 55 s / 13 m
arc** — the filter service kept publishing (so it counted as fresh) but its
heading did not change.  The robot arced ~360° until the arc cap stopped it.
Not caused by the controller (RL only steers FOLLOW) and not by the bed end.
Pure pursuit's three turns earlier the same day worked.  Why the filter
heading froze is unknown (GPS corrections were connected that day; the
Brain's internet was dropping) — the new `filt_hdg_deg` / `filt_fresh`
telemetry will show it if it happens again.

Fix (`navigation/headland.py`): once the wheel heading has turned 90°, an IMU
that has moved < 5° is declared frozen for that turn and the turn uses the
wheel heading × `--turn-scrub-comp` (status `rot=…[wheel]`, telemetry
`turn_imu_frozen`).  (First version used "< 15 % of the wheel rotation" —
too close to a real mud stall, see below.)  Tests
`test_frozen_imu_falls_back_to_wheel_and_ends_near_half_turn`,
`test_heavy_slip_with_live_imu_is_not_called_frozen`,
`test_mud_stall_with_live_imu_is_not_called_frozen`.

**Same day, RL re-run `run_rl_20261203_211118` (wet headland):** turn 1
completed (177°, IMU), bed 2 tracked 162 m at 8.3 cm, turn 2 ran out of arc
budget at a real 127°.  The IMU was live (`filt_hdg_deg` moving); the robot
itself stalled three times for 4–6 s each while the wheels kept turning: real
rotation was only 16 % of the commanded rotation (127° for 805°; turn 1 31 %;
dry November turns ~45 %).  The arc cap (`--headland-arc-cap 4.5` = 12.9 m of
commanded arc) was spent before 178°.  Wet-headland option:
`--headland-arc-cap 7` (20 m) — the turn keeps trying instead of stopping.

## RL v2 for the onion field (2026-12-17) — new default `--controller rl` policy

Full account: `docs/RL_V2.md`.

**Diagnosis.** The December RL runs weaved with a period of about 20 s
(lateral autocorrelation −0.56 at lag 70). The IMU heading logged since
2026-12-03 showed why: the Amiga turns at only about 0.30× the commanded
rate, through a ~3 s lag. The training simulator had assumed 0.75×, instant
(R² 0.94 vs −4.6). The control step is about 0.15 s, not 0.1 s, and the
lateral offset is measured about 1.3 m ahead of the turning centre.

**New simulator profile `onion_dec`.** Identified robot response plus
perception noise refit with the deployed RL in the loop. It reproduces the
field RL weave and pure pursuit's November statistics.

**New policy `policies/onion_v2.npz`.**
- Memory features: 10 inputs, 1 441 parameters.
- Trained with the robot's slew limit in the loop and on a randomised robot
  response.
- Simulation, 500 fresh episodes: true cross-track 7.22 cm vs pursuit 8.50,
  MPC 8.87 and `ppo_onion_s1` 8.24. Better than pursuit in 91 % of paired
  episodes. Jerk 1.8× pursuit, 0.47× MPC.
- It loses only on the old "instant" robot model.

| Change | Affects driving? | Field status | Switch off |
|---|---|---|---|
| `--preset onion --controller rl` default policy `follow_onion.npz` → `onion_v2.npz` (`RLController` v2 path: feature builder, applied-action memory) | Yes, RL steering only | **Not yet driven** | `--policy policies/trainers/ppo_onion_s1.npz` (the 12-03 policy) |
| `scripts/make_run_schedule.py` RL command uses `onion_v2.npz` | Schedule only | — | edit the command |
| Simulator `model_v2` fields, `onion_dec` profile, single-draw estimate | No (offline) | — | — |
| `sim/evaluate.py` adds `est_rmse_m`, `xtrack_steady_m`, deployment-exact `field_*_act_fn` | No (offline) | — | — |

## Next field visit — what to run, in order

1. `bash scripts/field_speed_test.sh` (robot parked on a bed, ~5 min, does
   not move).  It runs six configurations, from "all new" to "as on Nov 6", and
   prints one table: scans/s, loop time, % incomplete scans, % half-scans.
   Send the `runs/speedtest_<time>/` folder.
2. If configuration 1 is near 8+ scans/s with ~0 % incomplete: drive one bed
   with the new defaults and `--record`; check the `scan health` line in the
   summary.
3. If not: keep the best configuration from the table and send the folder.
4. Copy the GPS files from `gnss/` (the 11-06 one is still on the Brain).
