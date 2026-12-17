# Field experimental plan — steering-controller comparison in Vidalia onion beds

Purpose: compare three steering controllers — **pure pursuit (PP)**, **MPC
(MPPI)** and **RL (PPO policy)** — for autonomous bed following with headland
U-turns, in **transplanted** and **direct-seeded** onion fields, with
replication, randomisation and an independent ground truth, so the results
can be published.  Everything except the steering law is held fixed.

Schedules: `scripts/make_run_schedule.py`.  Data sheets: `docs/field_sheets/`.
Simulation companion (predictions to compare against):
`docs/SIMULATION_METHODS.md`.

---

## 1. Questions and hypotheses

| # | Question | Hypothesis (H1) | Test |
|---|---|---|---|
| Q1 | Do the controllers differ in **tracking accuracy** (true cross-track error)? | MPC and RL ≤ PP (sim: PP 9.4, MPC 8.3, RL 8.6 cm) | Mixed model on bed-pass RMSE; pairwise contrasts; **equivalence** test, margin ±2 cm |
| Q2 | Do they differ in **smoothness** (steering effort, jerk)? | PP ≈ RL < MPC (field so far: MPC jerk ≈ 4.8× PP) | Mixed model on log(jerk), log(effort) |
| Q3 | Does **crop establishment** (transplanted vs direct-seeded) change accuracy or the controller ranking? | Direct-seeded (smaller, sparser plants early) relies more on bed shape → larger error | Controller × establishment interaction |
| Q4 | Does **growth stage** change it? | Error grows with canopy (sim: mature/lodged worst) | Controller × stage interaction |
| Q5 | Are **headland turns and re-entry** equally reliable? | No difference (turn is controller-independent; re-entry steering is not) | GLMM (binomial) on turn success; landing offset |
| Q6 | Is the robot's **self-estimate** of its offset unbiased? | Self-estimate ≈ truth (bias < 2 cm) | Agreement analysis (Bland–Altman) at stations |
| Q7 | Do **simulation rankings** predict field rankings? | Yes for smoothness; tracking within CI | Compare sim predictions with field estimates |

Primary outcome: **true cross-track RMSE per bed pass** (Q1).  Everything else
is secondary and labelled as such.

---

## 2. Factors

| Factor | Levels | Type | How it is handled |
|---|---|---|---|
| **Controller** | PP, MPC (noise 0.10, temp 0.1), RL (`onion_v2`, docs/RL_V2.md) | Fixed, **treatment** | Randomised within session (Graeco-Latin square, §4) |
| **Crop establishment** | Transplanted (TP), direct-seeded (DS) | Fixed | Between fields — see confounding note below |
| **Growth stage** | e.g. early / mid / late (defined by **measured** plant height, not date) | Fixed | One field visit per stage |
| Field | ≥ 1 per establishment (ideally 2) | Random, nested in establishment | Block |
| Session | 3 per visit | Random | Block; each controller once per session |
| Bed set | 3 sets of 3 adjacent beds per visit | Random, nested in field | Each controller once per bed set |
| Bed | 9 per visit | Random, nested in bed set | Repeated measures |
| Run position | 1st / 2nd / 3rd in the session | Nuisance | Balanced by the square |
| Pass direction | Out / back (alternates in serpentine) | Nuisance covariate | Same for all controllers; in model |
| First-turn direction | Left / right | Nuisance | Balanced over two visits (§4) |

**Confounding warning.** If there is only **one** transplanted and **one**
direct-seeded field, "establishment" and "field" are the same thing: any
difference could be soil, slope, bed shape or the field itself.  Two fields
per establishment separate them; with one each, report establishment as a
**descriptive** comparison, not a tested effect.

---

## 3. Units, replication and pseudo-replication

| Level | What it is | Counts as a replicate for… |
|---|---|---|
| **Run** | One 3-bed serpentine (bed, U-turn, bed, U-turn, bed) by one controller | Reliability, turns per run, interventions |
| **Bed pass** | One traverse of one bed | **Primary unit** for tracking (Q1–Q4) |
| Station | Tape measurement every 10 m along a bed | **Sub-samples** of a bed pass → summarised to one RMSE per pass |
| Scan | One LiDAR scan (~7 per second) | **Never** a replicate (thousands per pass, strongly autocorrelated) |
| Turn | One headland U-turn | Unit for Q5 (2 per run) |

Using scans or stations as n would be **pseudo-replication**: hundreds of
"replicates" that are really one bed pass.

### Sample size (from this season's data)

Bed-to-bed spread of self-reported RMSE: PP 5.6–8.4 cm, MPC 5.4–9.5 cm →
SD ≈ 1.5 cm.  For a paired comparison (same bed set, two controllers), with
paired SD σ_d ≈ 1.5–2 cm, detecting a **1.5 cm** difference (α = 0.05, power
0.8) needs n ≈ 7.85 (σ_d/δ)² ≈ **8–14 bed passes per controller per
condition**.  One visit (§4) gives **9 bed passes per controller**; two visits
per condition give 18.  Re-estimate σ_d from the first visit's **tape**
measurements and adjust.

---

## 4. Design within one field visit — Graeco-Latin square

Choose **9 adjacent, fully planted beds** of equal length, grouped into three
**bed sets** of 3 (A, B, C).  Three **sessions** (e.g. day 1 morning,
afternoon; day 2 morning).  In each session every controller drives **its own
bed set**, so tracks of different controllers never share a furrow that day.

| | Bed set A | Bed set B | Bed set C |
|---|---|---|---|
| **Session 1** | Ctrl 1 · run 1st | Ctrl 2 · run 2nd | Ctrl 3 · run 3rd |
| **Session 2** | Ctrl 2 · run 3rd | Ctrl 3 · run 1st | Ctrl 1 · run 2nd |
| **Session 3** | Ctrl 3 · run 2nd | Ctrl 1 · run 3rd | Ctrl 2 · run 1st |

Over the visit each controller drives **every bed set once**, runs **in every
session once**, and takes **every run position once**, so bed, time-of-day and
order effects are balanced.  Which controller is "Ctrl 1", which physical
beds are "A", and the session order are **randomised** per visit with a
recorded seed:

```bash
python3 scripts/make_run_schedule.py --field TP1 --visit 1 --seed 101 --csv docs/field_sheets/TP1_v1_schedule.csv
```

The script also prints each run's exact command.  **Turn direction:** in a
3-bed serpentine the first U-turn is left when sweeping left
(`--beds-left 2`) and right when sweeping right (`--beds-right 2`).  The
script alternates the start side so every controller gets 2:1 left/right
first turns per visit and **3:3 over two visits**.

### Per run (≈ 1.5 h)

| Step | Time |
|---|---|
| Robot to the start stake of the bed set, centred and aligned; check `row=0/3` on the first status line | 5 min |
| Drive 3 beds (~165 m each at 0.19 m/s) + 2 U-turns | ~45–50 min |
| Ground truth: tape at every station of the 3 beds (2 people) | ~25–30 min |
| Copy files, note conditions | 5 min |

One visit ≈ 9 runs ≈ **13–14 h ≈ 2 field days**.  Measuring every **20 m**
instead of 10 m halves the tape time; keep 10 m if possible for the first
visit to estimate variance.

### Total effort

| Scope | Visits | Runs | Bed passes / controller | Field days |
|---|---|---|---|---|
| **Minimum publishable** — 1 TP + 1 DS field × 2 stages | 4 | 36 | 36 (9 per condition) | ~8 |
| **Recommended** — 2 TP + 2 DS fields × 2 stages | 8 | 72 | 72 (18 per condition) | ~16 |
| Full — 2 + 2 fields × 3 stages | 12 | 108 | 108 | ~24 |

If time is short, keep the square intact and drop a stage or a field — never
drop a controller from a session.

---

## 5. What is held fixed (record in every manifest)

| Item | Value | Check |
|---|---|---|
| Software | **One frozen git commit for the whole season** (tag it, e.g. `field-2026-12`) | `manifest.json` → `git_commit`, `git_dirty: false` |
| Preset / speed | `--preset onion --speed 0.20`, `--headland-arc-cap 4.5`, `--no-slam`, `--save-scans 2` | Schedule commands |
| Controller settings | MPC noise 0.10 / temp 0.1 / drift gain 0.05; RL `onion_v2` + slew 0.12 | Startup lines |
| LiDAR calibration | 1.035 m / 15.7° / 0.9° | Re-check with `diag_pitch_rings.py` if the mount is touched |
| Loop health | ≥ 7 scans/s, 0 % half-scans | `bash scripts/field_speed_test.sh` once per field day |
| Network | `sudo bash scripts/setup_lidar_network.sh` after every power-up | LiDAR validate passes |
| Battery | Start each session above an agreed level | Note on run sheet |
| Operator | Same operator role, same e-stop rules | Run sheet |

---

## 6. Ground truth (independent of the robot)

Everything the robot logs about its own offset is its **own estimate**: if the
LiDAR fit is biased, the robot steers to the wrong place and still reports a
small error.  Ground truth measures where the robot **physically drove**,
with instruments that do not use the robot's sensors.  Two complementary
layers:

| Layer | Gives | Accuracy | Needs |
|---|---|---|---|
| **A. Tire-track tape** (primary) | Absolute offset from the bed centre at stations | ~1 cm | Tape, flags, 2 people, ~25 min per run |
| **B. RTK track** (secondary, if verified) | Continuous path: weave between stations, U-turns, landing offset, true distance and speed | ~2 cm (only when FIXED **and** verified) | Working RTK on the Amiga, `gnss_logger.py` running |

A alone is enough for the paper.  B adds the continuous shape; A anchors B.

### 6.1 Layer A — tire-track tape measurement

**Before the visit (once per bed set):**
1. Mark the **bed start** of each bed with a stake on the shoulder (not in
   the furrow).  Tape the bed length once (beds in a field are equal).
2. Put a numbered flag on the bed shoulder every **10 m** from 5 m after the
   start to 5 m before the end (the robot is turning or entering in the
   first/last metres).  Same station positions on every bed.
3. Measure on the robot: **wheel track** (centre-to-centre of the left and
   right tire treads; nominal 1.918 m) and **tire tread width**, and the
   distance from the LiDAR to the robot's centre (for 6.3).  Write them on the
   run sheet once.

**Reference line = bed centre.** At each station the bed centre is the
midpoint between the two **outer onion rows** (nominally ±0.42 m).  For
direct-seeded beds with tiny plants use the seed lines (or the two bed
shoulders, consistently for the whole visit).

**After each run, at every station of its 3 beds:**
- `dL` = outer-LEFT onion row → **centre** of the left tire track,
- `dR` = outer-RIGHT onion row → **centre** of the right tire track,
  where left/right are as seen **looking in the robot's direction of travel on
  that bed** (write the pass direction on the sheet).
- Measure perpendicular to the bed (lay the tape square to the row).  If the
  track centre is hard to see, measure to the **inside edge** of the tread
  and add half the tread width — but do the same everywhere.

**Compute (the analysis does this):**
- **True offset = (dL − dR) / 2**  (+ = robot RIGHT of the bed centre).
- **Check = dL + dR ≈ wheel track − outer-row spacing** (≈ 1.918 − 0.838 =
  1.08 m).  A station off by more than ~3 cm is a measuring error or a
  skewed/smeared track — re-measure or mark it.
- Per bed pass: true RMSE, mean (= bias), SD, max |offset|.

Using both tires cancels most of the error in judging the bed centre and the
track centre, and the check catches mistakes immediately in the field.

**Repeatability:** on the first visit two people measure the same 20
stations independently; report the difference (expected ≤ 1 cm).

**Track overlap between sessions** (a bed set is driven once per session):
rake/drag the furrows after each session's measurements, or mark the path
with a different chalk/paint colour per controller, or use fresh beds every
session (§4).

### 6.2 Layer B — RTK GPS track

RTK can't see tire marks, but it measures where the **antenna** was, so it
gives the path between stations and through the U-turns.

1. **Get a FIXED solution** — the 2026-11-06 logs never had one (differential
   only, 0.4–1.4 m).  Check the receiver/caster status in the Emlid app (base
   streaming, rover receiving corrections, solution **FIX**, correction age a
   few seconds).  Do not start a second NTRIP client or open the GNSS serial
   port alongside the existing GPS service; credentials stay in the Emlid /
   Amiga configuration, never in logs or reports.
2. **Verify it — FIXED alone is not proof.** (a) Static: robot parked
   10 min, positions scatter < 2 cm. (b) Baseline: two stakes 10 m apart,
   taped; park the antenna over each; GPS distance = tape ± 2 cm.
3. **Antenna lever arm:** mount the antenna on the robot's **centreline**
   (then heading does not affect the cross-track position); tape its
   forward/side offset from the robot centre and write it down.
   Check with the logs: `python3 scripts/gnss_check.py gnss/gnss_<ts>.jsonl
   --static` (parked 10 min) and `--baseline A:B C:D --taped 10.0` (antenna
   over stake A during seconds A–B, over stake B during C–D).
4. **Log it on the side** (read-only, separate terminal, does not affect
   driving): `nice -n 10 python3 scripts/gnss_logger.py` before the run,
   Ctrl+C after.  Its status line shows the live accuracy, satellites and
   status flags; `gnss_check.py` summarises a finished log.
   Each line carries `mono`, the **same clock** as the robot's
   `telemetry.jsonl`, so the GPS track joins the robot log exactly.
5. **Use:** per bed, the RTK track's deviation from its best-fit straight line
   = the **weave** (continuous, physical); the tape stations give the
   **absolute offset** of that line from the bed centre.  RTK also gives each
   U-turn's real path and landing offset, the true distance travelled and the
   true speed.  Report RTK results only from runs whose fix passed step 2.

### 6.3 Linking tape stations to the robot's own estimate (Q6)

- **Robot frame vs bed frame.** The robot logs `lateral` with
  + = bed centre to the RIGHT of the robot, i.e. the robot is LEFT of centre;
  the tape offset is + = robot right.  Robot's estimate in tape convention =
  −`lateral`.
- **Where it is measured.** `lateral` refers to the LiDAR position, ahead of
  the robot centre; the tire tracks record the robot body.  With heading
  error θ the robot centre sits ≈ d·sin θ to the side of the LiDAR position
  (d = LiDAR-to-centre distance from 6.1 step 3: ~4 cm at 2° for d ≈ 1.1 m),
  so the analysis corrects it.
- **Which scan belongs to which station.** Bed lengths are equal and known,
  so station position along the bed comes from `row_dist` in the telemetry,
  normalised per bed (odometry still integrates commanded speed, so its scale
  can be off by a few %).  For exact sync, stand two **tall poles** (1–1.5 m)
  beside the bed, outside the wheel paths, at two known stations: they appear
  in the saved LiDAR scans and pin the along-bed position.  With RTK running,
  GPS position gives it directly.
- **Simplest robust comparison** (no station-level sync needed): per bed
  pass, compare the **mean and RMSE of the tape offsets** with the mean and
  RMSE of the robot's estimate over the same stretch (5 m from the start to
  5 m from the end).  Station-by-station agreement (Bland–Altman) is the
  stronger version when sync is available.

## 7. Responses

| Response | Unit | Source | Level |
|---|---|---|---|
| **True cross-track RMSE** (primary) | cm | Tape (§6) | Bed pass |
| True bias, max \|offset\| | cm | Tape | Bed pass |
| Self-reported cross-track RMSE, heading RMSE | cm, ° | `telemetry.jsonl` / `per_row.csv` | Bed pass |
| Self-estimate error (self − truth) | cm | Tape + telemetry | Station → bed pass |
| Steering effort \|ω\|, jerk | rad/s | Telemetry | Bed pass |
| Speed mean / SD | m/s | Telemetry | Bed pass |
| Interventions (operator take-over, e-stop, manual restart) | count / 100 m | Run sheet + telemetry | Run |
| Crop damage: plants run over or wheel on bed | count / bed | Walk the bed after the run | Bed pass |
| U-turn success (lands on the correct next bed, no help) | yes/no | Run sheet, `turns.csv` | Turn |
| U-turn landing offset | cm | Tape at the first two stations of the next bed | Turn |
| U-turn time, arc length, final rotation | s, m, ° | `turns.csv` | Turn |
| Bed-end stop error (stop point − real bed end) | m | Tape | Bed pass |
| Loop health (scans/s, half-scans) | — | `summary.json` | Run |

Steady-state tracking excludes the first and last 10 m of each bed;
entry (first 10 m after a turn) and bed-end behaviour are reported
separately.

---

## 8. Covariates to record (each run)

Plant height at 5 stations per bed set, leaf count / stage, plant spacing
gaps; bed-top relief (the robot logs `bed_contrast_m`); soil moisture
(visual class or probe), surface (crusted / loose / wet), weeds (class);
weather (wind, sun/cloud, rain in last 24 h), time of day; battery level;
`manifest.json` commit; any hardware change.

---

## 9. Safety, interventions and stopping rules

- E-stop within reach at all times; one person walks behind during U-turns.
- **Intervention** = any operator action that changes the robot's motion
  (e-stop, joystick, manual restart).  Log time, place (bed, metres), reason.
- If a run stops (e.g. after a U-turn): note it as an intervention, drive the
  robot to the next bed start with the joystick, and finish with the
  single-bed command for that controller.  The run still counts.
- Abort the session (not the controller) for rain, a mechanical fault or a
  LiDAR/network failure; resume with the **same** schedule row later.
- Never change software, presets or calibration inside a visit.  If a fix is
  unavoidable, start a new visit (new seed) and record the commit.

---

## 10. Analysis plan (fixed before the data)

**Primary model (Q1–Q4):** linear mixed model on bed-pass true RMSE (log
scale if residuals are skewed):

```
log(RMSE) ~ Controller * Establishment * Stage + PassDirection + RunPosition
            + (1 | Field) + (1 | Field:Visit:Session) + (1 | Field:Bed)
```

- Estimated marginal means with 95 % CIs; pairwise controller contrasts with
  Holm correction.
- **Equivalence** (TOST, margin ±2 cm on the original scale): "no meaningful
  difference" is a valid, publishable result.
- With one field per establishment, drop `(1 | Field)` and report
  establishment descriptively (§2).

**Secondary:** same model for log(jerk), log(effort), heading RMSE.
Interventions: Poisson GLMM with log(distance) offset.  Turn success:
binomial GLMM with turn direction and controller.  Self-estimate vs truth:
Bland–Altman (bias, 95 % limits of agreement) per controller and stage.
Sim-to-real (Q7): plot sim prediction vs field mean ± CI per controller.

**Reporting:** n at every level, all runs including failed ones (no
exclusions except documented equipment failures), software commit, raw data
deposited (`pack_run.py` packs + tape sheets).

---

## 11. Data management

| Item | Where |
|---|---|
| Schedule (with seed) | `docs/field_sheets/<field>_v<visit>_schedule.csv` |
| Run sheet | `docs/field_sheets/run_log_template.csv` (one row per run) |
| Tape measurements | `docs/field_sheets/ground_truth_template.csv` (one row per station) |
| Robot data | `runs/run_<controller>_<time>/` → `pack_run.py` → `field_data/` |
| Photos | One per bed set per visit (canopy), plus any failure |

---

## 12. Threats to validity

| Threat | Mitigation |
|---|---|
| Establishment confounded with field | ≥ 2 fields per establishment, or descriptive only |
| Day / light / soil drying trends | Sessions as blocks; run position balanced |
| Order and learning effects (operator, soil compaction) | Graeco-Latin square |
| Overlapping tracks | Furrow smoothing, colour marking, or fresh beds (§6) |
| Self-reported metrics biased | Tape ground truth is the primary outcome |
| One RL policy, one MPC setting | State them; generalising to "RL" or "MPC" is out of scope |
| Software changes mid-season | Frozen tagged commit |
| Wheel odometry on commanded speed | Station alignment normalised per bed; fix pending (`diag_canbus_topics.py`) |
| Known re-entry weaknesses (straight post-turn creep, angled exit leg) | Count as interventions; report |

---

## 13. Before the first visit (checklist)

- [ ] Re-entry fix (`9975632`) driven once on all three controllers.
- [ ] Freeze and tag the season's commit.
- [ ] Wheel-speed topic found (`scripts/diag_canbus_topics.py`), or the
      odometry limitation is accepted and stated.
- [ ] Tape protocol rehearsed on one bed; repeatability measured.
- [ ] Track-overlap option chosen (§6).
- [ ] Schedules generated with recorded seeds for every planned visit.
- [ ] Data sheets printed or on a tablet.
