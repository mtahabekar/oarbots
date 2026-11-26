# Simulation re-runs (25 Nov 2026 on)

Procedure: `docs/fabric-analysis-procedure.md` §9; plan: `docs/fabric-ral-paper-plan.md` §8.2. The 15-16 Nov study
(tag `sim-eval-2026-11-16`, `experiments/sim_eval/results/`) is read, never written.

**Design changed on 25 Nov (user):** the simulation is not a copy of the hardware experiments. It is a fair, isolated
test of the loop and its safety layers: no errors from the setup (exact hand input, exact calibration, no drift), hand
motion within the robots' speed limit, the default simple box, no limitations that cause violations (no arm lag or
delivery loss, no workspace walls), the carbon sheet. Violations happen only where they are made on purpose (pulls with
no solution, conflicts between the stretch guard and obstacle avoidance). The updated warm-up and the stretch + bending
identification are added. R4 (real hand paths: faster than the robots), R5 (injected setup errors) and R7 (workspace
limits) were dropped with this change.

```bash
scripts/hw/fabric_run.sh rerun r1 prepare|fit|replay|table        # offline: the 14 S1 datasets, hardware-era twin
scripts/hw/fabric_run.sh rerun r2 script|record|fit|replay|table   # identification with known truth (Isaac + offline)
scripts/hw/fabric_run.sh rerun r2d config|fit|replay|table         # warm-up test from a distorted twin (offline)
scripts/hw/fabric_run.sh rerun r3 run|score                        # reliability and reproducibility (Isaac)
scripts/hw/fabric_run.sh rerun r6 run|score|figure                 # controlled conflicts (Isaac)
experiments/sim_eval/rerun/queue_isaac.sh [r2 r3 r6]                # the Isaac part in order (skips finished runs)
```

Data: `$SIM_EVAL_DATA/rerun_2026-11/<r#>/` (external drive). Results: `experiments/sim_eval/results_rerun/<r#>/` with
`provenance.json` (both commits, dirty files, settings). Isaac runs and offline GPU jobs never run together.

## The clean bench (`common.py`)

| | Setting |
| --- | --- |
| Plant | Isaac fabric cell, carbon sheet with a hidden material: A nominal, S stretch x0.5 and bending x3 (weft/warp `tri_ke`, all `edge_ke`); fine 56 x 56 mesh with 3 x 3 grip patches (3 cm), or the matched 28 x 28 mesh with 2 x 2 patches (the twin's own class: exact truth) |
| Hands | exact (`hands:=oracle`, the plant's hand positions); scripted, peak speed <= 0.15 m/s |
| Arms | the plant's own servo; no added lag, full delivery, no workspace walls; follower cap 0.15 m/s |
| Obstacle | the default table box (0.44 x 0.44 x 0.32 m, centred); the twin knows it exactly (box + its capsule) |
| Cameras | all three (estimator, depth for the identification) |
| Twin | carbon nominal, 28 x 28, 8 x 6, the 3 cm patch grips (matching the plant's clamp), self-contact off, margin 9.5 cm, 0.15 m/s, guard slack 3.5 cm, delay 0.15 s, estimator feedback on, no online adaptation; stretch and bending from R2's identification for the closed loop |
| Warm-up | the updated 194 s, 24-hold warm-up (`experiments/hardware/cell/twin.yaml`), the simulated person reacting 2 s after each cue |
| Identification | Stretch and bending only (user, 25 Nov evening): `static-fit` at `fit-apply`'s numerics with the grips held at their exact measurements (`--no-grips`): stretch on the still hold, bending on the person's cue moves (`--patch-grips`); each hypothesis from a settled sag shape (as `fit-apply`) or from the live twin's state (`--start-from twin`). The grip stage is never run in simulation: the grips there are exact, so it has nothing to correct. The earlier grip-fitted fits are kept on the drive as a record and not reported |

## Studies

| # | What | Runs |
| --- | --- | --- |
| R1 | S3 replay decomposition with the hardware-era twin (point grips, self-contact off) on the 14 recorded S1 datasets; calibration = stretch and bending fitted with the grips held (sag start); offline | grip-fitted version done 25 Nov morning (withdrawn); grips-held version redone 25 Nov evening |
| R2 | identification with known truth: {matched, fine} x {A, S} x 2 repeats, warm-up at 60 s; stretch and bending with the grips held, from the sag start (as fit-apply) and from the live twin's state. Scored three ways: fitted vs true stretch and bending; the twin's error against the true sheet on the held-out motion (nominal, identified, true coefficients); the twin's error in its distance to the box | 8 Isaac datasets, 305 s each |
| R2d | the warm-up test proper (user, 25 Nov evening): offline on R2's 8 datasets, the twin started about one decade wrong in the identifiable direction only (stretch coefficient x0.1 of the truth, bending x10; cases s, b, sb), stretch and bending fitted with the grips held, from the sag start and (approximate: the recorded live twin was nominal) the twin start; visibility, recovery, held-out error distorted / fitted / true | 48 fits, 72 replays |
| R3 | reliability and the cost of a wrong twin: the wrong (nominal), identified and true-coefficient twins at peak hand speed 0.10 / 0.15 m/s x 3 repeats; identified at 0.05 x 3; CBF off at 0.10, 0.15. Scored on the true sheet's distance to the box, the live twin's clearance error (twin minus true, also at the true closest approach) and, offline, every carry replayed with the three twins on the same motion | 23 carries + replays |
| R6 | controlled conflicts: descents 0.50 / 0.65 / 0.80 m at 0.10 m/s x {system, clearance priority, guard off, CBF off}; at 0.80 m guard gain, slack and CBF barrier rate one at a time; system x3 | 20 carries |

Metrics (user, 25 Nov): whether the identification finds the real parameters, whether it reduces the error between
the twin and the true sheet, and the distance between the sheet and the obstacle, to see how a wrong twin hurts
safety (`score.py`: true clearance, live twin's clearance error; `simeval.box_clearances` in every replay).

## Code changes made for the re-runs (all opt-in; defaults keep the hardware and earlier behaviour)

- oarbot_simulation: `oarbot/arm_response.py` (+ `tools/test_arm_response.py`): arm lag, dead time, delivery,
  acceleration limit, the bridge's wall law (`--arm-*`, `--workspace-box`), `--arm-log`; `--table-cx/--table-cy`
  (vendored `fabric_newton_isaacsim.py`). Not used on the clean bench except `--arm-log` (commands as received).
- fabric_twin: `cbf.workspace_box` (walls as velocity bounds in the CBF's QP; vendored `capsule_cbf/sensitivity_cbf.py`
  accepts `velocity_bounds`), `stretch_guard.priority: clearance` (used by R6).
- fabric_sim_cell: launch argument `fusion_config`; `table_obstacle.py --half-extents --center`.
- `scripts/hw/static_fit.py --no-grips`; `scripts/hw/identify_replay.py` `FIT_CAMERAS`;
  `experiments/sim_eval/analysis/twin_replay.py --config --fit [--fit-grips-only] --stretch-scale`,
  `simeval.offset_grips`.

## Log

- 25 Nov 08:44-09:30, R1 (hardware-era twin: point grips, self-contact off; fits on Blue wrist + overhead only):
  replay error on the held-out motion ~13 mm with nominal coefficients against ~3 mm for the 16 Nov patch-grip twin
  (the plant clamps a 3 cm patch). The fit-apply grip stage moved grips that are exact in simulation (true offsets
  < 1 mm) by 4-12 cm, lowering the still-hold depth cost 9.3 -> 4.9 mm (matched A r1) and raising the validation error
  to ~68 mm median (11-157 mm). Correction alone: -0.3 mm (14/14 better). Perfect coefficients: no change. Grips-held
  fits (`--no-grips`) added to separate the coefficients from the grip stage. The fit of `id_matched_A_r2` ran while
  the source tree was stashed for about a second; it is redone (old result in `fit_r1_stash_tainted`).
- 25 Nov ~09:40: design changed to the clean bench (above); R2 smoke dataset started.
- 25 Nov ~09:40-10:00, R2 smoke dataset (matched plant, material A = the twin's nominal, warm-up at 15 s; kept in
  `rerun_2026-11/r2/early_warmup_15s/`): the live twin tracked the plant to 1.1 mm median over the run; the rendered
  depth lies within 1 mm of the true surface on all three cameras (signed offset along the normal, median -0.2..+0.2
  mm). Yet `static-fit` as fit-apply runs it returned stretch x0.43 and bending x2.3 (grips fitted) or x0.23 and x0.47
  (grips held), against the truth x1, x1. Cause: every hypothesis starts from a bilinear sag shape settled 2 s
  (`fabric_twin.identify.Forward`). On the still hold the true coefficients then score 28 mm (not settled), and a soft
  stretch settles faster, so the fit prefers it; with 10 s of settling all stretch values tie at ~15 mm (another
  equilibrium of the slack sheet). Started from the plant's own state the true values score 0.8 mm and x0.43 / x0.23
  score 6.4 / 9.8 mm. Fix (opt-in): `static-fit --start-from twin` starts every hypothesis from the live twin's state at
  the window start. On a converged still hold (the robots' return hold at ~105 s) it recovers stretch x1.17 and bending
  x1.19 (x0.74-x1.67 within 1 mm); the sag start on the same data gives x0.22 and x0.55. The twin needs time to converge
  (14 mm mean error at 12 s, 3 mm at 18 s, 0.8 mm at 60 s), so the R2 warm-up now starts at 60 s.
  **Hardware implication (to check):** the hardware fits (E1/E5, A5: stretch x0.034-0.041) used the sag start; refit
  them with `--start-from twin` (offline, after the Isaac queue).
- 25 Nov 10:05: Isaac queue started (R2 8 datasets, offline fits/replays, R3 14 carries, R6 20 carries; ~5 h).
- 25 Nov 10:20-12:20, **R2 results** (8 datasets, 32 fits, 96 replays; `results_rerun/r2/{fits,replays}.csv`,
  `summary.json`). Truth: A stretch x1 bending x1 (= the twin's nominal), S stretch x0.5 bending x3. True grip offsets
  < 0.1 mm (exact grips).
  - **Parameters.** Bending is identified from the person's cue moves when each hypothesis starts from the live twin:
    A x0.77/x0.88 (matched), x0.70/x0.61 (fine), S x1.88/x1.69 (matched; within 1 mm x1.36-x2.51, ~0.2 decades low),
    x2.24/x2.23 (fine; x1.51-x3.41). Stretch is not identifiable from a still hold: from the twin start the cost is flat
    (within 1 mm from x0.25 or x0.10 up to x10), only a lower bound. As built (sag start) it reports stretch x0.12-x0.31
    with A's truth x1 outside its interval, and bending x0.35-x5.7.
  - **Twin error on the held-out motion** (mean over the validation window, median of 2 repeats; grip-driven twin /
    corrected twin): S nominal 5.2 / 3.8 mm (matched), 6.1 / 4.8 (fine); identified with grips held 1.2-1.5 / 1.2-1.6;
    true coefficients 0.1 / 0.6 (matched), 1.3 / 1.0 (fine). A nominal 0.2 / 0.8 (matched), 3.6 / 2.7 (fine);
    identified 1.7 / 1.7 (matched, twin start), 4.3 / 3.2 (matched, sag start), 2.8-3.7 (fine). fit-apply as built
    (grips fitted): 5.5-12.4 mm, worse than nominal in every case.
  - **Clearance error** (twin's distance to the box minus the true one, mean over the window; the sheet is ~33 cm above
    the box here, closed-loop safety is R3): the wrong (nominal) twin on S overstates clearance by +4.1 mm (matched) and
    +4.9 mm (fine); identified -1.2 to -1.8 mm (conservative); true -0.1 / +0.7 mm. fit-apply as built -6 to -8 mm.
- 25 Nov 12:15-14:10, **R3 results** (23 carries, `results_rerun/r3/{runs,summary}.csv`; fine plant, material S; hands
  lowered 0.50 m; CBF margin 9.5 cm). Identified twin = stretch nominal (only a lower bound was identifiable), bending
  x2.23; true twin = x0.5, x3.
  | twin | v (m/s) | contacts | true min. clearance median (range) | live twin error p95 | twin's clearance overestimate at the true closest approach, median (range) |
  | --- | --- | --- | --- | --- | --- |
  | identified | 0.05 / 0.10 / 0.15 | 0 / 0 / 0 of 3 | 12.6 / 12.2 / 11.8 cm (lowest 7.4) | 16 / 28 / 35 mm | +3 / +9 / +9 mm (one run +61) |
  | wrong (nominal) | 0.10 / 0.15 | 0 / 0 of 3 | 12.4 / 12.2 cm | 35 / 44 mm | +13 / +17 mm |
  | true | 0.10 / 0.15 | 0 / 0 of 3 | 12.7 / 12.1 cm | 10 / 13 mm | +3 / +2 mm |
  | CBF off (guard on) | 0.10 / 0.15 | 0 / 0 of 1 | 5.4 / 4.9 cm, 13.6 / 11.2 s below the margin | 26 / 33 mm | +8 / +23 mm |
  The wrong twin overstates its clearance by 1.3-1.7 cm where it matters; identification (bending) halves that; the
  true coefficients bring it to 2-3 mm. The margin (9.5 cm, plus the capsule's ~4 cm above the box) absorbed it: one
  margin violation (identified, 0.15 m/s, 7.4 cm for 0.8 s) when the identified twin, with nominal stretch twice the
  plant's, drifted to 95 mm p95 while the sheet was loaded over the box (26-28 s), then recovered. Stretch, which the
  still hold cannot identify, matters near the obstacle: a warm-up move that loads the sheet would be needed to
  identify it. The CBF adds ~7 cm of true clearance over the guard alone.
- 25 Nov 14:17-14:30, R6: the 0.65 m pulls failed the plant's grasp-orientation check (Silver's or Blue's wrist pitch
  and heading drifted 12-103 deg, camera roll up to 162 deg) as the robot grips were driven low. The cloth grip follows
  the tool's position, not its orientation, so the cloth, twin and safety layers are unaffected; R6 now runs with
  `--grasp-tolerance-deg 180` (recorded in each manifest). The R6 driver was stopped and restarted at 14:41; the
  rejected runs are in `rerun_2026-11/r6/failed/`.
- 25 Nov 14:41-14:58: another session's offline GPU replays (prediction_eval over 47 hardware runs, ~280 MB, continuous)
  shared the GPU with every R6 carry in that window (first reported as ~40 s on `r6_d0.65_system_r1`). That R6 set is
  withdrawn anyway (arm-limited, below). The other session reports no GPU work of its own between 09:50 and 14:41 (its
  analyses then were NumPy only, 14:01-14:06; its Warp cache was first created at 14:41), so R2 and R3 ran alone. I then moved that run's folder aside while it was still running (its status log
  existed mid-run), which broke its end-of-run writes (exit 4). Both halves (`r6/set_aside/`, `r6/failed/..._144440`)
  are invalid; the run is redone after the batch. Rule kept from this: move or delete a run folder only once its
  manifest.json exists.
- Hardware twin-start refit (`a5_fits.py refit-twinstart`, `starttest`) is the other session's work (oarbots-34); it
  waits for the GPU. Hardware twin settle before each warm-up's still window: 36-71 s (135705 only 36 s).
- 25 Nov 16:31, **R3 replay** (`results_rerun/r3/replays.csv`; the 9 recorded system carries replayed offline with each
  twin on identical motion, from truth at 12 s; medians): twin state error, grip-driven / corrected: wrong (nominal)
  11.7 / 9.8 mm, identified 8.3 / 7.1 mm, true 4.0 / 3.5 mm. The twin's overestimate of its distance to the box at the
  true closest approach: wrong +10.9 / +10.1 mm, identified +9.2 / +7.3 mm, true +4.0 / +2.5 mm. Identifying bending
  recovers part of the gap; the rest is the stretch the still hold cannot identify.
- 25 Nov 16:40-17:00, **R6 (first set) is not a result**: scoring each layer on its own objective (user: the stretch
  guard protects the fabric from tearing and from slipping out of the grip; it is not obstacle avoidance; fabric metrics
  added to `score.py`) showed the sheet stretched 6-17 % beyond rest length with the guard in charge. Cause: in 14 of 20
  carries (every deep pull with the CBF on) the plant's arms did not follow their commands: the CBF moved the robot grips
  45-50 cm sideways, beyond the arms' reach from their fixed bases; the arms fell >5 cm behind at ~23 s, flipped their
  wrists and dragged the grips (67-167 cm of accumulated tracking drift). All 23 R3 carries and the six other R6 carries
  tracked within 1 cm. That set is kept in `rerun_2026-11/r6/arm_limited/` and `results_rerun/r6_arm_limited/`; the
  kilonewton pulls and contact figures quoted from it in the session are withdrawn. New plant option `--ideal-grips`
  (the cloth's robot grips integrate the twin's commands exactly and are published as `oarbot_{blue,silver}/ideal_grip`
  on /tf; the twin and the estimator measure them there; the arms follow as they can) and R6 redone with it.
- 25 Nov 16:49, hardware cross-check (the other session's `a5_fits.py refit-twinstart`, six fit-apply warm-ups): from
  the twin start the still hold leaves stretch flat within 1 mm over 0.9-1.6 decades in 5 of 6 warm-ups (sag start:
  narrow ranges), every range below the nominal 30000 by more than a decade. The reported hardware stretch (x0.034-0.041)
  was set by the sag start; the data say only "much softer than nominal". Bending from the twin start is not consistently
  identified on hardware.
- 25 Nov 16:53: R6 smoke carry with `--ideal-grips` (d0.50 system): cloth grips within 2.5 mm of the integrated commands,
  the plant's sheet corners within 2.5 mm of them, the twin's measured robot grips within 1.1 mm median / 2.4 mm p95.
  All 20 R6 carries redone with ideal grips.
- 25 Nov 16:52-17:41, R6 with ideal grips: 20 carries. Two needed redos: d0.65 system (the plant's patch-to-tool check,
  meaningless with ideal grips, now skipped with `--ideal-grips`) and d0.80 slack 2 cm (the plant's cloth solver went
  non-finite at 40 s while the CBF had no solution and the sheet was pressed onto the box; the twin's commands were
  ordinary; the redo ran cleanly, so a sporadic simulator failure).
- 25 Nov 18:40, **R6 results with ideal grips** (`results_rerun/r6/runs.csv`, `tradeoff.pdf`; fine plant, material S, the
  identified twin, 0.10 m/s; single runs except the system at 0.80 m x3; each layer on its own objective):
  | pull | setting | CBF: true min. clearance, contact | guard: largest grip-pair stretch beyond rest, true pull p95 |
  | --- | --- | --- | --- |
  | 0.50 m | system | 12.9 cm, none | -2.3 % (never stretched), 5 N |
  | 0.50 m | clearance first / guard off | 11.5 / 11.6 cm, none | +21 / +23 %, 350-400 N |
  | 0.50 m | CBF off | 5.4 cm, none | -4.7 %, 3 N |
  | 0.65 m | system | 4.9 cm, none | -2.0 %, 6 N |
  | 0.65 m | clearance first / guard off | 0.75 s contact / 8.1 cm | +35 / +36 %, 615 / 1173 N |
  | 0.65 m | CBF off | 14.7 s contact | -4.7 %, 5 N |
  | 0.80 m | system x3 | 2.8 / 0.5 / 1.7 cm, none | -2.0 to -2.8 %, 10-12 N |
  | 0.80 m | clearance first / guard off | 0.3 cm / 1.7 s contact | +75 / +69 %, ~3 kN (elastic plant) |
  | 0.80 m | CBF off | 8.6 s contact | -4.7 %, 4 N |
  | 0.80 m | guard gain 1 / 4 per s | 3.7 cm / 3.1 s contact | -2.3 / -2.0 %, 10 N |
  | 0.80 m | slack 2 / 5 cm | 1.5 / 1.8 s contact | -1.7 / -3.2 %, 15 / 28 N |
  | 0.80 m | CBF barrier rate 1 / 4 per s | 1.2 cm / 2.9 s contact | -1.9 / -2.2 %, 10 / 18 N |
  With guard priority the fabric was protected in every run (no grip pair ever beyond its rest length, pull <= 28 N p95);
  without it the sheet was stretched 21-75 % (hundreds to thousands of newtons in the elastic plant: a real sheet would
  tear or slip). The loop as built kept the sheet off the box even on the 0.80 m pull with no solution (3 of 3, 0.5-2.8
  cm; the CBF found no solution in 58-72 % of updates), where the guard alone let it rest on the box 8.6 s; it does not
  hold the 9.5 cm margin on deep pulls. Single-parameter changes at 0.80 m gave contact of 1.5-3.1 s in 4 of 6 single
  runs (faster guard, slack 2 or 5 cm, faster barrier); the slower guard and slower barrier did not (single runs).
  Removing guard priority bought little clearance (0.3 cm at 0.80 m; contact at 0.65 m with clearance first) at the cost
  of the sheet. The figure needs a paper version (overlapping labels).
- 25 Nov 22:00, **user decision: the simulation calibration test fits only stretch and bending** (grips held at their
  exact measurements, `--no-grips`); fit-apply's grip stage is never run in simulation. R1 and R2 `FITS` restricted to
  the grips-held fits. The grip-fitted fits stay on the drive (`r1/<dataset>/fit_r1/`, `r2/<dataset>/fit_apply*/`) and
  their replays moved to `results_rerun/r{1,2}/replays_gripfit/`; not reported. Withdrawn with them: the R1 morning
  numbers (grip stage moving exact grips 4-12 cm, validation ~68 mm) and R2's "fit-apply as built" rows (stretch
  x0.12-x0.31, 5.5-12.4 mm). R2 table rebuilt: only the 8 grip-fitted rows left `summary.json`, every other value
  identical; R3/R6's identified material unchanged (stretch nominal, bending x2.23).
- 25 Nov 22:08-22:25, **R1 redone with the grips-held calibration** (13 new fits, 40 replays; `results_rerun/r1/`).
  Fits (sag start; truth: stretch x1 in every dataset, bending x1 / x3 / x0.33): stretch x0.60-x0.66 (fine A, B;
  matched B), x0.84-x1.22 (matched A), x1.36-x1.55 (matched C); bending "upper bound only" in all 14 (these datasets
  have no person cues; the robots' warm-up does not inform it), so the replays apply only the fitted stretch.
  Held-out error (median of 14): nominal 13.2 mm, calibrated 14.0, true coefficients 13.8; calibration alone +0.4 mm
  (better in 4 of 14, p = 0.43), true coefficients +0.0 mm (5 of 14). Correction alone -0.3 mm (14 of 14), after
  calibration -0.5 mm (14 of 14); perfect observer -0.1 / -0.2 mm. The 13 mm floor is the grip model: the twin's point
  grips against the plant's 3 cm patches (the 16 Nov patch-grip twin: 3.5 mm nominal, 1.5 mm true coefficients). With
  that mismatch neither fitted nor true coefficients help, and the 16 Nov "calibration outweighs correction" does not
  carry over to a point-grip twin on this plant. R1 keeps that structural mismatch on purpose (designed before the
  clean bench); the clean-bench decomposition with matched grips is R2's replays.
  **Not a test of the warm-up** (user, 25 Nov 22:40; rule of 20 Nov): the twin before the warm-up sat at the nominal,
  stretch exact and bending x3 / x0.33 from the truth, so there was nothing visible to correct, and "no effect" is the
  expected outcome, not evidence about the fit. The same holds for R2's calibration rows: A has no distortion, S only
  stretch x0.5 and bending x3. A warm-up test must start from a twin clearly wrong (about one decade, two opposite
  starts that should agree, search reach beyond the distortion) and judge it directionally, as A4 does on hardware.
- 25 Nov 23:11 - 26 Nov 00:15, **R2d: the warm-up from a clearly wrong twin** (`results_rerun/r2d/{fits,replays}.csv`,
  `summary.json`; 48 fits, 72 replays, no failures; the two repeats are separate Isaac recordings and agree within
  ~0.1 mm). Twin started one decade wrong in the identifiable direction (stretch coefficient x0.1 of the truth, bending
  x10; cases s, b, sb), grips held. Held-out error against the true sheet, distorted -> fitted (true coefficients):
  | plant | case | sag start (as fit-apply) | twin start (approximate) |
  | --- | --- | --- | --- |
  | matched A (truth 0.2 mm) | s / b / sb | 6.7 -> 4.2 / 6.1 -> 3.7 / 8.5 -> 3.7 mm | 1.8 / 10.2-16.2 (worse) / 5.9-6.1 |
  | matched S (truth 0.1 mm) | s / b / sb | 4.0 -> 1.1 / 4.4 -> 1.0 / 5.9 -> 1.0 mm | 0.2-0.4 / 5.2-5.7 (worse) / 3.4 |
  | fine A (true coefficients 3.6 mm) | s / b / sb | 4.4 -> 2.8 / 3.8 -> 2.2 / 6.2 -> 2.2 mm | 4.0-4.7 / 7.2 (worse) / 6.5 (worse) |
  | fine S (true coefficients 1.3 mm) | s / b / sb | 3.3 -> 1.1 / 3.6 -> 1.1 / 5.4 -> 1.1 mm | 0.9 / 4.8-4.9 (worse) / 3.4 |
  - **Visible in every case** (distorted worse than true in all 24 dataset-case pairs): the one-decade distortion in this
    direction is always detectable. The sag-start fit improved the held-out error in all 24 (matched mesh: 38-58 % of
    the mismatch removed for A, 72-83 % for S); on the fine plant the fitted twin beats even the true-coefficient twin
    (2.2 vs 3.6 mm for A): the fit finds effective coefficients for the coarser twin, so "true" is not the reference
    there. Clearance error (twin minus true, held-out mean): distorted -3.6 to -10.6 mm -> fitted -0.7 to -4.3 mm.
  - **Parameters, sag start.** Bending from x10: A to x0.90-1.05 of the truth (95-99 % of the log distance), S to
    x2.2-2.7 (57-66 %). Stretch from x0.1: A to x0.22 (s) / x0.40 (sb), S to x0.50 (s) / x1.50 (sb); 34-83 % of the
    log distance. A's x0.22 is the same value the sag start returns from a correct start (R2): the fit moves a too-soft
    twin toward the truth but stops at its own soft bias. Where stretch started correct (case b) the fit moved it
    (A x0.37-0.40, S x1.5).
  - **Twin start fails once bending is wrong** (b, sb): the still-hold cost is flat above the stretch lower bound, so
    stretch runs to the search's upper edge (x10-x44 of the truth) and bending stays off or moves further (x6.6-x845); the
    held-out error gets worse in b on every plant. In case s it recovers stretch best (x0.58-x0.89). This variant is
    approximate (the recorded live twin ran the nominal coefficients), but it is not usable without an upper bound on
    stretch.
  - Reading: the warm-up as built (sag start, stretch and bending, grips held) detects and largely corrects a twin that
    is one decade too extensible and/or too stiff in bending; the recovered values are effective and biased (stretch
    stops short), so the claim is about the twin's error, not material identification. Consistent with hardware D5.
