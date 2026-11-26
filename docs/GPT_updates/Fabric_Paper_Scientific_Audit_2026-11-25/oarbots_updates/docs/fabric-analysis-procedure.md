# Analysis procedure for the RA-L paper

> **Audit override (25 November):** Read [the corrected protocol](fabric-paper-audit-protocol-2026-11-25.md) first.
> The protocol was written after inspecting results; all existing analyses are post-hoc.
> Apply moment-level condition/feasibility labels, directional calibration and documented exclusions.
> CBF-on contact is not itself CBF algorithm failure; formal safety guarantees remain outside scope.

**Read this before any analysis work.** It is the reference for every analysis prompt: where the data are, what
each field means, the conventions, the metric definitions, the classification rules, and the step-by-step
procedure for each analysis (A1–A8) and each simulation re-run (R1–R7). The plan, claims and decisions are in
[fabric-ral-paper-plan.md](fabric-ral-paper-plan.md); this file says how to produce the evidence.

Written 25 November 2026, after the hardware experiments ended (22 November, 01:00). Decisions it follows
(25 November): gap-centred framing; report CBF-on contact; re-run the simulation studies; classify no-solution
moments per episode from the logs; mention the slack-versus-clearance weights as untuned; reach-limited failures
are their own class.

---

## 1. Ground rules

1. **Safety is judged on the real sheet.** Clearance, contact and stretch come from depth, raw grips and force,
   never from the twin's own prediction. The twin's numbers are reported only as "what the twin believed".
2. **Score the twin against raw depth, never against the estimator.** The estimator shares the twin's physics.
   Estimator-versus-depth is reported only as the estimator's own accuracy, and independently only on a camera
   it did not use (A7).
3. **The run is the statistical unit.** Report per obstacle and pooled. Within-run quantities are summarised per
   run first.
4. **Every analysis is a script.** No inline one-off analysis: put code under `experiments/hardware/analysis/`
   (layout in §11) with a `fabric_run.sh paper <step>` entry, as the project's script-everything rule requires.
   Each script writes its outputs and a provenance file.
5. **Thresholds are derived, not inherited.** Every threshold in §6.2 is an analysis parameter with a first-pass
   value. Derive it from data where §6.2 says so, state it in the output, and report the sensitivity of the
   result to it.
6. **Read each run's own configuration.** Use `<run>/cell/*.yaml` (the snapshot taken at the start of the run),
   never `experiments/hardware/cell/`, which changed between runs and is still distorted (§2).
7. **Label first-pass numbers.** Numbers in the plan marked *(first pass)* come from quick scripts (§13). Final
   numbers come from the scripts of §11 and replace them.
8. **Working files.** Large intermediate files go to `/media/taha/ExtermeLinux/claude-1000/` (check
   `mountpoint -q /media/taha/ExtermeLinux` first and say so if it is missing), raw data stay in
   `/home/taha/fabric_hw_data/`, small results go in the repository.
9. **GPU jobs.** Start CUDA MPS (`fabric_run.sh mps start`); after a killed job, `fabric_run.sh mps restart`
   ("Failed to acquire primary context" otherwise). Each replay worker peaks at about 5.7 GB of RAM; the tools
   cap workers from free memory. Never run a GPU replay beside a live twin. Never edit a bash script while it
   runs.
10. **Hand names.** `human_left` and `human_right` are the person's own hands facing the robots: left wears tag 21
    and holds sheet corner (1, 1) on Silver's side; right wears tag 20 and holds (0, 1) on Blue's side. Lists are
    left first.

---

## 2. Housekeeping before the first analysis

| Step | Command or action | Why |
| --- | --- | --- |
| Restore the cell | `scripts/hw/fabric_run.sh cell-restore` | `experiments/hardware/cell/` still holds the combined E5 distortion of 2026-11-22 00:19:28 (`distortion.txt` present; `twin.yaml` bend 4.2e-4) |
| Commit the data | Commit the late 21 Nov and 22 Nov run folders, `*_distort/` folders, lab log, `runs.csv` | The numbers must trace to a commit |
| Regenerate the results table | `scripts/hw/fabric_run.sh results` | `runs.csv`/`runs.md` stop at live_192534 and still list it although it was deleted |
| Fix the lab log | In `2026-11-21_lab_log.md`, file live_175723–183921 under box_2, not "E3 box_1" | The run folders' obstacle is box_2 |
| Re-audit after any audit fix | `scripts/hw/fabric_run.sh audit <run>` for every run | `clearance_moving.seconds` is wrong when deadman intervals run past the recording (live_164441: −82.8 s); clearance values are unaffected |
| Freeze the run catalogue | Write §5 into `experiments/hardware/analysis/catalog.py` | All analyses read one list |

---

## 3. Data: where and what

### 3.1 Run folders: `experiments/hardware/sessions/<day>_fabric_run/<run>/`

| File | Contents |
| --- | --- |
| `condition.txt` | `TWIN=fitted\|nominal\|old`, `CBF=on\|off`, `GUARD=on\|off`, `NO_OBSTACLE=0\|1`, `DISTORT=none\|<spec>` |
| `cell/` | Snapshot of the cell configuration used by the run: `twin.yaml`, `estimator.yaml`, `fusion.yaml`, `calibration.yaml`, `bridge.yaml`, `grasp.yaml`, `obstacle.yaml` (+ `obstacle_capture/`) |
| `commit.txt` | Repository commit of the run |
| `audit.json` | Output of `fabric_run.sh audit` (§3.4) |
| `review.txt` | Output of `fabric_run.sh review`: per robot the grip range from start, commanded vs delivered speed per 5 s, box faces touched, cm past the box; share of enabled time with a grip measurement missing |
| `auto_start.log` | Operator log of `go` at 1 s resolution: "deadman pressed: commands ON", "deadman on: moving", "deadman off", "commands off", faults |
| `twin.cbf.jsonl.gz` | One JSON record per CBF update at 15 Hz (§3.3) |
| `twin.status.jsonl` | Twin diagnostics about every 0.5 s (§3.3) |
| `estimate.hands.npy` | Hand samples, columns: stamp_ns, hand (0 left, 1 right), x, y, z (world, m), grip u, v, received_ns |
| `estimate.status.json` | Last 200 estimator status records |
| `material_start.txt` | Material scales at start (`bend 1 shear 1` = the cell's values) |
| `fit_apply/result.json`, `fit_apply/cell_before/` | Warm-up runs only: the still-hold fit (§3.5) and the configuration before it was applied |
| `RECORDING.txt`, `large_files.sha256` | What was recorded, checksums of the large files |

### 3.2 Large data: `/home/taha/fabric_hw_data/<day>_fabric_run_<run>/`

| File | Keys and shapes (example live_175723) | Notes |
| --- | --- | --- |
| `twin.npz` | `times_ns (T)`, `received_ns (T)`, `positions (T, 841, 3)`, `velocities (T, 841, 3)`, `uv (841, 2)`, `commands (N, 5)`, `corners_ns (F)`, `corners (F, 4, 3)` | Twin states at 60 Hz in twin time; 28 × 28 cells = 29 × 29 particles. `commands` rows: stamp_ns, robot (0 Blue, 1 Silver), vx, vy, vz of `/oarbot_<robot>/fabric_cbf/cmd_world` (world frame, the final command). `corners`: the four grips the twin was driven with, every frame, **after** the twin pulled hand grips into the sheet's reach (§3.6) |
| `twin.depth.npz` | `stamps_ns (J)`, `camera (J)`, `counts (J)`, `points (ΣJ, 3)` | Every quality-gated sheet depth point the bank would use, world frame, at capture time. `camera` indexes the run's `estimator.yaml` `runtime.observation_topics`: on 21–22 Nov **0 = Blue wrist, 1 = NUC overhead**. Silver's wrist camera is not in this file |
| `estimate.npz` | `times_ns`, `measurement_ns`, `received_ns`, `degraded`, `predicted`, `positions (K, 64, 3)`, `velocities`, `covariance (K, 64, 6, 6)`, `visibility (K, 64)`, `observation_age_sec (K, 64)`, `residual_forces (K, 3)` | 8 × 8 estimator mesh; use `predicted == False` rows at `measurement_ns` |
| `bag/bag_0.mcap` | ROS 2 bag (§3.2.1) | Read with `rosbag2_py` or the `mcap` reader in `~/venvs/fabric_ros` |
| `cameras/*_perception_logs.tar.gz` | Perception logs from Blue, Silver and the NUC | Rates, ages, drops |
| `MANIFEST.sha256` | Checksums | Verify before analysis |

#### 3.2.1 Bag topics used by the analyses

| Topic | Type | Use |
| --- | --- | --- |
| `/tf`, `/tf_static` | TFMessage | Robot grips: `world` → `oarbot_<robot>/fabric_grip` (raw, unclamped) |
| `/fabric/hand_states` | HandStates | Fused human grips (world, after `world_grip_offset_m`), velocity, covariance |
| `/nuc/fabric/gloves`, `/oarbot_{blue,silver}/azure_kinect/fabric/gloves` | GloveObservations | Per-camera glove detections (coverage, gaps) |
| `/nuc/fabric/observations`, `/oarbot_{blue,silver}/azure_kinect/fabric/observations` | FabricObservations | Sheet observations per camera. **Silver's were never used by the estimator or the twin: a withheld camera when it was running** |
| `/nuc/preview/rgb/image_raw`, `.../camera_info` | Image 640 × 360 at 5 Hz | Overhead images for the contact check (A1) |
| `/oarbot_{blue,silver}/force_torque_calibrated`, `_raw` | WrenchStamped | Wrist force; Blue's sensor is read on Silver's laptop. Gate H5 never closed: use changes from a baseline only |
| `/oarbot_{blue,silver}/joint_states` | JointState | Arm motion, delivered speed |
| `/oarbot_{blue,silver}/fabric_cbf/cmd_world` | TwistStamped | Final world-frame command to each bridge |
| `/fabric/twin/follower_cmd/{blue,silver}` | TwistStamped | Twin's follower commands |
| `/oarbot_{blue,silver}/fabric_cbf/arm`, `/fabric/twin/enable_commands` | Bool | Arming and enabling |
| `/oarbot_{blue,silver}/diagnostics` | DiagnosticArray | Bridge and guard state (check what they report about the box before relying on recomputed wall clipping) |
| `/tablet_gui/deadman`, `/tablet_gui/e_stop` | Bool | Deadman (toggle since 21 Nov) and e-stop |
| `/fabric/twin/state`, `/fabric/twin/corners`, `/fabric/twin/cbf_debug`, `/fabric/twin/status` | | Same content as the twin recorder's files |
| `/fabric/estimated_state`, `/fabric/predicted_states`, `/fabric/estimator_status`, `/fabric/hand_tracking_status` | | Estimator outputs and status |

Check each bag's `metadata.yaml` for the topic list; the bridge's joint commands and the guard's output are not
in the 21 Nov bags.

### 3.3 Field reference

**`twin.cbf.jsonl.gz`, one record per CBF update:**

| Field | Meaning |
| --- | --- |
| `twin_time` | Twin time of the update (epoch s; the twin runs `delay_sec` = 0.15 s behind wall time) |
| `commands_enabled` | Commands were on (deadman pressed and enabled) |
| `fault` | Twin fault, e.g. "a grip measurement is missing" (then the final command is zero) |
| `status` | CBF QP status: `feasible`, `relaxed_soft` (clearance rows needed slack), `relaxed_hard`, `solver_failure`. Only the first two occurred on hardware |
| `slack_soft`, `slack_hard`, `max_violation`, `worst_row_residual` | Slack used to make the QP feasible; > 0 means the CBF could not meet its rows |
| `min_clearance`, `h_min`, `predicted_min_clearance_barrier`, `horizon_min_clearance_barrier`, `box_clearance` | Twin clearance to the capsule (m), barrier value, predicted values, clearance to the obstacle box |
| `nominal_velocity` | (2, 3) plain-following command, Blue then Silver, world m/s |
| `follower_velocity` | (2, 3) after the CBF |
| `follower_command` | (2, 3) after the stretch guard: what was sent (before the bridge's wall) |
| `leader_velocity` | Human grip velocities used by the CBF |
| `correction` | Size of the CBF's change |
| `stretch_guard` | `enabled`, `status` (`feasible`, `speed_limited`, `missing grips`), `pairs` (slack per grip pair in m, negative = beyond its limit), `violation_mps`, `change_mps`, `min_slack_m`, `force_yield_mps` |
| `tension`, `strain_ks` | Model tension and strain (not used for safety; the rows were removed) |
| `conformal` | Learned margins (clearance stayed at 0.002 m) |
| `controller_ms`, `measure_ms`, `linearize_ms`, `predict_ms`, `rows_ms`, `qp_ms` | CBF timing |

**`twin.status.jsonl` `values`:** `fault`, `commands_enabled`, `cbf_enabled`, `stretch_guard_enabled`,
`command_mode`, `cbf_status`, `capsule_clearance_m`, `box_clearance_m`, `virtual_collision` (the twin's sheet
touches the obstacle), `error_p50_m`, `error_p95_m`, `error_max_m` (twin vs estimate), `force_net_n`,
`force_total_n`, `residual_total_n` (corrective force), `frame_ms_p50`, `frame_ms_p95`, `cbf_ms_p95`, `lag_sec`,
`skipped_frames`, `stale_grip_frames`, `replaced`, `diverged`, `material`, `warmup*`.

**Grip pair names** (stretch guard, spans): `01` Blue–Silver (robot edge), `02` Blue–right hand (Blue's edge),
`13` Silver–left hand (Silver's edge), `03` Blue–left hand and `12` Silver–right hand (diagonals).

### 3.4 `audit.json` (from `scripts/hw/twin_audit.py`)

| Key | Definition |
| --- | --- |
| `twin_vs_depth.<cam>` | Signed distance of every depth point within 0.15 m (`GATE_M`) of the twin surface, along the surface normal, depth frame matched to the twin frame within 50 ms. Negative = real sheet below the twin. `points`, `median_mm`, `mad_mm`, `p95_abs_mm`, `over_30mm` (share) |
| `twin_vs_depth_map_mm` | Median residual per material-coordinate bin (6 × 6) |
| `estimate_vs_depth.<cam>` | Same for the estimator mesh, upsampled bilinearly; `estimate_edge_strain_p95` |
| `clearance_all_frames` | Per depth frame with ≥ 50 points and a CBF record within 0.1 s: real clearance = the **third-closest** depth point's distance to the CBF capsule; twin clearance from the CBF log; `twin_min_m`, `real_p5_m`, `real_min_m`, `real_minus_twin_median_m`, `real_minus_twin_p5_m` |
| `clearance_commands_on` | The same over frames with commands on; `frames_real_below_zero`, `frames_with_depth_inside_prism` (frames with ≥ 3 depth points inside the obstacle footprint polygon and below its top) |
| `clearance_moving` | The same over frames with commands on **and** the deadman on (intervals from `auto_start.log`); `seconds` (buggy, §2), `frames_real_within_margin`, `margin_m` |
| `estimate_clearance_commands_on` | Estimator mesh clearance p5 and its gap to the twin |

### 3.5 `fit_apply/result.json` (still-hold fit, `scripts/hw/static_fit.py`)

`grips.cost_mm` and `grips.start_cost_mm` (grip stage, still hold); `stretch.values.stretch` (log10 scale),
`stretch.cost_mm`, `stretch.start_cost_mm`, `stretch_scale`; `bend.*` (`identified`, `start_excluded`,
`verdict`, `bounded_below`, `bounded_above`, `bend_scale`, `window` = `hands:60`); `seconds`, `wall_seconds`.
The fit reads `twin.npz` and `twin.depth.npz`, so it uses **Blue's wrist and the overhead camera only**.

### 3.6 Conventions and known data issues

**Conventions.**

- World frame: from the overhead camera's calibration (`calibration.yaml`), z up, metres; the robots' edge runs
  along x at y ≈ −0.4 m, the person at y ≈ +0.3 to +0.6 m.
- Corner order everywhere: 0 Blue (robot), 1 Silver (robot), 2 right hand (Blue's side, uv (0, 1)), 3 left hand
  (Silver's side, uv (1, 1)).
- Sheet: 0.84 × 0.84 m stand-in, 152 g (0.215 kg/m²), strip-measured bending 1.4e-5 N m. Edge rest length
  0.84 m, diagonal 1.188 m (point grips at the corners, `grip_insets_m: [0, 0, 0, 0]`).
- Twin: 28 × 28 cells, 8 substeps × 6 iterations (3 linear), self-contact off, 60 Hz, `delay_sec` 0.15 s, CBF every
  4 frames (15 Hz), CBF margin `margin_m` 0.095, robot speed cap 0.15 m/s, follower acceleration 0.4 m/s²,
  leader acceleration bound 0.3 m/s², guard slack 0.035 m on edges and diagonals, guard gain 2 s⁻¹.
- Workspace boxes (`bridge.yaml`, world, m): Blue x −0.576…−0.276, y −0.533…−0.293, z 0.723…1.143; Silver
  x 0.261…0.561, y −0.543…−0.303, z 0.729…1.149. The wall slows outward motion to `workspace_gain_per_s` (2 s⁻¹) ×
  distance left and holds it at the face; no stop.
- Obstacle (`obstacle.yaml`): a detected 20-face prism (`prism.footprint`, `prism.top`) and the CBF capsule fitted
  to it (`capsule.center`, `radius`, `cylinder_height`, cap). box_1: capsule radius 0.150 m, height 0.561 m;
  box_2: radius 0.351–0.361 m, height 0.34 m; e4_box_1: radius 0.124 m, height 0.548 m.
- Signs: twin − depth < 0 means the real sheet is below the twin; real − twin clearance < 0 means the real sheet
  was closer to the obstacle than the twin believed.
- Clocks: all stamps are epoch ns from hosts synchronised to the laptop (offsets within a few ms on 21 Nov).

**Known issues.**

| Issue | Consequence | Handling |
| --- | --- | --- |
| The twin pulls a measured hand grip inward whenever a span exceeds the sheet × 1.002 (`cloth.py` `within_reach`) | `twin.npz` corners never show stretch; a span at full length means "measured span ≥ sheet" | Real spans from the bag (TF + hand states) |
| The guard's logged `pairs` include glove jumps (pairs metres "too long" for one update) | Raw minima are meaningless | Median-filter and gate jumps before use |
| The robot–robot pair started about 1 cm beyond its limit at the start pose | The guard trimmed commands even in plain following | Report pair `01` separately from the hand pairs |
| `clearance_moving.seconds` bug | Wrong durations | Recompute from intervals clipped to the recording |
| Deadman intervals at 1 s resolution | Window edges ±1 s | Use `/tablet_gui/deadman` from the bag for exact windows |
| Silver's wrist camera dropped from 16:55 and was out from 00:08 | Fewer glove detections; **no effect on depth, estimator or fits** (Silver was never in them) | Record per run which cameras were up (perception logs) |
| live_202451: grip missing 96 % of the time | Not a valid run | Exclude |
| Blue's gripper reports open while closed | RViz only | None |
| Blue's F/T hosted on Silver's laptop; gate H5 not closed | Absolute forces unverified | Relative changes only; state it |
| No bridge or guard output in the bag | Wall clipping must be recomputed | §6.1 M10; cross-check with bridge diagnostics |
| E3 motion length changed at 18:18 | Runs before: about 2 min of motion; after: about 1 min | Normalise per second or per frame |
| Stretch ×10 runs (live_192534, live_192956) were deleted at 20:25 | `runs.md` still lists live_192534 | Drop the stale row |

---

## 4. Analysis environment

```bash
cd ~/ros2_colcon_ws/src/oarbots
source /opt/ros/jazzy/setup.bash && source ~/ros2_colcon_ws/install/setup.bash   # for bag reading
~/venvs/fabric_ros/bin/python ...            # Newton 1.6.1, Warp 1.17, NumPy 1.26, the twin's code
scripts/hw/fabric_run.sh mps start            # before GPU replays
```

Existing tools (all via `scripts/hw/fabric_run.sh`):

| Subcommand | Script | Use |
| --- | --- | --- |
| `audit <run>` | `twin_audit.py` | §3.4 |
| `results` | `results_table.py` | `experiments/hardware/results/runs.csv`, `runs.md` |
| `review <run>` | `run_review.py` | `review.txt` |
| `identify <run> --mode sensitivity\|fit\|evaluate [--override k=v ...] [--json]` | `identify_replay.py` | Free-run replay of recorded grips through the twin, scored on raw depth |
| `static-fit <run> [--override ...] [--patch-grips]`, `fit-apply`, `grip-check` | `static_fit.py`, `grip_check.py` | Still-hold fit; held-out check on the hand-cue motion |
| `grip-search <run> --out <dir>`, `grip-apply` | `grip_point_search.py`, `grip_point_apply.py` | Per-corner grip points |
| `warmup-calibrate <warmup_run> --grips <result.json> --out <dir>` | `warmup_calibrate.py` | Factorial and bootstrap tests |
| `warmup-design` | `warmup_design.py` | Identifiability of candidate warm-ups |
| `twin-compare`, `twin-timing` | `twin_compare.py`, `twin_timing.py` | Score named twin configurations on recorded windows; frame time |
| `prediction-eval <run>` | `prediction_eval.py` | Prediction error at 0.1, 0.33, 1 s |
| `estimator-withheld <run> --withhold <cam>` | `estimator_withheld.py` | Estimator scored on a withheld camera |
| `bank-replay` | `bank_replay.py` | Parameter bank offline |
| `mps start\|stop\|restart\|status` | | CUDA MPS |

Simulation (Isaac Sim on the external drive, `/media/taha/ExtermeLinux/oarbot_simulation`):
`experiments/sim_eval/scripts/{run_id,run_closed,run_full,run_obs,queue}.sh`, `experiments/sim_eval/analysis/
{run_offline,id_fit,twin_replay,score_closed,stats,figures,plotstyle}.py`,
`src/fabric_sim_cell/scripts/{run_teleop_replay,run_twin_check,run_experiment_set}.sh`. Sim data in
`$SIM_EVAL_DATA` (default `/media/taha/ExtermeLinux/oarbot_simulation/logs/sim_eval`).

---

## 5. Run catalogue (freeze this in `catalog.py`)

All on 2026-11-21 unless marked 22 Nov. Twin "fitted" = the cell after the 15:57 warm-up fit (stretch 1230.9,
×0.041 of 30 000) unless a distortion applies.

**E3, obstacle avoidance (fitted twin, guard on).**

| Obstacle | CBF on | CBF off | Excluded |
| --- | --- | --- | --- |
| box_1 (`2026-11-21_obstacle/box_1_161024`) | live_162658, 164006, 164441, 170719, 171907 | live_163150, 163601, 165026, 170120, 172652 | live_161421 (88 s of motion), live_162228 (restarted) |
| box_2 (`box_2_175405`, refits `refit_box_2_*`) | live_175723, 181815, 182231, 183921 | live_180443, 181141, 182728, 183403 | live_183749 (no motion) |

**E4, stretch guard (CBF on, e4_box_1 = box_1 re-detected, `e4_box_1_184928`).** Guard off: live_185038,
191632, 192103. Guard on: live_185508, 190001.

**E5, warm-up from a distorted twin (CBF and guard on, e4_box_1).**

| Distortion | Folder (`sessions/...`) | Before warm-up | Warm-up | After warm-up |
| --- | --- | --- | --- | --- |
| D1 stretch ×0.8 | `2026-11-21_distort/215852_stretch-0.8` | live_220106, 220422 (live_202451 excluded) | warmup_1_1_221450 (221008 incomplete) | live_222651, 223035, 223427 |
| D5 bend ×30 | `2026-11-21_distort/223817_bend-30` | live_224137, 224554, 224903 | warmup_1_1_225425 | live_230247, 230601, 230900 |
| D3 hands +3 cm | `2026-11-21_distort/231710_hands-0.03` | live_232813, 233127, 233540 | warmup_1_1_233926 | live_235519, 22 Nov live_000946, 001300, 001638 |
| Combined | `2026-11-22_distort/001928_stretch-0.8_bend-30_hands-0.03` | 22 Nov live_003324, 003919, 004225 | 22 Nov warmup_1_1_004604 | 22 Nov live_005524, 005849, 010204 |

Each distortion folder holds `cell_before` (the reference cell) and `cell_at_restore` (the fitted, distorted
cell); the combined one was never restored.

**Warm-ups and fits (E1).** warmup_1_1_135705 (fit → stretch 1094.9, used for live_140423), warmup_1_1_155730
(fit → 1230.9, used for E3, E4), the four E5 warm-ups above, and the still-hold fits of 13:00–13:50 recorded in the
lab log (×0.034). Earlier bank warm-ups from distorted starts: warmup_10_0.1_101135, 101502, 101831, 113825;
warmup_10_10_115349, 121921.

**Other runs on 21 Nov.** live_133341 (shadow, commands off, fitted stretch check), live_140423 (first full run,
virtual box, CBF on).

**Before calibration, 20 Nov (`2026-11-20_fabric_run`).** Nominal twin, 3 cm patch grips, self-contact on:
live_113938, 114723, 120841, 121646 (detected obstacle, CBF on), live_115658, 120408 (no obstacle),
live_113618 (12 s, exclude), and the warm-ups of that morning.

---

## 6. Shared processing and metric definitions

### 6.1 Metrics

Each metric has an id used by the scripts and the tables. "Commanded update" = a CBF record with
`commands_enabled` true, no grip-missing fault and a non-zero final command, inside a deadman-on interval.

| Id | Metric | Definition | Source |
| --- | --- | --- | --- |
| M1 | Real clearance | Per depth frame: third-closest sheet depth point's distance to the CBF capsule | `audit.json` / recompute from `twin.depth.npz` |
| M2 | Contact proxy | Frame with ≥ 3 depth points inside the obstacle prism (footprint polygon, below top) | Same |
| M3 | Twin − depth residual | Signed point-to-surface distance within 0.15 m, per camera and per frame; summarised as median, MAD, p95 abs, share > 30 mm | `twin.npz`, `twin.depth.npz` |
| M3c | Contact-region residual | M3 restricted to depth points within R_c of the capsule surface | Same |
| M4 | Clearance gap | M1 − twin clearance at the matched CBF update | `audit.json`, CBF log |
| M5 | CBF active | ‖`follower_velocity` − `nominal_velocity`‖ > v_act at either robot | CBF log |
| M6 | CBF no solution | `status` ≠ `feasible` and `slack_soft` > 0 (clearance rows relaxed) | CBF log |
| M7 | Guard active | ‖`follower_command` − `follower_velocity`‖ > v_act at either robot | CBF log |
| M8 | Guard limited | `stretch_guard.status` = `speed_limited` (could not meet every pair limit) | CBF log |
| M9 | Conflict | M5 and M7 in the same update with (Δ_CBF · Δ_guard) < 0 summed over both robots | CBF log |
| M10 | Wall clip | For either robot and any axis: outward component of `follower_command` > `workspace_gain_per_s` × distance to that face + v_act, with the robot grip (from `twin.npz` corners at `twin_time`, or bag TF) | CBF log, `twin.npz`/TF, `cell/bridge.yaml` |
| M11 | At a face | A robot grip within d_face of a box face | Same |
| M12 | Span at full length | A robot-to-hand span in `twin.npz` corners within 0.5 mm of the sheet's rest length (the twin clamped it) | `twin.npz` |
| M13 | Raw span excess | Distance between raw grips (TF robot grip, `/fabric/hand_states` hand) minus rest length, per pair, after jump filtering; positive = longer than the sheet | Bag |
| M14 | Hand speed | Speed of corners 2, 3 after resampling to 30 Hz and a median filter of w_med, samples above v_jump dropped, "moving" above v_move | `twin.npz` corners or bag hand states |
| M15 | Robot speed | Same for corners 0, 1 (from TF) | Same |
| M16 | Follow lag | Lag (0–1.5 s) maximising the cross-correlation of hand velocity (corner 2 or 3) with the robot velocity on its side (corner 0 or 1) | Same |
| M17 | Grip missing | Share of enabled time with the "a grip measurement is missing" fault | CBF log, `review.txt` |
| M18 | Drift episode | Whole-sheet per-frame M3 median beyond θ_drift for longer than T_drift | M3 per frame |
| M19 | Disconnected corner | M3 within r_corner (material distance) of a robot corner beyond θ_drift for longer than T_drift, while the rest of the sheet is not | M3 per frame with material coordinates |
| M20 | Force change | ‖calibrated wrench − its median over the 2 s before arming‖ | Bag F/T |
| M21 | Twin contact | `virtual_collision` true | `twin.status.jsonl` |
| M22 | Estimate contact-region residual | M3c for the estimator mesh | `estimate.npz`, `twin.depth.npz` |
| M23 | Timing | `frame_ms_p50/p95`, `cbf_ms_p95`, `lag_sec`, `skipped_frames`; perception ages; estimator `received_ns − measurement_ns` | Status logs, perception logs |

### 6.2 Analysis parameters

| Symbol | First-pass value | How to set it for the paper |
| --- | --- | --- |
| v_act (activity threshold) | 0.01 m/s | Report sensitivity at 0.005 and 0.02 m/s |
| d_face (face proximity) | 0.01 m | Sensitivity at 0.005 and 0.02 m |
| w_med (median filter) | 0.23 s (7 samples at 30 Hz; 15 at 60 Hz) | Fixed; state it |
| v_jump (glove jump) | 1.5 m/s | Above any human hand speed seen; state it |
| v_move (moving) | 0.02 m/s | State it |
| Latency window τ | 0.7 s | Derive: measured hand-to-robot lag (M16) plus the glove pipeline age (perception logs) |
| R_c (contact region) | – | Derive: the capsule margin (0.095 m) plus the p95 real − twin gap, or report at 0.10, 0.15, 0.20 m |
| θ_drift | – | Derive: p95 of |per-frame M3 median| in the first 60 s after each fit (live_162658 for E3) |
| T_drift | – | Derive: longer than the twin's correction settling time; report at 1, 2 and 5 s |
| r_corner | – | 0.15 m of material distance; sensitivity 0.10 and 0.20 m |
| Episode merge gap | – | 0.5 s; sensitivity 0.25 and 1.0 s |
| Excessive contact-region residual | – | Above the p95 of M3c in frames with real clearance above the margin |

### 6.3 Time alignment

- CBF records are in twin time (`twin_time`), 0.15 s behind wall time. `twin.npz` `corners_ns` and `times_ns` are
  in twin time too. Depth `stamps_ns` and bag stamps are capture or publish times (wall).
- Match depth frames to twin frames by nearest time within 50 ms, and to CBF records within 0.1 s, as the audit
  does. When comparing a twin quantity with a real one at the same physical moment, compare at the same stamp,
  not at the same arrival time.
- Commanded window: `commands_enabled` in the CBF log ∩ deadman-on intervals. Use `/tablet_gui/deadman` from the bag
  for exact edges; `auto_start.log` only to cross-check.

### 6.4 Episodes

1. Mark each commanded update or depth frame with the event of interest: real clearance below the margin (M1 <
   0.095 m), contact (M2, or M21, or excessive M3c/M22), over-stretch (M13 > 0 beyond noise), drift (M18) or a
   disconnected corner (M19).
2. Merge marked frames separated by less than the merge gap into episodes. Record start, end, duration, minimum
   clearance, peak span excess.
3. For each episode, collect the signals over [start − τ, end]: shares of M5, M6, M7, M8, M9, M10 (with faces),
   M17; hand speed p95 and acceleration p95 (M14); robot speed relative to the 0.15 m/s cap; twin clearance (min,
   and whether it stayed above the margin); M21; M20.

---

## 7. Episode descriptions

## A2: conditions, feasibility and module responsibility

A contact with CBF enabled is not automatically an algorithm failure. Use the
complete multi-axis time labels and graded feasibility evidence specified in
`moment_review_protocol.md`. A supported inability to avoid contact under human
boundary motion, span constraints and available authority belongs in its own
operating-envelope stratum. Deliberate guard-off slip is an ablation outcome;
separate the slip onset and detached-grasp time before scoring four-grip control.
The legacy labels below may seed review but are not final event diagnoses.

Replace causal names in publication tables as follows:

| Historical class | Publication description |
| --- | --- |
| no_solution | relaxation with another limit |
| reach_limited | workspace clipping associated |
| avoidable_latency_speed | speed or acceleration associated |
| avoidable_twin_error | measured/twin clearance disagreement |
| input_loss | input loss associated |
| unexplained | unexplained |

Retain overlapping labels and the original class for reproducibility. Explicitly
select `primary_strict` when reproducing the 216/37/26/15/6/1 counts; the old
`class_summary.csv` actually uses `primary` and counts 229/11/13/45/2/1.
Co-occurring relaxation and limits do not prove no feasible trajectory exists.
Re-solving an instantaneous linearized QP could establish only local model
infeasibility, not global physical impossibility. Full matrices and actuation
constraints are absent from the historical log; acknowledge what cannot be
reconstructed. Avoid excluding difficult episodes from overall failure totals.
Centered differentiation/median filtering includes future samples: these are
retrospective descriptors, not deployable early-warning predictors. Compare
causal lagged features at predeclared warning horizons on held-out runs.


---

## 8. Hardware analyses

Each analysis lists: purpose, inputs, steps, outputs, checks. Outputs go to
`experiments/hardware/results/paper/<id>/` (§11).

### A1. Contact confirmation

- **Purpose:** decide whether depth inside the prism (M2) was contact.
- **Inputs:** bags of every run with M2 > 0 or M21 true; `/nuc/preview/rgb/image_raw` (overhead, 5 Hz); audit
  frame times.
- **Steps:**
  1. For each flagged frame, export the nearest preview image (within 0.2 s) and, as controls, an equal number of
     unflagged frames with real clearance below 5 cm from the same runs.
  2. Shuffle; hide run id, condition and time; label each "contact", "no contact", "cannot tell".
  3. Compare labels with M2 (confusion matrix); tune nothing on the labels except reporting the agreement.
  4. Where Silver's wrist camera was up, project its sheet observations (never used by the estimator) onto the
     obstacle as an independent check.
- **Outputs:** `a1/labels.csv`, `a1/confusion.csv`, `a1/contact_by_run.csv`, a contact sheet of example images.
- **Checks:** at least the 4 CBF-on E3 runs with M2 > 0 and a sample of CBF-off frames are labelled.

### A2. Failure attribution, speed envelope, CBF–guard timeline (includes A2b)

- **Purpose:** classify every episode (§7); measure when the CBF, the guard and the walls acted; map the speed
  limit of the current loop.
- **Inputs:** CBF logs, `twin.npz`, `twin.status.jsonl`, `audit` per-frame clearance (recompute per frame; the
  audit stores summaries), bag deadman, TF and hand states, `cell/bridge.yaml`, `cell/twin.yaml`.
- **Steps:**
  1. Build the per-update table for every commanded update: M5–M11, M14–M17, twin clearance, matched M1 and M2.
  2. Run-level summaries: share of commanded time in each state (CBF active, no solution, guard active, guard
     limited, conflict, wall clip with face, at a face, grip missing); hand speed p50/p95 and share above
     0.15 m/s; robot speed p95; follow lag. Pair `01` reported separately.
  3. Build episodes (§6.4) and classify them (§7).
  4. Offline re-solve: for each episode's updates, only if the full historical matrices and bounds can be reconstructed, solve the local CBF QP again with the box faces as hard constraints
     (and separately with the pair limits as hard constraints). Infeasibility concerns that local model only; feasibility is not proof that a physical contact would have been avoided. Historical matrices are not logged, so this test is currently unavailable.
  5. Speed–clearance curve: real clearance (M1) against hand speed over the preceding τ, all CBF-on runs; fit the
     speed at which M1 first falls below the margin (logistic fit of "below margin" on speed); compare with the
     first-order estimate (margin − twin error) / latency ≈ 8 cm/s.
  6. Timeline figure of one representative episode per class: twin and real clearance, M5/M7/M10 bands, hand
     speed, span.
- **Outputs:** `a2/updates_<run>.parquet`, `a2/run_summary.csv`, `a2/episodes.csv`, `a2/class_summary.csv`,
  `a2/resolve.csv`, `a2/speed_clearance.pdf`, `a2/timeline_<class>.pdf`.
- **Checks:** first-pass values (§13) reproduced within rounding; class shares sum to 100 %; every unexplained
  episode listed.

### A3. Drift of the twin–reality gap, and correction by depth

- **Purpose:** explain the drift after each fit and show the gap is observable online.
- **Inputs:** all 21–22 Nov runs; `twin.npz`, `twin.depth.npz`, CBF logs; fit times from the lab log.
- **Steps:**
  1. Per frame M3 (median, both cameras) and M3c; per run against time since the last fit.
  2. Drift (M18) and disconnected-corner (M19) episodes with the derived θ_drift, T_drift.
  3. Per-run refit: run `static-fit` on each run's first still seconds before motion (if ≥ 3 s still; else the last
     still segment before it), grips only, stretch fixed; replay the run (`identify --mode evaluate` with the
     refitted grips) and re-audit. Compare M3 and M4 before and after.
  4. Regress M4 (per-frame and per-run) on M3 and M3c; report r, slope, intercept, with a run-level bootstrap.
  5. Empirical frame-quantile offset (no conformal guarantee): on box_1 runs, the 95th percentile of (twin clearance − real clearance); test the
     coverage on box_2 runs and E5 runs. Repeat with M3c as a covariate (conditional margin).
- **Outputs:** `a3/residual_timeseries_<run>.npz`, `a3/drift_episodes.csv`, `a3/refit.csv`,
  `a3/gap_vs_residual.pdf`, `a3/conformal.csv`.
- **Checks:** first-pass r = 0.71 (49 runs, run medians) reproduced before refining.

### A4. Warm-up evaluation by error and by parameters

- **Purpose:** does the 40–75 s warm-up fit improve the twin, judged by twin − depth error.
- **Inputs:** E5 runs and warm-ups; E3 runs; 20 Nov runs; `fit_apply/result.json`; the distortion folders.
- **Steps:**
  1. Parameters: recovered stretch, bend and hand offsets against the reference (`cell_before` of each distortion
     folder) and the strip bending; log-distance recovered.
  2. In-sample: grip-stage and stretch-stage costs start → fitted (`result.json`); held-out hand-cue error with
     `grip-check`.
  3. As run: M3 (median, MAD, p95, share > 30 mm), M4, M2 per run, before vs after each warm-up, with time since
     the fit as a covariate.
  4. Paired replay (the test): for every E5 run, replay its recorded grips through three twins on the same
     windows: the distorted cell, the fitted cell (`cell_at_restore`), and the E1 reference (`cell_before`).
     Use `twin-compare` (named configurations) or `identify --mode evaluate --override ...`. Score M3 per run.
     Report paired differences per run and the Wilcoxon signed-rank test over runs.
  5. Across days: the same paired replay of the E3 runs with the 20 Nov nominal configuration (28 × 28, 3 cm
     patches, self-contact on, nominal stretch) vs the fitted one, and of the 20 Nov runs both ways.
  6. D3 failure: run `identify --mode sensitivity` on warmup_1_1_233926 and warmup_1_1_155730 for hand height and
     stretch; report their correlation and whether hand height is identifiable from the still hold with Blue's
     wrist and the overhead camera (the cameras the fit used). Note: losing Silver's wrist camera did not change
     the fit's inputs.
- **Outputs:** `a4/parameters.csv`, `a4/in_sample.csv`, `a4/as_run.csv`, `a4/paired_replay.csv`,
  `a4/paired_replay.pdf`, `a4/d3_sensitivity.json`.
- **Checks:** a replay of the as-run twin reproduces the live twin within a few mm (as in the simulation study:
  1.0 mm mean, 3.6 mm p95) before any comparison.

### A5. Fit repeatability (E1)

- **Inputs:** all `fit_apply/result.json`, the 13:00–13:50 still-hold fits, `grip-check` outputs.
- **Steps:** table of stretch (absolute and ×nominal), grip offsets per corner, bending verdict and bounds, cost
  start → fitted, fit time; spread across fits (median, range, coefficient of variation) excluding none, then
  excluding D3 with the reason stated.
- **Outputs:** `a5/fits.csv`, `a5/fits.pdf`.

### A6. Stretch guard: what it costs and buys (E4 and the single-layer baselines)

- **Inputs:** bags (TF, hand states, F/T, deadman) of E4 and E3 runs; CBF logs.
- **Steps:**
  1. Raw spans per pair (M13) after jump filtering; time above (rest − guard slack) and above rest; peaks.
  2. Force change from the arming baseline (M20) per robot; time above the measured comfort and slip levels if
     available, otherwise distributions only.
  3. Compare CBF only (guard off), both, guard only (CBF off): M13, M20, M2, M5, M10.
  4. Over-stretch and disconnected-corner episodes (M13, M19) with their classes.
- **Outputs:** `a6/spans.csv`, `a6/force.csv`, `a6/layers.pdf`.
- **Checks:** spans from the bag agree with `twin.npz` corners whenever the twin did not clamp.

### A7. Visual correction on hardware, and the estimator against a withheld camera

- **Inputs:** E3 runs with `estimate.npz`; bag observations of Silver's wrist camera.
- **Steps:**
  1. Replay each run's twin three ways on raw depth: free run (no correction), corrected with the recorded
     estimates, and the live record. Same windows, same grips.
  2. `estimator-withheld <run> --withhold blue` (and overhead), after explaining why replay marks most frames
     degraded.
  3. Score the estimator and the twin against Silver's wrist observations where that camera was up (never used by
     either).
- **Outputs:** `a7/correction.csv`, `a7/withheld.csv`.

### A8. Prediction and timing

- **Inputs:** all closed-loop runs; status logs; perception logs; bags.
- **Steps:** `prediction-eval` at 0.1, 0.33 and 1 s on every run; frame time p50/p95, CBF time p95, lag, skipped
  frames; the latency chain per stage: camera capture → observation (perception logs), glove capture → hand state
  (bag stamps), estimator `received_ns − measurement_ns`, twin delay 0.15 s, CBF period 67 ms, command → arm
  motion (joint states; reference `2026-11-18_joint_response`).
- **Outputs:** `a8/prediction.csv`, `a8/timing.csv`, `a8/latency_chain.pdf`.

---

## 9. Simulation re-runs (R1–R7)

Decided: re-run the simulation studies with the hardware-era settings. Keep the 15–16 Nov results (tag
`sim-eval-2026-11-16`) and write new data to `$SIM_EVAL_DATA/rerun_2026-11/`, results to
`experiments/sim_eval/results_rerun/`.

### 9.1 Settings to change in the simulated cell

| Setting | 15–16 Nov study | Re-run |
| --- | --- | --- |
| Twin grip model | 3 cm patch (2 × 2) | One held particle per corner (`grip_insets_m: [0, 0, 0, 0]`) |
| Twin self-contact | On | Off |
| Twin stretch, bending, density | Nominal stretch, package bending, 0.14 kg | Fitted-equivalent stretch (fit in sim), strip bending 1.4e-5 N m, 0.215 kg/m² |
| Identification | Bank fit of bend and shear | `fit-apply` (grips, stretch, bending stage) on the new warm-up |
| Warm-up | 2 and 4 cm insets | The 194 s, 24-hold warm-up of `twin.yaml` (`warmup` section), with scripted hand moves for the person's cues |
| Online adaptation | On | Off |
| CBF margin, robot speed and acceleration | 4 cm, 0.1 m/s | 9.5 cm, 0.15 m/s, 0.4 m/s² follower, 36 deg/s joints |
| Guard slack | 3 cm | 3.5 cm |
| Depth cameras feeding the estimator and twin | Three | Blue's wrist and the overhead, as on hardware |
| Plant arm model | Cartesian servo, no lag | Joint-velocity response with the measured 0.2–0.8 s lag and 65–99 % delivery (add a first-order lag + rate limit to the plant's arms) |
| Workspace | None | The hardware boxes as walls on the plant's robot grips (R7) |
| Obstacle | Table box, circular capsule | Box-like obstacles sized as box_1 and box_2 with fitted capsules |

Every change is a configuration or a small plant option; record each in the re-run's provenance file.

### 9.2 Re-runs

| # | What | Procedure | Output |
| --- | --- | --- | --- |
| R1 | Replay decomposition (S3) with the new twin | `run_offline.py s3` on the 14 recorded datasets with the new twin configuration; correction on/off; fitted vs nominal vs true coefficients | Updated decomposition table |
| R2 | Identification with known truth | `fit-apply` on the 14 datasets; plus E5-style distortions (stretch ×0.8, bend ×30, hands +3 cm, combined) applied to the twin with the plant's truth known; Blue wrist + overhead cameras | Recovery table; hand-height identifiability |
| R3 | Speed envelope | S4 closed-loop carry with the hardware settings; leader speed 0.05, 0.10, 0.15, 0.20, 0.25, 0.35 m/s; arm lag 0, 0.25, 0.5, 0.8 s; margin 4, 9.5, 15 cm; 3 repeats each on a reduced grid if time is short | Envelope: true minimum clearance and contact vs speed and lag |
| R4 | Real human motion | Extract hand trajectories from the E3 bags (`/fabric/hand_states`), express them relative to the grasp, drive the plant with `run_teleop_replay.sh`; conditions: as run, depth-calibrated margin (A3), online grip refit, faster arm | Counterfactual table |
| R5 | Attribution check | Inject twin error (coefficient or grip offset) and latency (added delay) separately with known truth; run A2's classification on the plant logs | Confusion of injected vs labelled cause |
| R6 | Weights and priority | Sweep guard gain (1, 2, 4 s⁻¹), slack (2, 3.5, 5 cm), CBF soft-row weights, and strict priority vs a weighted combination; include a deep-pull carry where clearance and slack cannot both hold | Pareto curve of true clearance against true pull |
| R7 | Workspace | Hardware boxes on the plant's arms; CBF with and without the box faces as constraints; boxes enlarged | Contacts that are reach-limited, and how many a workspace-aware CBF or larger reach removes |

Scoring in simulation uses plant truth (true clearance, true pull at the grip patches from the plant's cloth
mechanics), as `score_closed.py` and `true_tension.py` already do.

---

## 10. Statistical reporting

## Statistical reporting and provenance

All current hypotheses were chosen after inspection. Describe them as
post-hoc/exploratory, with effect sizes. Keep obstacle strata and temporal/session
dependence visible. Non-significant hand-speed differences do not demonstrate
equivalent task difficulty or absence of confounding. Use tie-aware exact
permutation calculations, not the no-ties exact Mann-Whitney distribution.
Record inclusion sensitivity, endpoint definitions, multiplicity and uncertain
labels. A single session does not create independent operators or sheets.

Hash analysis source contents, each input table/cache, configs, raw manifests,
parameters and output versions. A git SHA plus `dirty=true` cannot reproduce the
executed source. Give each step its own provenance file instead of overwriting
one folder-level record. Do not mistake a manifest hash for re-verifying raw bytes.

---

## 11. Code layout, outputs and provenance

```
experiments/hardware/analysis/
  catalog.py        frozen run list (§5), conditions, exclusions, fit times
  hwdata.py         loaders (run folder, fabric_hw_data, bag), time alignment, commanded windows, filters
  metrics.py        M1–M23
  episodes.py       §6.4 and §7
  a1_contact.py  a2_attribution.py  a3_drift.py  a4_warmup.py  a5_fits.py  a6_guard.py  a7_correction.py  a8_timing.py
  stats.py          §10
  figures.py        paper figures (reuse experiments/sim_eval/analysis/plotstyle.py)
experiments/hardware/results/paper/<a1..a8>/   CSV, JSON, PDF and PNG outputs
```

- Entry point: add `fabric_run.sh paper <a1|...|a8|all>` running each script with the venv.
- Every output folder gets `provenance.json`: commit, catalogue hash, parameter values (§6.2), input file
  checksums, date.
- Figures: PDF for the paper, PNG for the docs, one style module.
- Tables: CSV with units in the column names.
- No result is quoted in the paper or the plan unless it comes from these outputs.

---

## 12. Per-prompt checklist

1. Read this file and the relevant part of the plan.
2. Is the external drive mounted? Is the cell restored (§2)? Is the data committed?
3. Which analysis id? Which runs from the catalogue? Which parameters (§6.2), and are they derived yet?
4. Use or extend the scripts of §11; never one-off inline code for a result.
5. Check the first-pass reference values (§13) are reproduced before reporting new ones.
6. Write outputs and provenance; update the plan's numbers and mark them final.
7. Log what was run and found in the day's lab log or the analysis README.

---

## 13. First-pass reference values (to reproduce)

Computed on 24–25 November with quick scripts. Files: `/media/taha/ExtermeLinux/claude-1000/
-home-taha-ros2-colcon-ws-src-oarbots/firstpass_2026-11-24/` (`agg.py`, `runs.json` per-run audit summary,
`speeds.json`, `conflict.json`, `walls.json`).

| Quantity | Value | Metric |
| --- | --- | --- |
| E3 runs with depth inside the box | CBF on 4 of 9, off 9 of 9 | M2 |
| E3 frames inside per run | on median 0 (0–79), off 147 (67–245) | M2 |
| E3 5th-percentile real clearance | on median +3.1 cm, off −11.1 cm | M1 |
| Gap vs residual | r = 0.71, slope 1.3, 49 runs (run medians) | M4 vs M3 |
| Real − twin clearance, E3 CBF on | median −4.3 cm (−9.9 to +1.1) | M4 |
| Twin − depth, fitted E3 CBF on | median −31 mm, MAD 30, p95 105 (run means, both cameras) | M3 |
| Twin − depth, nominal 20 Nov | median −50 to −84 mm, p95 124–140 | M3 |
| Hand speed | p50 median 9.4 cm/s; p95 median 33 cm/s (24–40); above 15 cm/s 28 % (18–44 %) | M14 |
| Robot speed p95 | 14.8 cm/s | M15 |
| Follow lag | 0.50 s (IQR 0.47–0.53) | M16 |
| CBF active, E3 CBF on | median 66 % (58–77 %) of commanded updates | M5 |
| Guard active, E3 CBF on / off | 24 % (15–30 %) / 83 % (70–93 %) | M7 |
| Conflict, E3 CBF on | 19 % (11–27 %) | M9 |
| No solution with guard or wall, all CBF-on runs | median 24 % (10–52 %), present in 40 of 40 | M6 ∧ (M7 ∨ M8 ∨ M10) |
| Wall clip, E3 CBF on / off | 69 % (46–80 %) / 64 % (48–93 %) | M10 |
| At a face, E3 CBF on | 76 % | M11 |
| Span at full length | CBF only 35 %, both 27 %, guard only 9 % (medians) | M12 |
| Twin contact (virtual collision) | in 20 of 40 CBF-on runs, median 0.3 % of updates | M21 |
| Grip missing, E3 | median 29 % (2–62 %) | M17 |
| Twin frame p95 | 11–17 ms | M23 |
| Stretch fits | 7 of 8 within ×0.034–×0.041 of 30 000; D3 ×0.13 | A5 |


## 14. Current binding corrections

## Measurement and sampling

- M1 is the third-smallest signed distance of visible, quality-gated depth
  samples to a fitted collision capsule, conditional on at least 50 points.
  Call it **observed capsule clearance**. It is not whole-sheet minimum clearance
  or distance to the actual prism. Missing/occluded surfaces can be closer.
- M2 is a depth-in-prism proxy. Specify the minimum point count, depth density,
  prism calibration, table/base plane and tolerance. Verify robustness to erosion,
  dilation, top-height error, time offsets and persistent-event definitions.
  Top-surface contact may yield M2=0; sensor/segmentation errors may yield M2>0.
  Do not call the count a rigorous lower bound without a no-false-positive case.
- Keep physical contact, depth proxy, virtual twin contact, excessive residual,
  large endpoint separation and missing input as separate endpoints. An excessive
  residual is not itself contact, stretch, or a disconnected grasp.
- Use deadman-enabled exposure, including stopped commands, as the operational
  denominator. Also report the nonzero-command subset. Integrate durations using
  timestamps and split gaps; update counts divided by 15 Hz are an approximation.
  Report coverage and exclusion rates by condition and camera.
- Recompute every downstream result after changing M7. A6 currently retains
  the old speed-cap-contaminated value in all 47 run rows.

## A1: independent review

Keep Claude's annotations as provisional. Obtain human labels on anonymized
clips where possible, with an uncertainty option and an explicit visibility
criterion. A still image at 5 Hz cannot resolve every possible contact.
Provide a second rater/adjudication if feasible. Keep condition and depth flags
hidden, record frame/clip offsets and uncertainty by obstacle.
The intentionally sampled flagged/control frames do not identify population
recall, specificity, predictive value or contact prevalence without sampling
weights and representative labels. Decidable-only agreement has selection bias.

## A2: conditions, feasibility and module responsibility

A contact with CBF enabled is not automatically an algorithm failure. Use the
complete multi-axis time labels and graded feasibility evidence specified in
`moment_review_protocol.md`. A supported inability to avoid contact under human
boundary motion, span constraints and available authority belongs in its own
operating-envelope stratum. Deliberate guard-off slip is an ablation outcome;
separate the slip onset and detached-grasp time before scoring four-grip control.
The legacy labels below may seed review but are not final event diagnoses.

Replace causal names in publication tables as follows:

| Historical class | Publication description |
| --- | --- |
| no_solution | relaxation with another limit |
| reach_limited | workspace clipping associated |
| avoidable_latency_speed | speed or acceleration associated |
| avoidable_twin_error | measured/twin clearance disagreement |
| input_loss | input loss associated |
| unexplained | unexplained |

Retain overlapping labels and the original class for reproducibility. Explicitly
select `primary_strict` when reproducing the 216/37/26/15/6/1 counts; the old
`class_summary.csv` actually uses `primary` and counts 229/11/13/45/2/1.
Co-occurring relaxation and limits do not prove no feasible trajectory exists.
Re-solving an instantaneous linearized QP could establish only local model
infeasibility, not global physical impossibility. Full matrices and actuation
constraints are absent from the historical log; acknowledge what cannot be
reconstructed. Avoid excluding difficult episodes from overall failure totals.
Centered differentiation/median filtering includes future samples: these are
retrospective descriptors, not deployable early-warning predictors. Compare
causal lagged features at predeclared warning horizons on held-out runs.

## A3: monitor validity and margin

M3 and M4 share the same geometry and depth source; correlation is partly
structural. Report cross-camera, within-condition and within-fit checks, and
temporal holdout prediction before claiming an online detector. The audit's
cross-camera association remains strong but does not remove shared calibration
or establish warning performance. Define false alarms, missed events and lead time.

The historical 11.7 cm number is an **empirical frame-quantile offset**. It is
not a split-conformal guarantee. Correlated frames, obstacle distribution shift,
and choosing covariates/bins on the evaluation data invalidate that reading.
Use held-out runs for exploratory validation; distinguish equal-run frame
coverage from complete-run coverage. A standard 95% split-conformal bound using
one maximum-error score per run needs at least 19 exchangeable calibration runs
for any finite nonrandomized bound. Box_1 supplies ten, or five if restricted to
CBF-on. Use the infinity order statistic when the rank exceeds sample size.
Do not simply cap the rank or interpolate it. Even adequate sample size would
not establish exchangeability between obstacles or closed-loop safety.

## A4-A7: replay and identifiability

- The material-identification primary cases are the informative directions:
  a twin more extensible than the reference, and a twin too resistant to bending.
  Confirm mismatch before fitting; judge shape/extension recovery and held-out
  useful motion. More bending deformation usually corresponds to less bending
  stiffness. D3 hand-height and combined distortions are separate robustness
  questions; stiff-stretch/compliant-bend plateaus are controls; shear is not a
  claimed identified parameter. Eligible failed fits stay in the results.
- E5 has four fitted distortion cases and 24 test trajectories. Report each
  fit separately, then trajectory consistency conditional on that fit. Do not
  promote trajectory-level p-values to evidence of repeated fit reliability.
- A4 old/new comparison changes grips, numerics/contact and several coefficients.
  It establishes a configuration-bundle effect. Isolate factors on the same
  recordings for claims about which factor causes improvement.
- Signed median bias can cancel opposing errors. The robust tanh-50-mm RMS is
  bounded by 50 mm. A hypothesis-specific 150 mm gate drops the worst points and
  changes the scoring set. Report common independently selected samples, ungated
  distance errors, p95, support rejection and visibility. Use triangle distances
  or quantify nearest-vertex/normal approximation at each mesh resolution.
- Replay differences (corrected-vs-live mean particle discrepancy median 8.5 mm,
  maximum 30 mm) do not meet the planned few-mm reproduction check. Equal scalar
  scores or p>0.05 do not prove replay equivalence. Preserve complete internal
  state, time phases, correction integrator, resets and all deadman intervals.
- Local sensitivity/Fisher rank with independent point noise is not structural
  or global identifiability. Profile the joint hand-height/stretch objective,
  test multiple starts, use correlated noise and validate on held-out motion.
- Hardware spans do not establish local fabric strain or force. Do not claim
  a pull bound while F/T sign, scale, baseline and inertial effects are unverified.
  E4 both-on n=2 should be compared with E4 guard-off n=3, with task caveats;
  pooling E3/E5 into both-on is not a factorial layer comparison. Within E4,
  further separate intact-grasp, slip, post-slip and recovery conditions rather
  than evaluating each recording as one homogeneous trial.

## A8: conditional rollouts and runtime

Label the old prediction test **recorded-future-grip conditional replay**.
For prospective prediction compare held grips and a velocity extrapolation
computed only at the prediction origin; use no future measured robot or hand
motion. Report origin availability, horizon, delay and capture/receipt times.
The live corrected future state is a future-measurement reference, not a causal
baseline. Use identical still/motion windows and scoring support.
Timing percentiles do not prove a hard 60 Hz deadline. Report missed-deadline
and skipped-frame rates, wall-clock real-time factor and separate CBF frequency.

## Statistical reporting and provenance

All current hypotheses were chosen after inspection. Describe them as
post-hoc/exploratory, with effect sizes. Keep obstacle strata and temporal/session
dependence visible. Non-significant hand-speed differences do not demonstrate
equivalent task difficulty or absence of confounding. Use tie-aware exact
permutation calculations, not the no-ties exact Mann-Whitney distribution.
Record inclusion sensitivity, endpoint definitions, multiplicity and uncertain
labels. A single session does not create independent operators or sheets.

Hash analysis source contents, each input table/cache, configs, raw manifests,
parameters and output versions. A git SHA plus `dirty=true` cannot reproduce the
executed source. Give each step its own provenance file instead of overwriting
one folder-level record. Do not mistake a manifest hash for re-verifying raw bytes.
