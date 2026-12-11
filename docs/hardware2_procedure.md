# Hardware session 2: step-by-step procedure

This is the order of work for the second hardware block, from the desk to the end of the last lab day. Each step lists
the command, what you should see, and what to do when it goes wrong. The reasons and the design behind each step are
in [fabric_hardware2_prep.md](fabric_hardware2_prep.md). Lab mechanics that did not change (bring-up, perception,
obstacle capture, known problems) are in [scripts/hw/README.md](../scripts/hw/README.md).

All commands run from the repository root on the compute laptop: `scripts/hw/fabric_run.sh …`, written below as
`fr …`. Ideally run `alias fr=scripts/hw/fabric_run.sh` first.

**Rules that hold for the whole session:**
- The deadman is the stop. It is a toggle: press once to start, press again to stop. Nothing else stops the arms on
  a fabric limit, and **there are no workspace walls any more**: the arms can reach each other.
- Every step is a script. If something needs a command that is not here, add a `fabric_run.sh` subcommand first.
- During a recording block, run scripts and relay what they say; analysis comes between blocks or later.
  Force analysis and any fitting in F2 take place between recording blocks, before the frozen-model evaluation.
- Write every number this procedure asks for into the day's lab log,
  `experiments/hardware/sessions/<date>_lab_log.md`, with the time.
- No GPU analysis while a twin is running. The live twin needs the GPU to hold 60 Hz.

## Overview

| Block | What | Robots | Time | Output |
| --- | --- | --- | --- | --- |
| A | Desk: deploy, offline check, equipment | none | ½ day | deployed commit, replay-check PASS |
| B | Bring-up | both | 30 min | `cell_up` all OK |
| C | Wrist F/T calibration and checks (F1–F3) | one at a time, sheet off | 3 h | new `oarbot_*_ft.yaml`; H5 pass |
| D | Capacities (P0) | both, sheet on | 45 min | sheet mass, slip force, arm margin, comfort → `PULL_ABORT_N`, `FORCE_LIMIT_N` |
| E | Shape fit for sheet A | both | 30 min | fitted cell |
| F | Normal carries, force check, optional twin correction, fresh validation (P1–P3) | both | depends on fit | development runs, frozen twin, held-out runs |
| G | Carries over an obstacle: nudging, force twin, force CBF | both | 3 h | ~30 runs |
| H | Sheet B: bending, shape fit, slip, repeat F and matched controller carries (P5) | both | 2 h + analysis | material comparison |
| I | Optional: moving bases (B1–B3) | one at a time | 1–2 h | `base_mode` decision |
| J | End of day | | 15 min | stock system back |

A realistic split:
- Completed on 7 Dec: calibration, sheet A shape fit, nine G2 nudging carries.
- Final day, 8 Dec: B, F and G3–G4 on A, then H on B, and J. Capture any same-session clearance baseline before teardown.
- Moving bases remain optional after the required sheet trials.

Blocks C and D are needed once. Repeat B at the start of every day.

---

## A. At the desk, before the lab

### A1. Commit, push, deploy

Nothing of the 6 Dec work is committed yet, and the robots run committed code only.

1. Commit the branch `jazzy-platform-hardening` and push it to `fork`.
2. In the lab (the helpers must be reachable): `fr deploy-helpers`. This stops both sessions, rebuilds
   `~/fabric_ws` on both helpers at the fork's branch head, and runs `cell_up.sh`.
3. `fr build-laptop`, if any laptop package changed since the last build. It did on 6 Dec: `fabric_twin`,
   `fabric_state_estimator`, `fabric_cell`, `human_hand_tracking`, `oarbot_runtime`.

You should see: "Deployed …" for both helpers, and `cell_up` step 4 reporting the deployed commit equal to the fork.

| Problem | What to do |
| --- | --- |
| `setup` refuses: the workspace has local edits | Someone changed `~/fabric_ws` on that helper. Look with `scripts/hw/lab.sh session <robot> exec git -C fabric_ws status`; do not discard other people's work without asking. |
| A helper answers on Wi-Fi only | Plug its Ethernet cable in; rerun `cell_up.sh` (README, known problems). |
| The twin dies at start with `No module named 'warp'` | `fr build-laptop` (never plain colcon). |

### A2. Offline readiness check (no robots)

```bash
fr replay-check experiments/hardware/sessions/2026-11-22_fabric_run/live_010204
```

This runs the laptop's live nodes (current code, current cell) on a recorded November run, on a private ROS domain
(44, localhost only, no commands), for 150 s. It prints PASS or FAIL per check:
- the estimator publishes;
- `degraded` is set on under 50 % of analyses;
- the twin runs and nudging is active;
- the corners agree: robots p95 < 2 mm, hands < 2.5 cm;
- frame time p95 < 16.7 ms;
- no faults other than start-up and glove dropouts;
- `grip_pull_n` is logged on every update.

Run it with nothing else on the GPU.

| Problem | What to do |
| --- | --- |
| Frame time FAIL only | Something else used the GPU (`nvidia-smi`). Rerun with the GPU idle. On 6 Dec it read 18.9 ms with a GPU job beside it; the November live twin ran at 15.7 ms. If it still fails idle, tell me before the lab. |
| "still holds placeholder transforms (measured: false)" | The launch file lost `nominal_grips:=true` (scripts/hw/replay_check.launch.py). Do not edit the cell's calibration. |
| Hangs after "playing" | Ctrl+C. The script stops the launch with SIGINT, then SIGKILL after 60 s. Look at `launch.log` in the output folder. |

### A3. Equipment

- Masses 0.2, 0.5 and 1 kg with a hook, and a string loop that the gripper can hold.
- A spring or luggage scale (0–50 N).
- A kitchen scale (to 1 g) to weigh the sheets.
- Tape measure.
- Cable ties for the wrist camera and F/T cables.
- Sheet B: a visibly different fabric (a stiffer weave or a knit), cut to **84 × 84 cm**. The twin, grasp pose and
  grip points assume that size. Cut two extra strips of 2.5 × 20 cm from the same fabric, along each direction, for
  the bending test.
- The cantilever bend tester with the 41.5° line (as on 17 Nov).
- The obstacle box(es) of November, or a new one.
- Spare USB cable for a wrist camera.

---

## B. Bring-up (every lab day)

Physical first, as in the README: robots, helpers, NUC and tablet powered; laptop Ethernet to the switch; Blue's
Rokubi USB on Silver's riser hub; wrist camera cables with slack and strain relief. Tablet: fabric GUI, Fabric
Follow (CBF) on for both robots, deadman off.

**Power the F/T sensors at least 30 minutes before step C.** The sensor drifts while it warms up, and step C2 measures
the drift.

```bash
scripts/hw/cell_up.sh            # 10 steps, each OK / WARN / FAIL
fr clocks --fix                  # only if a clock is over 5 ms
fr perception 7200               # 2 h; fr check shows its age; restart it when it expires
fr check
```

You should see all 10 `cell_up` steps OK. Step 4 shows the deployed commit equal to the fork; step 7 shows both bases
OK (≤ 1 cm grip shift).

| Problem | What to do |
| --- | --- |
| Step 7, a base WARN or FAIL | Rerun with the arms at the start pose (a marker partly hidden by an arm gives a fit-only WARN). A real offset > 2 cm: re-park the Dingo (lab log 18 Nov), or re-measure it into `calibration.yaml` and re-capture the obstacle background. |
| Step 4, the deployed commit differs | `fr deploy-helpers`. |
| A camera's frames 0.4–0.6 s old | Something on the laptop subscribed to a full-resolution image. Close it; restart that host's session (README, "Camera images stay on their hosts"). |
| No 192.168.1.200 on the laptop | `cell_up.sh` re-adds it. |

---

## C. Wrist F/T calibration and checks (F1–F3, gates H5/H6)

**Why:** the current compensation assumes a 1.19 kg tool. The cell added about 0.95 kg (camera, mount, cables), so
about 9.3 N goes uncompensated, and its direction changes as the wrist turns. The force test needs ~1 N accuracy.

**Setup:**
- Sheet OFF both arms.
- Cameras, mounts and cables exactly as in the runs, tied down. A cable that moves between poses spoils the fit.
- Nothing within reach of the wrists. In setup mode the arm moves with the Kinova position action **without the
  deadman**: keep the e-stop in hand.

Blue's sensor is read on Silver's laptop (`fabric-ft-blue` runs in Silver's session). So:
- calibrate Blue first, while Silver's session runs normally;
- any restart of Silver's session also restarts Blue's F/T node.

### C1. Calibrate (both robots, then one deploy)

```bash
fr start-pose                       # both arms to the grasp pose (deadman: press once, again to end)
fr ft poses blue                    # writes experiments/hardware/cell/ft_poses_blue*.csv (already there, regenerating is harmless)
fr ft calibrate blue                # type yes; Blue's session restarts in setup_mode; 27 wrist poses, ~10 min
fr ft calibrate silver              # same for Silver
```

The poses move only the wrist (joints 4 and 5 by ±0.6 rad, joint 6 by ±90°), in an order where joint 6 never jumps
more than 90°. Each run saves `experiments/hardware/sessions/<date>_ft/ft_cal_<robot>_<time>.yaml` and the log.

**Check before applying:** the fitted mass should be about **1.0 kg** (measured 2026-12-07: Blue 0.97 kg, Silver 1.03 kg;
the earlier 2.0–2.3 kg guess rested on a broken 1.19 kg Blue fit). The centre of mass should be 7–9 cm from the sensor,
on the camera's side (Blue's and Silver's cameras sit on opposite sides of the gripper, so their x/y offsets have
opposite signs). Each run also saves `ft_cal_<robot>_<time>.samples.json` (gravity and mean wrench per pose), kept
when the fit fails.

```bash
fr ft apply blue experiments/hardware/sessions/<date>_ft/ft_cal_blue_<time>.yaml
fr ft apply silver experiments/hardware/sessions/<date>_ft/ft_cal_silver_<time>.yaml
```

Then commit the two `src/oarbot_launch/config/oarbot_*_ft.yaml` files, push, and run `fr deploy-helpers`. The driver
reads the compensation at session start, and every check below reads the **deployed** compensation.

| Problem | What to do |
| --- | --- |
| "action server not available" | The session is not in setup mode: `fr ft session <robot> setup`, then rerun `ft calibrate`. |
| Blue: no force data, calibration waits | Silver's session is not running, so `fabric-ft-blue` is down: `fr ft session silver normal`, wait 10 s, rerun. |
| Fitted mass off 1.0 kg by more than 0.15 kg, or COM > 12 cm from the sensor | Something touched or pulled (a cable dragging, a hand). Fix it and calibrate again; do not apply. |
| The output file already exists (`Path.open('x')` refuses) | Two runs in the same second. Rerun. |
| A pose looks close to the other arm or the camera cable winds up | E-stop. Note the pose number from the log and tell me; the pose set can be trimmed. |

### C2. Validate (H5)

`validate rest` and `motion` need setup mode, while `load`, `drift` and `record` work in the normal session.
Do Silver's setup-mode checks first: restarting Silver's session also restarts Blue's F/T node.

```bash
fr ft session silver setup
fr ft validate silver rest          # 8 held-out poses: compensated |f| at rest
fr ft validate silver motion        # H6: |f| while moving, no sheet (reported only)
fr ft session silver normal

fr ft session blue setup
fr ft validate blue rest
fr ft validate blue motion
fr ft session blue normal

fr start-pose                       # back to the grasp pose (deadman)
fr ft validate blue load            # hang 0.2, 0.5, 1 kg from the grip on the printed countdown
fr ft validate silver load
# both at once, in two terminals, nobody touches either arm for 10 min:
fr ft validate blue drift
fr ft validate silver drift
```

Each check prints `RESULT {...}` and saves `validate_<robot>_<mode>_<time>.json` in `sessions/<date>_ft/`.

| Check | Pass |
| --- | --- |
| rest | median < 1 N, max < 2 N |
| load | scale within 5 % of m·g for each mass; direction within 5°; correct sign (the load reads downward in `base_link`) |
| drift | slope < 0.2 N/min and range < 1 N over 10 min |
| motion | reported only. November: ~5 N p50 unfiltered while moving |

**Gate H5 passes when rest, load and drift pass on both robots. Do not run block F before H5 passes.**

| Problem | What to do |
| --- | --- |
| rest fails everywhere by about the same amount (~9 N) | The old compensation is still loaded. Check that the new yaml was committed, pushed and deployed (`cell_up` step 4), and that the session restarted after the deploy. |
| rest fails at one or two poses only | A cable touches or pulls at those poses. Re-route it, then repeat C1 for that robot. |
| load: scale off by > 5 % but the direction is right | Mass label wrong, or the string touches the gripper body. Re-hang and repeat. If it is still off, the sensor scale is suspect: stop and tell me. |
| load: direction off by > 5°, or the sign reversed | Frame or axis-flip error (Blue (x, −y, −z), Silver (−x, y, −z) in `rokubi::compensate`). Stop the force part of the session and send me the JSON. Blocks E and G can still run; F cannot. |
| drift > 0.2 N/min | The sensor is still warming up. Wait 20 min and repeat. If it still drifts, record the drift and baseline for the carry block and include its uncertainty in the force comparison. |
| motion p95 > 3 N | Inertia and cables can dominate moving-wrist readings. Report moving and quasi-static carry intervals separately, using the motion validation to interpret the residual. |

---

## D. Capacities (P0): set `PULL_ABORT_N` and `FORCE_LIMIT_N`

Normal sessions, arms at the grasp pose (`fr start-pose`), sheet A clipped in both robots' fingers as in the runs.
The command `fr ft validate <robot> record --seconds 20 --label <name>` records the compensated force for 20 s while
someone loads the grip by hand. It reports the peak, its time, the p95 and a 10 Hz trace.

1. **Sheet mass.** Unclip sheet A and weigh it. If it differs from the 152 g in `twin.yaml` by more than 5 g, run
   `fr material set A <grams>`. Clip it back.
2. **Grip slip** (for each robot). The person pulls the free sheet along the edge, slowly increasing, until the
   corner slides in the fingers:
   ```bash
   fr ft validate blue record --seconds 20 --label slip_edge_1
   ```
   - 5 pulls along the edge, 5 along the diagonal, each robot.
   - The slip force is the peak before the slide. Take the **median** per direction, and use the smaller direction.
   - Re-seat the corner after every slip.
3. **Arm margin** (for each robot). Pull horizontally toward the person with the spring scale at 5, 10, 15 N…,
   recording with `--label margin`. Stop at the first force where the grip moves visibly (> 5 mm on the tape) or
   the arm complains. The margin is the last force it held without moving.
4. **Person comfort.** The person holds a corner with the tagged glove and pulls for 2 minutes at increasing levels;
   the robot on that side records (`--seconds 120 --label comfort`). Note the comfortable level.

Then set, and write in the lab log:
- `PULL_ABORT_N` = 0.8 × slip force per robot (user 2026-12-07: 20 % below slip, not half), as
  `PULL_ABORT_N="<Blue> <Silver>"` (one value means both). Default `"5.5 11.1"` (slip Blue ~6.9 N with its gripper
  unpowered, Silver ~13.9 N). This setting belongs to the legacy pull profile. Its filtered abort is not established for normal `go` runs; the deadman remains the operating stop.
- `FORCE_LIMIT_N` = the smallest of: arm margin, ½ × slip force, the comfortable pull (one value; 3.5 N on
  2026-12-07, arm margin and comfort skipped).

| Problem | What to do |
| --- | --- |
| Slip peaks vary by more than ×2 | The corner is not seated the same way each time. Mark the grasp point on the fabric with tape, repeat 5 more times, take the median. |
| Slip under 3 N | Re-seat the corner and repeat the slip measurement. Use the measured capacity to select the model-force limit and the load range of the carries. |
| `record` shows a constant offset > 1 N at the start | Drift since C2. The analysis uses the change from the start of each recording, so this does not matter; note it. |

---

## E. Shape fit for sheet A

As in November (README "Full run"). The sheet is clipped and the area under it empty.

```bash
fr warmup-start --check                                # warm-up pose = the start pose since 2026-12-07: only a check
#   clip the sheet; area under it empty
BANK_MAX_SECONDS=30 fr warmup-auto --nominal           # spoken: still hold + robot moves + called hand moves, ~3.5 min
fr fit-apply experiments/hardware/sessions/<date>_fabric_run/warmup_1_1_<time>
```

You should see `warmup-auto` complete with every robot step within 1.5 cm and the return error ~0. Then `fit-apply`
(~40–60 s) writes the grip points and the stretch to the cell, with a backup in `<run>/fit_apply/cell_before`.
November: stretch ×1.07–×1.12 of the previous value.

| Problem | What to do |
| --- | --- |
| "NO GO: … glove unseen" | Turn the glove tags to the overhead camera. `warmup-auto` retries while a hand drops out. |
| "NO GO: twin fault …" | `fr status`. A stale grip of a few % is normal; a dead node: `fr stop-twin`, rerun. |
| An arm does not move although "Following" | Kinova latch: `fr arm-start`, then repeat. |
| `fit-apply` refuses (stretch outside ×0.3–×3) | Keep the current cell and note the number. For sheet A this would mean a slipped corner: re-seat and repeat E. |

---

## F. Force validation during normal carries (P1–P3)

**Active protocol from 8 Dec 2026, user decision.** Collect normal full hand-following carries. The CBF uses
forces calculated by the twin; calibrated wrist F/T provides the independent physical reference. The sequence is
initial carries, optional twin correction, a frozen configuration, fresh validation carries, then matched live
force-on/off trials. This supersedes the fixed-clamp plan at the end of the 7 Dec log.

### F1. Initial carries and first-run data check

Use the sheet A shape fit from E. Set up the obstacle with G0, then follow G1 for each carry:

```bash
TWIN=fitted CBF=on FORCE=off NUDGE=gated fr go
```

Before the first run, check that the recorder can write through `/home/taha/fabric_hw_data` and reopen the saved
files. On the first saved run, verify both calibrated wrist streams, `grip_pull_n` for both robot grips,
timestamps, measured grips, commands, deadman state, twin/estimate recordings, camera coverage and the saved
cell/condition files. Confirm the controller diagnostics needed to identify active force/strain constraints are
available before the comparison block.

Use ordinary lifting, lowering, lateral movement and changes in hand separation, including loading and unloading
within the measured grip capacities. Brief natural pauses help distinguish sheet load from wrist motion effects.
Log grip slip, contact and camera losses against run time. Inspect the first run before collecting the block.
Designate these initial runs as development data in the log. Record the planned number of fresh validation and
comparison runs before inspecting their outcomes.

### F2. Check the existing twin, correct it only if needed, then freeze it

Stop the live compute before GPU analysis. The existing force report accepts full carry runs:

```bash
fr paper force --runs <development-run-1> <development-run-2>
```

Compare synchronized predicted and measured force for each wrist in a common frame and with a consistent sign.
Keep absolute load and change from a recorded baseline explicit. Preserve the raw readings and independent sensor
calibration; record baseline subtraction and filtering once and apply the same rules across conditions. Report
moving and quasi-static intervals separately, using C2's sensor uncertainty and motion residuals.

Check bias, error in newtons, peak underprediction and the observed load range, especially near `FORCE_LIMIT_N`.
If the existing twin is adequate, retain it. If a correction is needed, estimate it from the development carries
and record its parameters, source runs, sheet and solver. A stiffness change affects the simulated shape and must
be checked for shape error and timing. A correction to predicted force must also be propagated consistently into
the CBF force prediction and command sensitivities.

**Implementation status.** `paper force --runs` provides a diagnostic report. The existing `paper pull` analysis
requires `warmup_pulling` staircase frames, and `pull-apply` consumes that analysis result. A carry-based fitting
and apply command is still needed if a correction is required. The launcher now accepts `TWIN=fitted FORCE=on` directly for testing the existing shape fit.
`TWIN=force` still requires a sheet-specific `stretch_force.yaml` when applying a force-derived correction. Record the actual configuration
used; the label `TWIN=force` alone does not establish validation.

Freeze the model, solver, correction, force-processing rules, nudging, camera inputs and obstacle configuration.
Save the configuration and source run IDs. Whole fresh runs are held out from fitting.

### F3. Fresh validation with the frozen twin

Collect fresh G1 carries with the frozen model and force constraints off. Use `TWIN=fitted` when retaining the
existing fit, or `TWIN=force` once a carry-derived model has an implemented apply path. Score these runs with the
same force-processing rules as F2. Report per-wrist prediction errors and peak underprediction with shape error
and camera/F/T coverage.

Loads well below the intended limit validate that observed range. Extend the normal motion within the measured
capacities if near-limit evidence is needed. If validation triggers further tuning, move those runs into the
development set, freeze the revision and collect new held-out runs. Preserve every revision and result.

---

## G. Carries over an obstacle (sheet A)

### G0. Obstacle

```bash
fr start-pose --check
fr obstacle background                      # only if the empty cell changed since the saved reference
#   place the box under the sheet's intended centre; step out of view
fr obstacle detect box_hw2
fr obstacle use <printed candidate dir>     # after checking obstacle.png and the size against the tape
```

### G1. How every run goes

```bash
<CONDITION VARIABLES> fr go
```
1. `go` brings the arms to the start pose if needed (deadman), starts the bridges and the twin, and says "twin
   ready" once it follows the measured grips (~2 min the first time: the estimator warms up).
2. First deadman press: commands on, both bridges armed; the formation is captured then.
3. The person leads the carry over the obstacle, slowly, ~1 min of motion; the laptop speaks a cue at 60 s.
4. Press the deadman to stop, then `fr stop-go` from another terminal (or Ctrl+C in the `go` terminal). It saves,
   reviews and audits. Write the run name and anything unusual in the log.

**No workspace limits:**
- watch the two wrists when the person leads the robots toward each other;
- watch the wrist camera cables;
- watch near-singular poses (the arm slows down but does not stop).

The deadman is the only stop.

### G2. Nudging block (shape follows the estimate only in the middle)

Condition variable `NUDGE`:

| Value | What |
| --- | --- |
| `off` | No nudging. |
| `gated` | 6 Dec design, cell default: middle only (no force within 12 cm of the edges), normal component only, confident estimates only, critically damped ~1 s. |
| `gated_k25` | The same gating at legacy strength (stiffness 25, damping 10, cap 5 m/s²). |
| `legacy` | November behaviour. |

On the November data (prep §4.3) all three nudgers reduced the depth error:
- legacy by 2.3 mm in the interior, but it stretched the edges;
- gated_k25 by 0.5 mm, with no edge cost;
- gated by 0.2 mm.

Legacy is not run again. This block decides between gated and gated_k25 live.

9 runs, 3 per condition, in this order (balanced against fatigue and drift):

| # | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| NUDGE | off | gated | gated_k25 | gated_k25 | off | gated | gated | gated_k25 | off |

```bash
NUDGE=off fr go
NUDGE=gated fr go
NUDGE=gated_k25 fr go
```

Same obstacle and the same carry each time, `TWIN=fitted`. The person must not know which condition runs: the
operator at the laptop starts it.

**Pre-registered:** switch the cell default to gated_k25 if, against gated, it is:
- not worse at the edges (kinking, edge strain);
- better in the interior (twin vs depth).

This is judged offline (L3), not in the lab. Until then, all later blocks run the default (`gated`).

### G3. Frozen twin comparison

F3 supplies the held-out force-prediction result. If F2 changed the twin, compare the original shape fit with the
frozen corrected twin on matched carries with force constraints off. Keep obstacle, nudging and camera inputs
fixed. Use the existing G3 allocation of five carries per model, interleaved in this order:
`fitted, corrected, corrected, fitted, fitted, corrected, corrected, fitted, fitted, corrected`.

Use `TWIN=fitted` for the original fit and `TWIN=force` for the corrected twin after its apply path is implemented.
Record prediction error against wrist F/T, shape error and computation time. When F2 retains the original twin,
F3 evaluates that model directly and the ten-run model comparison can be omitted.

### G4. CBF on the modelled pull during full carries

Run matched full hand-following carries using the frozen F model, a common `FORCE_LIMIT_N` from D, clearance CBF
on and nudging fixed. Include the same ordinary load/unload movement in each condition. Allocate three carries
per condition, interleaved `off, on, on, off, off, on`. This is a chosen minimum collection target, with run-level
uncertainty reported in the analysis. The F development runs remain outside this comparison.

Use `TWIN=fitted` to test yesterday’s shape fit directly. Use `TWIN=force` after applying a corrected model.
For the existing fit, the launcher commands are:

```bash
TWIN=fitted CBF=on FORCE=off NUDGE=gated fr go
TWIN=fitted CBF=on FORCE=on FORCE_LIMIT_N="5.5 11.1" NUDGE=gated fr go
```

`FORCE_LIMIT_N` accepts one common positive value or two values in Blue/Silver order. User confirmed on 8 Dec
that the initial absolute twin-force limits are Blue 5.5 N and Silver 11.1 N. With two values, the hand-corner
constraints use the smaller limit, 5.5 N. `FORCE=on` currently enables both model-tension and strain rows. These commands compare the combined constraint
block with clearance-only control. To isolate force control, implement independent force/strain selection and hold
strain settings fixed across conditions, recording the actual settings. A ranking comparison similarly requires
changing the priority order explicitly. Log the enabled rows and their activity for every run.

The CBF force limit uses twin-calculated load. Wrist F/T supplies the evaluation trace. Report measured peak load,
time above the common limit, predicted load, constraint activity, clearance/contact, grasp separation, grip slip
and motion completion. Runs in which the model-force constraint never activates still contribute to prediction
validation; control-effect claims require observed intervention. Post-run corrections are replay results; each live
control result belongs to the model that actually generated that run's commands.

The 7 Dec measured-force abort was implemented in the pull profile. Verify any separately added `go` stop before
relying on it and log its threshold and activation. Retain the deadman stop throughout the comparison.

### G5. After the block

```bash
fr results                                              # all audited runs -> experiments/hardware/results/runs.csv
```

| Problem (blocks G and H) | What to do |
| --- | --- |
| `go`: "TWIN=force needs …stretch_force.yaml" | Complete the explicit model apply path described in F2 for this sheet, preserving its source runs and frozen configuration. |
| `go`: "identified on sheet A, the cell now holds B" | The stretch belongs to another sheet: run F on this sheet, or `fr material restore <backup>`. |
| `go`: "FORCE=on needs FORCE_LIMIT_N" / "needs TWIN=fitted or TWIN=force, CBF=on" | Add the variables as above. |
| The two wrists or cameras approach each other | Press the deadman. Look for damage; restart only if none. Note the run. |
| An arm stops following, bridge says Following | Kinova latch: `fr arm-start` (`go` does it at start). |
| `fr watch` frame time > 16.7 ms | Something else on the GPU (an analysis): stop it. Runs above it are kept but marked. |
| A glove drops out for seconds | The twin holds the hand's last position; the estimate is marked degraded and nudging skips it. Turn the tag to the overhead camera. Repeated dropouts: restart perception (`fr perception 7200`). |
| A wrist camera stops publishing | USB drop: fix the cable; `scripts/hw/lab.sh session <robot> stop` and `start`, then `fr perception 7200`, `fr bridges start`. |
| "A compute launch is already running" | `fr stop-twin`. |
| The twin "re-placed" (divergence) during a run | Expected rarely. Note the time; the run is kept. |

---

## H. Sheet B (P5)

### H1. Bending and mass

**Sheet B measured on 7 December, selected on 8 December:** real woven carbon fibre, 84 × 84 cm, 144 g
(0.2041 kg/m²). Overhangs (cm): 20, 24.6, 19.4, 22, 28, 21.5, 19, 19.8. Mean 21.79 cm,
G = 0.002588 N·m (0.00188–0.00345 from the mean ±2 s.e.); see `sessions/2026-12-07_lab_log.md`, Sheet B.
The user selected the existing nominal carbon stretch/shear `[30000, 30000, 6000]` with that measured isotropic
bending for B's initial model, followed by B's own warm-up fit. Both twin and estimator use B's measured mass and
bending. The initial cell snapshot is `sessions/2026-12-08_sheet_B_prep/203739/cell_B_initial`.
Sheet A was restored before switching; its full material/grip backup is `sessions/2026-12-08_material/B_203739`.

1. Weigh sheet B.
2. Bending: on each of the two strips, read the overhang l (cm) at which the tip reaches the 41.5° line, at both ends
   and on both faces: 8 readings.
   ```bash
   fr material bend <mass_g> <l1> <l2> <l3> <l4> <l5> <l6> <l7> <l8>   # prints G and the next command
   fr material set B <mass_g> <G>                                       # backup printed: write it in the log
   ```
   `material set` moves sheet A's `stretch_force.yaml` into its backup: `TWIN=force` now needs sheet B's own.
   It also saves `calibration.yaml` and `fusion.yaml`, so `material restore` restores the fitted grip offsets.
   The command retains stretch; reset it explicitly when selecting a different starting prior, as done for B above.

### H2. Shape fit, capacities and carry-based force validation

**B vision check (8 December):** the active workspace HSV settings were tuned on A and miss most of B in the
captured carrying views. Pretrained SAM 2.1 Tiny now feeds an isolated, commands-disabled estimator trial, with
good qualitative tracking through a corner fold. Timing remains unqualified: the approved 350 ms shadow trial
accepted observations at 3.63/2.38/0.43 Hz (overhead/Blue/Silver), and the estimate remained degraded with glove
gaps. The normal configuration retains 250 ms; measured carbon depth remains sparse. Complete the vision work in
`fabric-carbon-vision-review-2026-12-08.md` before treating the warm-up or carries as qualified B data.
Stream preflight alone does not establish correct sheet segmentation.

Current execution choices are in `sessions/2026-12-08_lab_log.md`: use B's own warm-up and shape fit, measure B's
grip slip, freeze the model, then repeat the four chosen conditions (baseline, force, force+strain, CBF off), three
carries each. The model-force limits remain Blue/Silver 3.5/7 N only if B's measured slip permits them; the common
weft/warp strain limit is 7%. Wrist F/T is recorded for evaluation and is not used to stop normal carries.

- **Shape fit:** block E with sheet B. If `fit-apply` refuses because B is far from A, widen the search and the
  acceptance, and note it:
  ```bash
  FIT_RANGE="-1.5 1.5" FIT_MAX_DECADES=1.5 fr fit-apply <warmup run>
  ```
- **Grip slip** (D step 2) for sheet B: 3 pulls per direction, per robot. A different fabric slips differently. Set
  `PULL_ABORT_N` for B.
- **Normal carry protocol:** repeat F1–F3 on B. Preserve separate development and fresh validation runs and a frozen model for each sheet.

### H3. Carries

Repeat G3 if the twin was corrected, then G4 on B. For the material-adaptation claim, also collect matched carries
with the grasp-distance baseline on both sheets. Record force, strain and distance-guard settings explicitly so the
baseline difference is interpretable. Use the same model-force limit across A and B where both measured capacities
permit it. A per-sheet twin fit is allowed; record it and freeze it before evaluation. Compare wrist load, grasp
separation and clearance together.

### H4. Back to sheet A

At the end of the block, put sheet A back in the cell configuration:
```bash
fr material restore experiments/hardware/sessions/<date>_material/B_<time>     # the backup printed in H1
fr material show
```

This restores sheet A's twin, estimator and `stretch_force.yaml` as they were before `material set B`. Clip sheet A
back.

**Material evaluation plan (revised 8 Dec):**
- Evaluate each frozen model on whole held-out carries from its own sheet and the other sheet (offline, L2).
- Report whether own-sheet force prediction improves over the other sheet's model and over the original shape fit.
- Report any fitted material difference with its uncertainty. Record the load range and whether it excites the material sufficiently to distinguish the models.

| Problem | What to do |
| --- | --- |
| A typo in `material set` | `fr material restore <the backup it printed>`, then set again. |
| Sheet B cut to another size | It will not work: the grasp pose, grip points and guard assume 84 × 84 cm. Cut it to size. |
| Sheet B much heavier (> 400 g) | Check the arm margin again (D step 3) before the carry block. |

---

## I. Optional: moving bases (B1–B3)

Only if blocks C–H are done and the cables allow it. Blue's F/T USB runs to Silver's laptop, so the robots cannot
separate far. If any step fails, keep `base_mode: 'off'`; nothing else depends on it.

1. **B1, odometry.**
   - `ros2 topic hz /oarbot_<robot>/dingo/platform/odom/filtered` on the session domain
     (`source scripts/hw/laptop_env.sh` first).
   - If the topic name differs, fix `src/oarbot_launch/config/oarbot_<robot>_dingo_bridge.yaml`, commit, push and
     deploy.
   - Then `fr bases`, drive the base 30 cm by hand (teleop), and run `fr bases` again.
   - Pass: odometry and the roof markers agree to within 1 cm.
2. **B2, wheels off the floor.**
   - Set `base_mode: split` for that robot in `experiments/hardware/cell/bridge.yaml`, then commit, push and deploy.
   - With the deadman, the person moves the hand 30 cm sideways.
   - Pass: a base command appears only beyond 20 cm and goes to zero when the deadman is pressed.
3. **B3, on the floor, one robot, no sheet.**
   - The same 30 cm move, once arm-only and once split.
   - Pass: the grip world error is not worse than arm-only.
   - After B3, re-park the base and rerun `fr bases`.

---

## J. End of the day

```bash
fr results
fr perception-stop
scripts/hw/lab.sh session blue stop; scripts/hw/lab.sh session silver stop; scripts/hw/lab.sh session nuc stop
scripts/hw/lab.sh stock blue start; scripts/hw/lab.sh stock silver start
scripts/hw/lab.sh snapshot blue; scripts/hw/lab.sh snapshot silver     # must report "unchanged"
```

Unplug and put back anything added physically. The run data is under `/home/taha/fabric_hw_data/`; check the disk
space for the next day.

---

## K. Problems that can appear at any step

| Symptom | Cause | Fix |
| --- | --- | --- |
| An arm does not move although its bridge says "Following" | Kinova latch after a > 0.2 s command gap | `fr arm-start` |
| Every ssh fails although the hosts ping | Lab password cached empty | `rm -rf $XDG_RUNTIME_DIR/fabric_lab`, rerun `cell_up.sh` |
| `start-pose` aborts: "already has a publisher" | Bridges running | Fixed in the script; rerun |
| The twin's sheet floats above the depth points in RViz | Grip points or stretch stale | Repeat block E (shape fit) for this sheet |
| Perception expired (no gloves, twin waits) | `perception` runs for its set seconds | `fr perception 7200` |
| Deadman press does nothing | A press counts after ~60 ms steady and 0.3 s after the last toggle; the e-stop or a silent Arduino turns it off | Release, press again. Check the tablet GUI shows the Arduino. |
| `fabric_run.sh` edited during a run | bash reads scripts while running | Fixed: the script is read whole. Still, do not edit it during a run. |
| Something not in this list | | Stop with the deadman, `fr stop-go` or `fr stop-twin`, save the run, write the time and message in the log, and ask me. |

---

## L. After the session (offline, not during recording)

1. **Force pilot on the new runs** (absolute forces with the new calibration):
   ```bash
   fr paper force --runs <run> <run> ...      # appends to experiments/hardware/results/paper/hw2/force_new_runs.csv
   ```
   It covers the commanded window and the quasi-static moments (command < 1 cm/s for ≥ 1 s).
2. **Cross-material check.** Replay each sheet's held-out carry trajectories with each frozen sheet model and
   with the original shape fit, preserving the run's solver and other material settings. Use the carry analysis
   path from F2. Record the absolute coefficients as well as any relative scales. Score each wrist separately and
   report the observed load range and uncertainty.
3. **Nudging on the new runs.** Each G2 run ran one variant live, so they are compared across runs, not replayed.
   - `fr results` gives each run's audit, including twin vs depth.
   - The per-region scoring (edge band vs interior, edge kinking) of `nudge_hw2.py` currently reads only the
     catalogued November runs. Extending it to the new runs is analysis work for after the session.
4. **Re-compensate the November F/T** with the new calibration and repeat the §2.2 pilot (open item).
5. **Replay check of a new run:** `fr replay-check <new run>`, to confirm the live nodes replay the new data.

## Lab log: numbers to write down

| Block | Numbers |
| --- | --- |
| C | Fitted mass and COM per robot; rest median and max; load scale and direction per mass; drift slope and range; motion p95 |
| D | Sheet mass; slip median per direction and robot; arm margin per robot; comfortable pull; `PULL_ABORT_N`; `FORCE_LIMIT_N` |
| E | `fit-apply` stretch and grip changes |
| F | Development and held-out run IDs; frozen model and source runs; any correction; baseline/filter rules; load range; per-wrist error and peak underprediction; shape error |
| G | Run ID and frozen model; force/strain/distance/ranking settings; limit and constraint activity; measured peaks/exceedances; clearance/contact, slip, completion, dropouts |
| H | Sheet B mass, overhang readings, G, the `material set` backup path, then the F numbers again |
