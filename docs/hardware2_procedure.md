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
  The only exception is the identification in step F4, whose result the next block needs.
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
| F | ~~Pull staircase ×2 + identification (P1–P3)~~ dropped 2026-12-07 (F note) | both | — | two pull runs as data |
| G | Carries over an obstacle: nudging, force twin, force CBF | both | 3 h | ~30 runs |
| H | Sheet B: bending, shape fit, slip, carries (P5; no staircase since 2026-12-07) | both | 2 h | runs |
| I | Optional: moving bases (B1–B3) | one at a time | 1–2 h | `base_mode` decision |
| J | End of day | | 15 min | stock system back |

A realistic split:
- day 1: A (the day before), B, C, D, E, F;
- day 2: B, G;
- day 3: B, H, and I if there is time.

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
| drift > 0.2 N/min | The sensor is still warming up. Wait 20 min and repeat. If it still drifts, the staircase still works: it uses the change since its own start, and lasts ~90 s. Note the number. |
| motion p95 > 3 N | Expected (inertia, cables). The force test uses quasi-static holds only. |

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
  unpowered, Silver ~13.9 N). The twin compares the 0.5 s per-axis median force with it, not single samples.
- `FORCE_LIMIT_N` = the smallest of: arm margin, ½ × slip force, the comfortable pull (one value; 3.5 N on
  2026-12-07, arm margin and comfort skipped).

| Problem | What to do |
| --- | --- |
| Slip peaks vary by more than ×2 | The corner is not seated the same way each time. Mark the grasp point on the fabric with tape, repeat 5 more times, take the median. |
| Slip under 3 N | The grip is too weak for a meaningful staircase. Re-seat the corner deeper in the fingers (as in the November runs) and repeat. If it stays under 3 N, set `PULL_ABORT_N` from it anyway and use `PULL_STEPS="0.0025 0.005 0.0075 0.01 0.015 0.02"` in F. |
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

## F. Pull staircase and identification (P1–P3)

> **Reinstated 2026-12-07 ~22:55 (user):** every paper claim is tested on hardware. The staircase is rerun with the
> human-side corners clamped to a fixed rig (the person is not the anchor). See the 2026-12-07 lab log, last section.

> **Dropped 2026-12-07 (user).** The woven sheet barely stretches along its threads: no stretch stiffness to
> identify. With a person holding the far edge, the staircase measured the person's arm (`pull_192518`: Blue
> rose ~1.2 N/cm, no jump; Silver ~0.2 N over 4 cm, never taut). Over-stretch is detected from the jump in the
> measured force instead (unloaded 0.05-0.4 N, start-of-motion jolt <= 1.9 N after the 0.5 s filter, limits
> 5.5 / 11.1 N). F1 runs kept as data: `pull_192238` (ended at 15 s, stale force), `pull_192518` (complete).

**What it does:** the person holds the free corners just taut and still. Both robot grips step **away** from the hands
(0.5, 1, 1.5, 2, 3, 4 cm at 1 cm/s, 4 s holds), then back down the same steps, then return. The twin logs its
predicted pull on each grip (`grip_pull_n`); the wrist sensors give the measured pull. The staircase ends early, and
goes straight back to the start, when:
- the measured pull change exceeds `PULL_ABORT_N`;
- a wrist force is older than 0.2 s.

It does not start without a fresh force on both wrists.

### F1. Run the staircase (two repetitions)

**One person, spoken (2026-12-07):** `fr warmup-start --check`, then `fr warmup-auto --pull` runs both repetitions
end to end (twin start, enable, deadman prompts, staircase, save, review), like block E. The steps below are the
manual equivalent.

Terminal 1, the twin (foreground, warm-up profile: CBF and guard off, the cell's own material):
```bash
fr warmup-start --check                                # warm-up pose = the start pose
BANK_MAX_SECONDS=30 PROFILE=pull fr warmup-twin        # PULL_ABORT_N defaults to "5.5 11.1" (Blue Silver, D)
```
Wait until the twin follows the measured grips: about 2 min for the estimator to warm up. In terminal 2,
`fr status` should show the twin running with no fault. Then:
1. The person draws the sheet **just taut**: straight hand-to-robot sides, no sag, no visible stretch. Gloves to the
   overhead camera. Hold still from now on.
2. Terminal 2:
   ```bash
   fr enable                                            # commands on, both bridges armed
   fr warmup --nominal --wait 30                        # tablet: press the deadman once when asked
   ```
3. About 90 s of steps; the laptop reports `measured_pull_change_n` and the holds.
4. When it says the warm-up is over (the bank result is not used), press the deadman once to stop.
   Ctrl+C terminal 1 (this writes the recordings), then:
   ```bash
   fr save experiments/hardware/sessions/<date>_fabric_run/pull_<time>
   fr review experiments/hardware/sessions/<date>_fabric_run/pull_<time>
   ```

Repeat once: the person releases the tension, re-draws it just taut, and runs F1 again. Record both run names.

You should see a measured pull change that rises with the steps, from a fraction of a newton to a few newtons, and
falls again on the way down. One repetition may end early on the abort limit. That is fine if at least 4 holds were
reached.

| Problem | What to do |
| --- | --- |
| "no fresh wrist force at the start": staircase does not run | The calibrated force is not reaching the laptop. Check with `fr check`. Blue's comes from Silver's laptop: if Silver's session restarted, wait 10 s, or `fr ft session silver normal`. |
| Aborted at the first or second step | The sheet started too taut, or the limit is low. The person gives ~1 cm of slack and repeats. If it aborts again, use finer steps: `PULL_STEPS="0.0025 0.005 0.0075 0.01 0.015 0.02"`. Never raise `PULL_ABORT_N` above ½ × slip. |
| Change stays under ~1 N even at 4 cm | Too slack. The person draws tighter (still comfortable) and repeats. The steps cannot exceed 4 cm (refused above 0.04 m). |
| The corner slides in the fingers during a step | The abort limit is above the real slip: lower `PULL_ABORT_N` to ⅓ × slip and repeat. Note it. |
| "NO GO: the twin starts at the NOMINAL coefficients" | You left out `--nominal`. Rerun `fr warmup --nominal --wait 30`. |
| "NO GO: … warm-up geometry …" or "not in warm-up-only mode" | The twin was started without `PROFILE=pull` or from the wrong pose. `fr stop-twin`, then `fr warmup-start`, then F1 again. |
| "NO GO: twin commands are OFF" | `fr enable` was refused (a hand unseen at that moment). Show both gloves, `fr enable` again. |
| The person moved during a hold | The hold is noisy; the analysis drops holds with command > 3 mm/s. If the person moved a lot, repeat. |

### F2. Identify the stretch (offline, the GPU must be free: no twin running)

> Dropped 2026-12-07 (see the F note).

```bash
fr paper pull experiments/hardware/sessions/<date>_fabric_run/pull_<rep1> --replay
```

This re-simulates the logged grips at stretch × s for s in 0.03…30, on the live solver (8×6) and a converged one
(32×20), and picks the s with the smallest hold RMS. Output: `<run>/pull_identify/result.json`, `holds.csv`.
It takes about 10–20 min.

Look at:
- `first_order`: the scale, R² and leave-one-out error (a quick check; it is biased at 8×6);
- `replay.8x6.best_scale` and `best_rms_n`, and the same for 32×20;
- `hysteresis`: the loading vs unloading pull at the same step.

Then a finer pass around the best grid point s*:
```bash
fr paper pull <rep1 run> --replay --scales <s*/2>,<s*/1.4>,<s*>,<s*×1.4>,<s*×2>
fr pull-apply <rep1 run> 8x6                         # writes experiments/hardware/cell/stretch_force.yaml (sheet A)
```

Use 8×6, the live twin's solver: the identified stretch is an effective value for that solver.

| Problem | What to do |
| --- | --- |
| `pull-apply` refuses: the best scale is at the end of the grid | Widen the scales in that direction (e.g. `--scales 10,30,100,300`) and rerun the replay. |
| Fewer than 4 holds found | Too much motion during the holds, or an early abort. Repeat F1. |
| RMS at the best scale larger than the measured pull range | Twin and sensor disagree on the shape of the curve, not only its scale. Do not apply; send me `result.json` and `holds.csv`. |
| Hysteresis (loading − unloading) larger than `best_rms_n` | Pre-registered as evidence **against** the claim (the elastic twin cannot match both). Note it; do not tune around it. Continue: block G still tests the identified twin. |

### F3. Held-out check on repetition 2

> Dropped 2026-12-07 (see the F note).

```bash
fr paper pull <rep2 run> --replay --solvers 8x6 --scales 1,<s* of rep1>
```

Scale 1 is the shape-fitted twin and s* is the force-identified one. Write both hold RMS values in the log.
**Pre-registered support:**
- the force-identified twin predicts rep 2 within the F2 sensor accuracy (C2 rest median);
- and it does so clearly better than the shape-fitted twin.

Also compare s* from rep 1 with the s* that a full `--replay` on rep 2 finds. They should agree well within the
difference between sheets A and B; block H decides that.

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

### G3. Force-identified twin

> **Reinstated 2026-12-07 ~22:55 (user):** every paper claim is tested on hardware. The staircase is rerun with the
> human-side corners clamped to a fixed rig (the person is not the anchor). See the 2026-12-07 lab log, last section.

> Dropped 2026-12-07: no identified stretch (F note). G runs `TWIN=fitted`.

Same carry, 5 + 5 runs, alternated `fitted, force, force, fitted, fitted, force, force, fitted, fitted, force`:
```bash
TWIN=fitted fr go
TWIN=force fr go
```
`go` refuses `TWIN=force` without a `stretch_force.yaml` for the current sheet.

### G4. CBF on the modelled pull

> **Reinstated 2026-12-07 ~22:55 (user):** every paper claim is tested on hardware. The staircase is rerun with the
> human-side corners clamped to a fixed rig (the person is not the anchor). See the 2026-12-07 lab log, last section.

> Dropped 2026-12-07: needs `TWIN=force` (F note). Over-stretch is caught by the stretch guard and the measured-force jump.

`FORCE=on` turns on the CBF's model-tension rows at `FORCE_LIMIT_N`, plus the strain rows. It needs `TWIN=force`,
`CBF=on` and an explicit limit.

```bash
TWIN=force FORCE=on FORCE_LIMIT_N=<from D> fr go        # 3 normal carries
TWIN=force FORCE=on FORCE_LIMIT_N=<from D> fr go        # 3 pull-away runs (below)
TWIN=force fr go                                        # 3 pull-away runs without the force rows (control)
```

**Pull-away run:** after commands-on, the person walks slowly backward, ~20 cm over 10 s, so the sheet tightens,
then holds 5 s. With the force rows, the robots should give way so that the modelled pull stays at the limit.
Measured pull at the wrists is the outcome. Stop with the deadman if the person feels more than the comfort level.

### G5. After the block

```bash
fr results                                              # all audited runs -> experiments/hardware/results/runs.csv
```

| Problem (blocks G and H) | What to do |
| --- | --- |
| `go`: "TWIN=force needs …stretch_force.yaml" | F2 not done for this sheet: `fr pull-apply`. |
| `go`: "identified on sheet A, the cell now holds B" | The stretch belongs to another sheet: run F on this sheet, or `fr material restore <backup>`. |
| `go`: "FORCE=on needs FORCE_LIMIT_N" / "needs TWIN=force and CBF=on" | Add the variables as above. |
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

1. Weigh sheet B.
2. Bending: on each of the two strips, read the overhang l (cm) at which the tip reaches the 41.5° line, at both ends
   and on both faces: 8 readings.
   ```bash
   fr material bend <mass_g> <l1> <l2> <l3> <l4> <l5> <l6> <l7> <l8>   # prints G and the next command
   fr material set B <mass_g> <G>                                       # backup printed: write it in the log
   ```
   `material set` moves sheet A's `stretch_force.yaml` into its backup: `TWIN=force` now needs sheet B's own.

### H2. Shape fit, capacities, staircase, identification

- **Shape fit:** block E with sheet B. If `fit-apply` refuses because B is far from A, widen the search and the
  acceptance, and note it:
  ```bash
  FIT_RANGE="-1.5 1.5" FIT_MAX_DECADES=1.5 fr fit-apply <warmup run>
  ```
- **Grip slip** (D step 2) for sheet B: 3 pulls per direction, per robot. A different fabric slips differently. Set
  `PULL_ABORT_N` for B.
- ~~**Staircase** ×2 (F1), then **identification** (F2, F3)~~ dropped 2026-12-07 (F note).

### H3. Carries

Carries with `TWIN=fitted` (G1); the force-twin comparison is dropped (F note).

### H4. Back to sheet A

At the end of the block, put sheet A back in the cell configuration:
```bash
fr material restore experiments/hardware/sessions/<date>_material/B_<time>     # the backup printed in H1
fr material show
```

This restores sheet A's twin, estimator and `stretch_force.yaml` as they were before `material set B`. Clip sheet A
back.

**Pre-registered (material identification):**
- A and B give clearly different identified stretch scales: the difference is larger than the rep 1 vs rep 2
  spread of each;
- each sheet's identified stretch predicts its own held-out holds better than the other sheet's stretch does
  (offline, L2).

| Problem | What to do |
| --- | --- |
| A typo in `material set` | `fr material restore <the backup it printed>`, then set again. |
| Sheet B cut to another size | It will not work: the grasp pose, grip points and guard assume 84 × 84 cm. Cut it to size. |
| Sheet B much heavier (> 400 g) | Check the arm margin again (D step 3) before the staircase. |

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
2. **Cross-material check.** Replay each sheet's rep 2 at the other sheet's identified stretch. Scales are relative
   to the run's own cell stretch (`grep "  stretch:" <run>/cell/twin.yaml`). For example, on sheet B's rep 2:
   ```bash
   fr paper pull <B rep2> --replay --solvers 8x6 --scales 1,<s*_B>,<stretch_A / stretch_B-cell>
   ```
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
| F | Run names; holds reached; abort or not; peak measured change; s* (8×6, 32×20); RMS; hysteresis; rep 2 RMS at 1 and s* |
| G | Run name, condition, anything unusual (contacts, collisions, dropouts) |
| H | Sheet B mass, overhang readings, G, the `material set` backup path, then the F numbers again |
