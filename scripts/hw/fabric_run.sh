#!/usr/bin/env bash
# One fabric run on the real cell, from the compute laptop (repo root), after scripts/hw/cell_up.sh:
#   fabric_run.sh start-pose [--check]  both arms to the experiment's start pose (grasp.yaml) if either is more
#                                       than 1.5 deg off; deadman held; bridges restarted (scripts/hw/start_pose.sh)
#   fabric_run.sh recentre              the same move whatever the offset
#   fabric_run.sh warmup-start [--check]  separate, narrower warm-up pose (warmup_grasp.yaml), through the deadman
#   fabric_run.sh stop-go               end a running go from another terminal (as Ctrl+C there)
#   fabric_run.sh restart [blue|silver|both]  after a camera/F-T cable drop: sessions, perception, bridges, check
#   fabric_run.sh arm-start             restart both arms' Kinova velocity API (the driver's silent latch); start-pose does it
#   fabric_run.sh arm-to <robot> <home|grasp|six joints> [--retreat]   ONE arm in joint space (grasp_joints.py), MoveIt-
#                                       checked, 15 cm from the other arm, deadman held; --retreat when it is already
#                                       closer: the path may only move away from the other arm (2026-11-21 collision)
#   fabric_run.sh perception [seconds]  perception on all three cameras (workspace profile), default 3600 s
#   fabric_run.sh perception-stop
#   fabric_run.sh bridges start|stop    the joint-mode CBF bridges with the cell's bridge.yaml (start disarmed)
#   fabric_run.sh twin [run_dir]        estimator + twin + CBF + RViz, commands OFF, recording into run_dir;
#                                       BANK=true also starts the parameter bank (needed for `warmup`);
#                                       MATERIAL="10 0.1" starts twin and bank at bend x10, shear x0.1 (warm-up test)
#                                       (default: a new experiments/hardware/sessions/<today>_fabric_run/live_<time>)
#   fabric_run.sh go [run_dir]          for an operator away from the screen: perception and bridges must run;
#                                       starts the twin (commands off) in the background, then switches commands
#                                       on and arms the bridges at the FIRST DEADMAN PRESS once the twin is
#                                       ready; speaks what happens (scripts/hw/auto_start.py). Ctrl+C: commands
#                                       off, bridges disarmed, twin stopped, run saved and reviewed, then both arms
#                                       back to the start pose without the deadman (a press stops it). Same after
#                                       twin / warmup-twin. NO_RETURN=1 skips it
#   fabric_run.sh obstacle background   refresh the reusable empty-work-area reference from all three cameras
#                                       at the grasp pose (sheet off or held away, nobody in view)
#   fabric_run.sh obstacle detect [name] [detector options]   reuse the saved background with the object placed,
#                                       with the arms at the grasp pose: finds the object and
#                                       writes obstacle.yaml/.urdf/.obj/.png (scripts/hw/obstacle_detect.py)
#   fabric_run.sh obstacle fit <capture_dir> [--background dir] [detector options]
#                                       rebuild a model from saved depth without connecting to the cell
#   fabric_run.sh obstacle use [dir]    make a detected obstacle the twin's (cell/obstacle.yaml; the next
#                                       twin/go uses it); default: the last successful detect or fit
#   fabric_run.sh obstacle clear | show back to twin.yaml's virtual box | what the twin will use
#   NO_OBSTACLE=1 fabric_run.sh go      baseline with no obstacle at all (no model, no virtual box; CBF and stretch guard on)
#   TWIN=fitted|nominal|old CBF=on|off fabric_run.sh go   E3 conditions (default fitted, on): nominal = same model with
#                                       nominal stretch and no grip offsets; old = the 2026-11-20 sheet model; CBF=off =
#                                       following only (clearance still logged); written to <run>/condition.txt
#   GUARD=on|off fabric_run.sh go       E4: stretch guard on (default) or off (CBF must stay on); in condition.txt
#   fabric_run.sh cell-distort stretch=10 bend=30 hands=0.03   E5: deliberately wrong twin (any of the three: stretch and
#                                       bending scales, both hands' grip points this many m higher); cell backed up
#                                       first, refused if already distorted; every go/warm-up records it (DISTORT= in
#                                       condition.txt); fit-apply then searches and accepts +/-1.5 decades of stretch
#   fabric_run.sh cell-restore          the cell as it was before cell-distort (discards fit-apply results since)
#   fabric_run.sh cell-distort show     whether the cell is distorted, and how
#   fabric_run.sh closed-fingers [seconds]   RViz only: Blue's fingers drawn closed (its gripper does not work; the
#                                       driver reports 0 = open). go/twin start it with RViz; this is for an RViz started
#                                       otherwise with experiments/hardware/cell/fabric_cell.rviz (fabric_cell/closed_fingers.py)
#   fabric_run.sh status [seconds]      go/no-go readout (scripts/hw/twin_monitor.py)
#   fabric_run.sh watch [seconds]       readout every 5 s during a commanded run
#   fabric_run.sh enable                twin commands on (formation captured now) + both bridges armed; checks that
#                                       the twin accepted it (it refuses while a hand is unseen) and retries twice
#   MATERIAL="10 0.1" fabric_run.sh warmup-twin [run_dir]  the twin for a warm-up (own terminal): bank on,
#                                       twin and bank start at the given wrong bend/shear scales, empty work
#                                       area (collider 50 m below; the area under the sheet must be clear),
#                                       bank search widened to x19.9 (span 8, 4 rounds) to undo one decade
#   fabric_run.sh warmup-auto ["10 0.1" "10 10"]   the whole warm-up test, spoken (scripts/hw/warmup_auto.py):
#                                       BANK_WORKERS=2 uses parallel fitting (start MPS first; default 1)
#                                       run it and walk to the sheet; each run: twin restarted distorted, 15 s
#                                       to reach the sheet, hands checked, commands on, deadman prompt, warm-up,
#                                       fit, saved and reviewed. Ctrl+C: commands off, twin stopped and saved
#   fabric_run.sh warmup [--shadow]     warm-up calibration (scripts/hw/warmup.py): refuses unless commands are on,
#                                       both bridges armed and the deadman held; robots step 2 and 4 cm toward
#                                       the hands and back (21 s); waits for search convergence, then prints the fit
#   fabric_run.sh disable               twin commands off + both bridges disarmed
#   fabric_run.sh stop-twin             end the compute launch and every node it started (writes the recordings)
#   fabric_run.sh save <run_dir>        large recordings to /home/taha/fabric_hw_data, camera logs from the hosts
#   fabric_run.sh sam-shadow [seconds] [max_age]  SAM 2.1 shadow trial (scripts/hw/sam_shadow_trial.sh): SAM masks from all
#                                       three cameras into a shadow twin + estimator, commands never published
#   fabric_run.sh preflight             what twin, go and warmup-twin run first (user 2026-12-08): every stream the run
#                                       uses or records, clocks, perception's remaining time; restarts what is down
#                                       (restart <robot>, nuc/tablet session, perception, bridges, clocks --fix), measures
#                                       again; still down = no run (scripts/hw/preflight.py)
#   fabric_run.sh run-check <run>...    was the run done properly: PASS/FAIL with reasons (scripts/hw/run_check.py; go
#                                       runs it at the end and says the verdict)
#   fabric_run.sh check                 read-only readiness: arms vs grasp and box, fingers, guards (state, joint
#                                       cap), bridges (state, force/box stop), perception output, camera frame age
#   fabric_run.sh clocks [--fix]        each host's clock against the laptop (target 5 ms, tablet 10); --fix restarts
#                                       systemd-timesyncd on a host over the target so it syncs to the laptop again
#                                       (a host that booted without the lab link falls back to campus NTP, 2026-11-21)
#   fabric_run.sh deadman-watch [seconds]   read-only: print every change of /tablet_gui/deadman and e-stop and their
#                                       rate (check the toggle deadman: press once -> ON stays, press again -> OFF)
#   fabric_run.sh prediction-eval <run> [...] [--horizons 0.1 0.33 1] [--config twin.yaml --tag name]   E2, offline, GPU:
#                                       the twin's free-run prediction from its recorded state vs raw depth, with the
#                                       hold and live baselines (scripts/hw/prediction_eval.py -> <run>/prediction_eval.json)
#   fabric_run.sh estimator-withheld <run> --withhold blue|overhead [--window a:b] [--stride n]   E6, offline, GPU: the
#                                       estimator replayed without one camera, scored on that camera's depth, against
#                                       the same replay with all cameras (scripts/hw/estimator_withheld.py)
#   fabric_run.sh results [--since YYYY-MM-DD]   every audited run in one table for the paper
#   fabric_run.sh paper verify|reaudit|catalog|a1..a9|shadow|closed [options]   RA-L analyses (docs/fabric-analysis-procedure.md):
#                                       experiments/hardware/analysis/, outputs in experiments/hardware/results/paper/
#                                       (experiments/hardware/results/runs.csv; scripts/hw/results_table.py)
#   fabric_run.sh rerun r1|r2|r2d|r3|r6 <step>    simulation re-runs (procedure §9): experiments/sim_eval/rerun/,
#                                       results in experiments/sim_eval/results_rerun/ (needs the ExtermeLinux disk)
#   fabric_run.sh ft poses <robot>      wrist F/T calibration poses about the grasp pose (+ held-out set), checked for
#                                       excitation with the URDF (scripts/hw/ft_poses.py -> experiments/hardware/cell)
#   fabric_run.sh ft calibrate <robot>  restarts that robot's session in setup_mode (no velocity guard; sheet OFF, camera
#                                       and cables as in the runs), moves through the poses, fits mass/COM/biases; result
#                                       in experiments/hardware/sessions/<today>_ft/ (force_torque_calibration)
#   fabric_run.sh ft apply <robot> <yaml>   make it the robot's compensation (src/oarbot_launch/config/oarbot_<robot>_ft.yaml);
#                                       then commit, push and deploy-helpers (Blue's sensor is read on Silver's laptop)
#   fabric_run.sh ft validate <robot> rest|load|drift|motion [--masses ...] [--minutes N]   H5/H6 checks on the helper
#                                       (scripts/hw/ft_validate.py); rest/motion need setup_mode; result saved as above
#   fabric_run.sh ft session <robot> setup|normal   setup_mode session (Kinova position actions: calibrate, validate
#                                       rest/motion) or back to the normal session
#   fabric_run.sh pull-apply <pull run> [solver]   the force-identified stretch (paper pull <run> --replay) for TWIN=force
#                                       -> experiments/hardware/cell/stretch_force.yaml
#   fabric_run.sh material set <name> <mass_g> [bend_Nm] | show | restore <dir> | bend <mass_g> <l_cm>...   another sheet
#                                       (same size; bend: Peirce cantilever G from overhang readings):
#                                       mass and bending into twin.yaml/estimator.yaml, backup; SHEET= in condition.txt
#   fabric_run.sh replay-check <run> [out]   offline: the laptop's live nodes on a recorded run's inputs (domain 44,
#                                       localhost only, no commands); PASS/FAIL per check (scripts/hw/replay_check.py)
#   Run conditions added 2026-12-06 (docs/fabric_hardware2_prep.md): TWIN=force (stretch_force.yaml); FORCE=on
#     FORCE_LIMIT_N=<N> (CBF tension + strain rows; TWIN=fitted or force); NUDGE=gated|gated_k25|legacy|off;
#     no FT option: the wrist F/T is recorded in every bag and used in no run (user, 2026-12-08: noisy, spikes, not trusted);
#     STRAIN=on|off (CBF strain rows, needs FORCE=on; STRAIN_LIMIT default 0.07 from data); FORCE=on rows are at the robot grips only;
#     PROFILE=pull with warmup-twin (pull staircase; PULL_STEPS, PULL_ABORT_N). paper force|mismatch|pull|nudge: hw2 analyses
#   fabric_run.sh bases [seconds]       read-only: each Dingo base from its roof marker (overhead camera, on the NUC)
#                                       against calibration.yaml; OK/WARN/FAIL by the grip shift it causes
#                                       (scripts/hw/base_check.py; also cell_up.sh step 7)
#   fabric_run.sh bases-b1 <blue|silver> [--odom-only]   B1 (procedure I): roof marker + odometry, the operator drives
#                                       the base ~30 cm (teleop) and back; odometry vs marker per leg, pass within 1 cm, 1 deg
#   fabric_run.sh bases-apply <bases json> [robot ...]   a `bases` measurement into calibration.yaml (scripts/hw/base_apply.py)
#   fabric_run.sh start-pose-solve [--write]   the start pose in Kinova Home's arm configuration for the bases in
#                                       calibration.yaml: grasp.yaml + warmup_grasp.yaml (scripts/hw/start_pose_solve.py)
#   fabric_run.sh bases-goto plan|go [--layout NAME] [robot=x,y,yaw_deg ...] [--margin M] [--vmax V] [--tol M,DEG]
#                                       drive the Dingo bases to goal poses (world frame) on OMPL-planned, collision-
#                                       free paths over an overhead-depth map, one robot at a time; the tablet's toggle
#                                       deadman starts, stops and resumes. plan: map and preview only. The tablet runs
#                                       its deadman publisher alone meanwhile (GUI restored after). Named goals in
#                                       experiments/hardware/cell/base_layouts.yaml (scripts/hw/base_goto.py)
#   fabric_run.sh review <run_dir>      after a run: per arm, commanded vs delivered speed, box faces, where it
#                                       stopped; the twin's faults while enabled (scripts/hw/run_review.py)
#   fabric_run.sh audit <run_dir>       offline: twin and estimator against raw depth, and the real sheet's clearance
#                                       to the obstacle from depth vs the twin's (scripts/hw/twin_audit.py -> audit.json)
#   fabric_run.sh identify <run_dir> [options]   offline, GPU: which twin parameters a recording informs
#                                       (--mode sensitivity) and their fit by ES-MDA over parallel worlds (--mode fit),
#                                       or a residual check (--mode evaluate); see scripts/hw/identify_replay.py --help
#   fabric_run.sh grip-search <run_dir> --out <dir> [options]   offline, GPU: each corner's grip point (pinch
#                                       offset from TF/glove and inset from the sheet corner) fitted on its own to raw
#                                       depth with the strip-measured material (scripts/hw/grip_point_search.py)
#   fabric_run.sh grip-fit <run_dir> [--validate <run>:still ...] [grip-search options]   offline, GPU, minutes: static
#                                       fit of the four grip points (down/in/side) on the person's still hold before
#                                       the warm-up motion, 40 x 40 mesh, keep-moving search; result in <run>/grip_fit
#                                       (apply with grip-apply). Refuses while a twin runs (memory; 2026-11-21 OOM)
#   fabric_run.sh static-fit <run_dir> [<run_dir> ...] [options]   offline, GPU, ~minutes: grip points (corner-weighted)
#                                       then stretch on each run's still hold, Levenberg-Marquardt with a parallel
#                                       Jacobian (scripts/hw/static_fit.py); stretch should agree across runs
#   SAM=off with twin/go/warmup-twin: no SAM segmentation (pair with NUDGE=off for a twin from the grips only)
#   fabric_run.sh fingers <robot> close|open   driver finger action (bypasses the guard/deadman; corner in first)
#   fabric_run.sh fit-revert <run_dir>  undo that run's fit-apply (cell files from <run>/fit_apply/cell_before)
#   fabric_run.sh fit-apply <run_dir>   after a warm-up: static-fit at the twin's own mesh and solver (grips and stretch on
#                                       the still hold, bending on the hand cues), then grip offsets into the cell
#                                       (grip-apply --write, added to the recorded ones), the stretch scale into twin.yaml
#                                       (refused outside x0.3-x3), bending only if identified; cell files backed up first
#   fabric_run.sh grip-check <warmup_run>   after fit-apply, offline, ~1 min: recorded vs fitted grip points (and hands or
#                                       robots alone) on the still hold and on the hand-cue motion the grip fit did not use
#   fabric_run.sh grip-apply <result.json> --bag <bag_dir> [--write]   write those grip points into the cell config:
#                                       fabric_grip transforms, hand offsets, twin grip insets (scripts/hw/grip_point_apply.py)
#   fabric_run.sh warmup-calibrate <warmup_run> --grips <result.json> --out <dir> [--validate run:window ...]
#                                       offline, GPU: from a warm-up, detect the required mesh, bending and shear, then
#                                       test resolution, grip points, bending and shear alone and in every combination
#                                       on held-out runs (scripts/hw/warmup_calibrate.py)
#   fabric_run.sh warmup-design --out <dir> [--candidates name ...] [--anchors live:<run>:<a>:<b>]
#                                       offline, GPU: simulate candidate warm-up motions and report which can tell
#                                       shear, bending and stretch apart from grip-point errors (scripts/hw/warmup_design.py)
#   fabric_run.sh twin-timing [mesh:substeps:iterations ...]   GPU ms per twin frame at candidate numerics
#                                       (run alone on the GPU; scripts/hw/twin_timing.py)
#   fabric_run.sh mps start|stop|restart|status   CUDA MPS daemon so parallel GPU workers (online bank, grip-search,
#                                       warmup-calibrate, twin-compare) share the GPU; restart it after killing a run
#                                       (its server is left unusable: "Failed to acquire primary context")
#   fabric_run.sh twin-compare --windows run:a:b ... --configs name:mesh:k=v,... --out x.json   named twin
#                                       configurations scored on recorded windows (scripts/hw/twin_compare.py)
#   fabric_run.sh build-laptop          rebuild the laptop's fabric packages with ~/venvs/fabric_ros (Newton,
#                                       Warp); plain colcon gives the twin /usr/bin/python3 and it dies at start
#   fabric_run.sh deploy-helpers        both helpers to the fork's branch head: sessions stopped (arms hold
#                                       their pose), rebuilt, started again with scripts/hw/cell_up.sh;
#                                       then perception and bridges must be started again
# The arms move only while the tablet deadman is held with Fabric Follow (CBF) on for that robot; the person
# holding the sheet cannot hold it, so a second person does. Procedure and evidence:
# experiments/hardware/sessions/2026-11-18_s5_closed_loop/README.md.
# The whole script is one block, so bash reads all of it before running any: editing this file while a run
# from it is still going (2026-11-19 16:13: a go then executed part of deploy-helpers) cannot change that run.
{
set -uo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd -- "$here/../.." && pwd)"
cd "$repo"
if [ "${1:-}" != obstacle ] && [ "${1:-}" != audit ] && [ "${1:-}" != identify ] && [ "${1:-}" != grip-search ] && [ "${1:-}" != grip-apply ] && [ "${1:-}" != warmup-calibrate ] && [ "${1:-}" != warmup-design ] && [ "${1:-}" != twin-timing ] && [ "${1:-}" != twin-compare ] && [ "${1:-}" != bank-replay ] && [ "${1:-}" != mps ]; then
    # shellcheck source=lab_ssh.sh
    source "$here/lab_ssh.sh"; lab_ssh_setup
fi
declare -A HOST=([nuc]=nuc@192.168.1.90 [blue]=oarbot_blue@192.168.1.71 [silver]=oarbot_silver@192.168.1.110)
declare -A CAMERA=([nuc]=overhead [blue]=blue_wrist [silver]=silver_wrist)
state="${XDG_RUNTIME_DIR:-/tmp}/fabric_lab"; mkdir -p "$state"
ros_env() {
    set +u  # the ROS setup scripts read unset variables
    # shellcheck disable=SC1091
    source "$here/laptop_env.sh" >/dev/null 2>&1
    export QT_QPA_PLATFORM=xcb WARP_CACHE_PATH=/tmp/oarbots-fabric-audit-gpu DISPLAY="${DISPLAY:-:0}"
    export PYTHONPATH="$repo/src/fabric_state_estimator:$repo/src/human_hand_tracking:$repo/src/fabric_sim_cell:${PYTHONPATH:-}"
}
export CUDA_MPS_PIPE_DIRECTORY="${CUDA_MPS_PIPE_DIRECTORY:-$HOME/.cache/mps/pipe}" CUDA_MPS_LOG_DIRECTORY="${CUDA_MPS_LOG_DIRECTORY:-$HOME/.cache/mps/log}"
offline_env() {  # offline analysis: no lab network or session domain needed; the fabric venv has Newton and Warp
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash; source "$repo/../../install/setup.bash" 2>/dev/null
    export WARP_CACHE_PATH=/tmp/oarbots-fabric-audit-gpu
    export PYTHONPATH="$repo/src/fabric_twin:$repo/src/fabric_state_estimator:$repo/src/human_hand_tracking:${PYTHONPATH:-}"
}
fenced() {  # offline GPU jobs in a memory-capped scope: an overrun kills only the job, never the desktop/VS Code/twin
    local avail_kb; avail_kb="$(awk '/MemAvailable/ {print $2}' /proc/meminfo)"
    local cap_gb=$(( avail_kb / 1048576 - 4 )); [ "$cap_gb" -lt 4 ] && cap_gb=4
    echo "memory fence: this job may use at most ${cap_gb} GB (available minus 4 GB)" >&2
    systemd-run --user --scope -q -p MemoryMax="${cap_gb}G" -p MemorySwapMax=0 "$@"
}
pub_bool() { timeout 15 ros2 topic pub --once "$1" std_msgs/msg/Bool "{data: $2}" >/dev/null 2>&1; }
twin_pids() { pgrep -f "ros2 launch .*compute.launch.py"; }

stop_twin() {
        launch="$(twin_pids | head -1)"
        [ -z "$launch" ] && { echo "no compute launch running"; return 0; }
        kids="$(pgrep -P "$launch" | tr '\n' ' ')"
        kill -INT "$launch"; sleep 10
        for p in $kids; do kill -0 "$p" 2>/dev/null && kill -INT "$p"; done; sleep 8
        for p in $launch $kids; do kill -0 "$p" 2>/dev/null && kill -TERM "$p"; done; sleep 2
        [ -n "$(twin_pids)" ] && echo "still running: $(twin_pids | tr '\n' ' ')" || echo "compute launch stopped; recordings in $(cat "$state/last_run" 2>/dev/null)"
}
save_run() {
        local run="${1:?save <run_dir>}" name data; name="$(basename "$(dirname "$run")")_$(basename "$run")"
        data="/home/taha/fabric_hw_data/$name"; mkdir -p "$data/cameras"
        for f in "$run"/*.npz; do [ -e "$f" ] && mv "$f" "$data/"; done
        if [ -d "$run/bag" ]; then if [ -e "$data/bag" ]; then echo "bag already saved in $data/bag" >&2; else mv "$run/bag" "$data/bag"; fi; fi
        # Camera perception logs (3-9 MB each) go with the large files, not into git (2026-11-21, .gitignore).
        for m in nuc blue silver; do
            "$LAB_SSH" "${HOST[$m]}" 'cd /dev/shm && tar -czf - run_* 2>/dev/null' > "$data/cameras/${m}_perception_logs.tar.gz"
        done
        (cd "$data" && find . -type f ! -name MANIFEST.sha256 -exec sha256sum {} + > MANIFEST.sha256 2>/dev/null)
        [ -e "$run/twin.cbf.jsonl" ] && gzip -9 -f "$run/twin.cbf.jsonl"
        cp "$data/MANIFEST.sha256" "$run/large_files.sha256" 2>/dev/null
        echo "Large files and camera logs: $data (checksums also in $run/large_files.sha256)"
        # Every saved run is audited against the cameras (paper: the measured clearance, not the twin's; 2026-11-21).
        ( offline_env; ~/venvs/fabric_ros/bin/python "$here/twin_audit.py" "$run" > "$run/audit.log" 2>&1 ) \
            && echo "Audit: $run/audit.json" || echo "Audit failed: $run/audit.log" >&2
}

# After every run (go, twin, warmup-twin; user 2026-12-08): both arms back to the run's start pose WITHOUT the deadman
# (deadman off, a press stops it), one at a time, the shortest way (user 2026-12-08: no cable-turn tracking).
# NO_RETURN=1 leaves the arms where they are.
return_to_pose() {
        local run="$1" pose="$2"
        [ "${NO_RETURN:-0}" = 1 ] && { echo "NO_RETURN=1: arms left where they are"; return 0; }
        spd-say -r -10 "Arms going back to the start pose. Deadman off; press it to stop." >/dev/null 2>&1
        "$here/start_pose.sh" --pose "$pose" --no-deadman || echo "Return to the start pose did not finish: fabric_run.sh start-pose" >&2
}

# Before every run (twin, go, warmup-twin; user 2026-12-08): everything the run uses or records must be up. Each
# stream is measured (scripts/hw/preflight.py, plus clocks and perception's remaining time); whatever is down is
# restarted with its own subcommand, then everything is measured again. Still down: the run does not start.
preflight() {
        local out="$state/preflight.txt" fixes fix robots=() again=0 until probe_rc clock_pass
        echo "== Preflight: is everything the run needs up? (scripts/hw/preflight.py)"
        for clock_pass in 1 2; do
            if timeout 45 python3 "$here/clock_offsets.py" oarbot_blue@192.168.1.71 oarbot_silver@192.168.1.110 nuc@192.168.1.90 tablet@192.168.1.99 2>/dev/null |
            awk '$3 == "ms" {a = $2 < 0 ? -$2 : $2; l = ($1 ~ /^tablet/) ? 10 : 5; if (a > l) bad = bad " " $1 " " $2 " ms"}
                 $3 != "ms" {bad = bad " " $1 " no offset"} END {if (NR != 4) bad = bad " missing host offsets";
                 if (bad) {print "  DOWN  clocks:" bad; exit 1} print "  OK    clocks (under 5 ms, tablet 10)"}'; then break; fi
            if [ "$clock_pass" = 2 ]; then echo "== Preflight FAILED: clocks still unverified after repair" >&2; return 1; fi
            echo "  fixing: clocks --fix"; bash "$0" clocks --fix 2>&1 | sed -n '/^after:/,$p' | sed 's/^/    /'
        done
        for pass in 1 2; do
            probe_rc=0
            ( ros_env; timeout 90 python3 "$here/preflight.py" ) > "$out" 2>&1 || probe_rc=$?
            grep -v -e '^FIX ' -e '^  OK  ' "$out" ; echo "  ($(grep -c '^  OK  ' "$out") streams OK)"
            # A crash or timeout does not produce FIX lines. It must never count as a successful probe.
            if [ "$probe_rc" -ne 0 ] && ! grep -q '^FIX ' "$out"; then
                echo "== Preflight FAILED: stream check exited $probe_rc without a repair report ($out)" >&2
                return 1
            fi
            until="$(cat "$state/perception_until" 2>/dev/null || echo 0)"
            if [ "$until" -lt $(( $(date +%s) + 1200 )) ] && ! grep -q '^FIX perception' "$out"; then
                echo "  DOWN  perception ends within 20 min (or its end is unknown): restarted for 1 h"; echo 'FIX perception' >> "$out"; fi
            fixes="$(sed -n 's/^FIX //p' "$out")"
            [ -z "$fixes" ] && { echo "== Preflight OK"; return 0; }
            [ "$pass" = 2 ] && break
            robots=(); while read -r fix; do case "$fix" in "restart blue") robots+=(blue) ;; "restart silver") robots+=(silver) ;; esac; done <<< "$fixes"
            if [ ${#robots[@]} -gt 0 ]; then
                if [[ " ${robots[*]} " == *" silver "* ]]; then
                    echo "  !! Silver's session restarts: its fingers OPEN. Put the corner back; the first deadman press closes them."
                    spd-say -r -10 "Silver restarts. Its fingers open. Put the corner back." >/dev/null 2>&1; fi
                target=both; [ ${#robots[@]} = 1 ] && target="${robots[0]}"
                echo "  fixing: restart $target (session, perception, bridges)"; bash "$0" restart "$target" 2>&1 | sed 's/^/    /'
                fixes="$(grep -v -e '^restart' -e '^perception$' -e '^bridges$' <<< "$fixes")"
            fi
            while read -r fix <&3; do   # fd 3: ssh and the subcommands below read stdin
                case "$fix" in
                    "session nuc"|"session tablet")
                        m="${fix#session }"; echo "  fixing: $m session (stop, start)"
                        [ "$m" = tablet ] && echo "    (close the stock tablet GUI if it is open: only one program can hold the deadman Arduino)"
                        timeout 120 scripts/hw/lab.sh session "$m" stop 2>&1 | grep -v QSocket | tail -1 | sed 's/^/    /'
                        timeout 180 scripts/hw/lab.sh session "$m" start 2>&1 | grep -v QSocket | tail -1 | sed 's/^/    /'
                        if [ "$m" = nuc ]; then sleep 20; echo "  fixing: perception (after the camera)"; bash "$0" perception 2>&1 | sed 's/^/    /'; fi ;;
                    perception) echo "  fixing: perception on all three cameras"; bash "$0" perception 2>&1 | sed 's/^/    /' ;;
                    bridges) echo "  fixing: bridges start"; bash "$0" bridges start 2>&1 | sed 's/^/    /' ;;
                    "") ;;
                    *) echo "  no fix known for: $fix" ;;
                esac
            done 3<<< "$fixes"
            echo "  measuring again in 15 s (discovery of restarted nodes)"; sleep 15
        done
        echo "== Preflight FAILED, the run does not start. Still down:" >&2
        sed -n 's/^FIX /  needs: /p' "$out" >&2; grep '^  DOWN' "$out" >&2
        spd-say -r -10 "Preflight failed. Look at the terminal." >/dev/null 2>&1
        return 1
}

cmd="${1:-}"; shift || true
case "$cmd" in
    recentre) "$here/start_pose.sh" --force ;;   # both arms to grasp.yaml now, whatever their offset
    start-pose) "$here/start_pose.sh" "$@" ;;
    warmup-start) "$here/start_pose.sh" --pose "$repo/experiments/hardware/cell/warmup_grasp.yaml" "$@" ;;
    sam-shadow)  exec "$here/sam_shadow_trial.sh" "$@" ;;   # SAM shadow trial on sheet B, no commands (see that script)
    stop-go)     # end a running `go` from another terminal: same as Ctrl+C there (commands off, bridges disarmed,
                 # then that go stops the twin, saves and reviews the run)
        pkill -INT -f "scripts/hw/auto_start.py" && echo "go is ending: commands off; the twin stops and the run is saved" || echo "no go running" ;;
    arm-to)      # one arm, deadman-supervised; bridges stopped for the move (they share the joint input), then restarted
        r="${1:?arm-to <blue|silver> <home|grasp|six joints> [--retreat]}"; shift
        [ "$r" = blue ] || [ "$r" = silver ] || { echo "arm-to: robot is blue or silver" >&2; exit 2; }
        retreat=(); target=(); for a in "$@"; do [ "$a" = --retreat ] && retreat=(--retreat) || target+=("$a"); done
        [ ${#target[@]} -gt 0 ] || { echo "arm-to: give home, grasp or six joint angles" >&2; exit 2; }
        for b in blue silver; do scripts/hw/lab.sh session "$b" exec systemctl --user stop fabric-bridge >/dev/null 2>&1; done
        echo "  $r driver: $(timeout 40 scripts/hw/lab.sh session "$r" exec ros2 service call "/oarbot_$r/kinova/j2n6s300_driver/in/start" kinova_msgs/srv/Start 2>&1 | sed -n "s/.*start_result='\([^']*\)'.*/\1/p")"
        pre="$(scripts/hw/lab.sh session "$r" exec python3 fabric_ws/scripts/hw/grasp_joints.py --robot "$r" --to "${target[@]}" "${retreat[@]}" --check-only 2>&1 | grep -E 'Preflight|ABORT')"
        echo "  $r preflight: $pre"
        rc=1
        if grep -q 'Preflight passed' <<< "$pre" && ! grep -q ABORT <<< "$pre"; then
            spd-say -r -10 "Moving ${r^} only. Press the deadman once to start. Press again to stop." >/dev/null 2>&1
            scripts/hw/lab.sh session "$r" exec python3 fabric_ws/scripts/hw/grasp_joints.py --robot "$r" --to "${target[@]}" "${retreat[@]}" --wait 600 |
                while IFS= read -r line; do echo "  $line"; [[ "$line" == Arrived* ]] && spd-say -r -10 "${r^} arrived. Press the deadman once to end." >/dev/null 2>&1; done
            rc=${PIPESTATUS[0]}
        else spd-say -r -10 "${r^} failed its check" >/dev/null 2>&1; fi
        for b in blue silver; do scripts/hw/lab.sh session "$b" start-cell-bridge "/home/oarbot_$b/fabric_ws/experiments/hardware/cell" 2>&1 | tail -1 | sed "s/^/  $b: /"; done
        exit $rc ;;
    arm-start)   # clear the Kinova driver's silent "Velocity stream timed out: API stopped" latch on both arms
        for r in blue silver; do echo "$r: $(timeout 40 scripts/hw/lab.sh session "$r" exec ros2 service call "/oarbot_$r/kinova/j2n6s300_driver/in/start" kinova_msgs/srv/Start 2>&1 | grep -o "start_result='[^']*'")"; done ;;
    perception)
        seconds="${1:-3600}"; tag="$(date +%Y%m%d_%H%M%S)"
        trial="$repo/experiments/hardware/sessions/2026-11-18_stationary_camera_trial"
        # Keep all hosts on the compute laptop's cell profile even when their installed
        # packages were deployed at different commits. Stage everything before stopping
        # any existing perception process.
        for m in nuc blue silver; do
            out="/dev/shm/run_${CAMERA[$m]}_$tag"
            if ! tar -cf - -C "$repo/experiments/hardware/cell" calibration.yaml perception_workspace.yaml \
                    "perception_${CAMERA[$m]}.yaml" -C "$trial" measure_live.py \
                    -C "$here" live_perception.sh glove_record.py |
                    "$LAB_SSH" "${HOST[$m]}" "mkdir -p '$out/config' && tar -xf - -C '$out/config'"; then
                echo "$m: could not stage perception config" >&2
                exit 1
            fi
        done
        for m in nuc blue silver; do
            "$LAB_SSH" "${HOST[$m]}" 'pkill -INT -f "measure_live[.]py"; true' || exit 1
            out="/dev/shm/run_${CAMERA[$m]}_$tag"
            nohup scripts/hw/lab.sh session "$m" exec bash "$out/config/live_perception.sh" \
                "${CAMERA[$m]}" "$seconds" "$out" "$out/config" > "$state/perception_$m.log" 2>&1 &
        done
        for m in nuc blue silver; do
            out="/dev/shm/run_${CAMERA[$m]}_$tag"
            if "$LAB_SSH" "${HOST[$m]}" "for i in \$(seq 1 15); do
                    if test -s '$out/observations.jsonl' && test -s '$out/gloves.jsonl'; then exit 0; fi
                    sleep 2
                done; exit 1"; then
                echo "$m perception publishing"
            else
                tail -12 "$state/perception_$m.log" >&2
                echo "$m perception has no output in $out" >&2
                exit 1
            fi
        done
        echo $(( $(date +%s) + seconds )) > "$state/perception_until"
        echo "Logs on each host in /dev/shm/run_<camera>_$tag (fabric_run.sh save copies them)" ;;
    ft-rate)  # read only: raw and calibrated wrist F/T rates on both robots (recorded in every run)
        ( ros_env; for r in blue silver; do for kind in raw calibrated; do
              rate="$(timeout 8 ros2 topic hz -w 50 "/oarbot_$r/force_torque_$kind" 2>/dev/null | grep -m1 'average rate' || true)"
              echo "$r F/T $kind: ${rate:-NO DATA}"
          done; done ) ;;
    restart)  # after a camera or F/T cable drop: restart <blue|silver|both> (default both). Each robot's session
              # (camera driver, arm, guard; Silver's also runs both F/T sensors), then perception on all three cameras,
              # the bridges, and a check. Silver's driver opens its fingers once at session start (hosts/silver.args).
        case "${1:-both}" in blue|silver) robots=("$1") ;; both) robots=(blue silver) ;;
            *) echo "restart <blue|silver|both>" >&2; exit 2 ;; esac
        for r in "${robots[@]}"; do
            timeout 120 scripts/hw/lab.sh session "$r" stop 2>&1 | grep -v QSocket | tail -1
            timeout 180 scripts/hw/lab.sh session "$r" start 2>&1 | grep -v QSocket | tail -2
        done
        echo "waiting 20 s for the drivers ..."; sleep 20
        bash "$0" perception 2>&1 | grep -E "publishing|no output|Logs on|could not"
        bash "$0" bridges start 2>&1 | grep -v "already running"
        ( ros_env; for r in blue silver; do
              rate="$(timeout 8 ros2 topic hz -w 50 "/oarbot_$r/force_torque_raw" 2>/dev/null | grep -m1 'average rate' || true)"
              echo "$r F/T: ${rate:-NO DATA}"
          done )
        bash "$0" check 2>&1 | grep -E "^==|arm:|guard:|run_|image" ;;
    perception-stop)
        for m in nuc blue silver; do "$LAB_SSH" "${HOST[$m]}" 'pkill -INT -f "measure_live[.]py"; true'; done; echo stopped ;;
    bridges)
        case "${1:-}" in
            start) for r in blue silver; do scripts/hw/lab.sh session "$r" start-cell-bridge "/home/oarbot_$r/fabric_ws/experiments/hardware/cell" 2>&1 | tail -1; done ;;
            stop) for r in blue silver; do scripts/hw/lab.sh session "$r" exec systemctl --user stop fabric-bridge && echo "$r bridge stopped"; done ;;
            *) echo "bridges start|stop"; exit 2 ;;
        esac ;;
    twin|go|warmup-twin)
        # Run condition checked first, before anything is stopped, moved or created (2026-11-21: a refused condition had
        # already run the start pose and restarted the bridges).
        twin_variant="${TWIN:-fitted}"; cbf_mode="${CBF:-on}"; guard_mode="${GUARD:-on}"; force_mode="${FORCE:-off}"
        profile="${PROFILE:-excite}"; nudge_mode="${NUDGE:-gated}"
        # NUDGE (2026-12-06): gated (default: the cell's twin.yaml, middle only) | gated_k25 (same gating, legacy-strength
        # gain 25/10) | legacy (the November nudger, whole sheet, as run 2026-11-19..22) | off (no correction)
        case "$nudge_mode" in gated|gated_k25|legacy|off) ;; *) echo "NUDGE must be gated, gated_k25, legacy or off, not $nudge_mode" >&2; exit 1 ;; esac
        case "$twin_variant" in fitted|nominal|old|force) ;; *) echo "TWIN must be fitted, nominal, old or force, not $twin_variant" >&2; exit 1 ;; esac
        case "$force_mode" in on|off) ;; *) echo "FORCE must be on or off, not $force_mode" >&2; exit 1 ;; esac
        case "$profile" in excite|pull) ;; *) echo "PROFILE must be excite or pull, not $profile" >&2; exit 1 ;; esac
        # FORCE=on uses the chosen twin's calculated load. The 8 Dec carry protocol permits the existing
        # shape fit as the initial model; wrist F/T remains the evaluation reference. TWIN=force optionally
        # replaces stretch with a separately identified, sheet-specific fit.
        stretch_force="$repo/experiments/hardware/cell/stretch_force.yaml"
        if [ "$twin_variant" = force ] && [ ! -f "$stretch_force" ]; then
            echo "TWIN=force needs $stretch_force. Use TWIN=fitted for the current shape fit, or apply a sheet-specific force fit." >&2; exit 1; fi
        if [ "$force_mode" = on ] && { { [ "$twin_variant" != force ] && [ "$twin_variant" != fitted ]; } || [ "$cbf_mode" = off ] || [ "$cmd" = warmup-twin ]; }; then
            echo "FORCE=on needs TWIN=fitted or TWIN=force, CBF=on, and a normal twin/go run" >&2; exit 1; fi
        force_limit="${FORCE_LIMIT_N:-}"
        # The wrist F/T is recorded only, never used in a run (user, 2026-12-08: noisy while moving, spikes, not trusted;
        # both in-the-loop designs of 8 Dec were withdrawn, lab log). condition.txt keeps FT=off for continuity.
        # STRAIN=on|off: the CBF strain rows, default off (8 Dec: infeasible on every update at the 2 % limit).
        if [ -n "${FT:-}" ] && [ "$FT" != off ]; then echo "FT=$FT: removed. The wrist F/T is recorded in the bag and used in no run." >&2; exit 1; fi
        ft_mode=off
        strain_mode="${STRAIN:-off}"
        case "$strain_mode" in on|off) ;; *) echo "STRAIN must be on or off, not $strain_mode" >&2; exit 1 ;; esac
        # STRAIN=on (8 Dec, from data): strain rows at the robot grips only, weft/warp limit STRAIN_LIMIT (default 0.07 =
        # p95 of the CBF's own strain measure at the robot grips in normal carries, 6 and 10 cm bands, 5 runs; the camera
        # estimate gives p95 5.6-7.4 %; experiments/hardware/analysis/strain_limit.py). Shear 0.2 (twin p99 0.02).
        strain_limit="${STRAIN_LIMIT:-0.07}"
        if [ "$strain_mode" = on ] && [ "$force_mode" != on ]; then
            echo "STRAIN=on needs FORCE=on (strain rows go in the force configuration; compare with FORCE=on STRAIN=off)" >&2; exit 1; fi
        export FABRIC_STRAIN_MODE="$strain_mode" FABRIC_STRAIN_LIMIT="$strain_limit"
        if [ "$force_mode" = on ] && ! python3 -c 'import math, sys; values = [float(v) for v in sys.argv[1].split()]; sys.exit(0 if len(values) in (1, 2) and all(math.isfinite(v) and v > 0 for v in values) else 1)' "$force_limit" 2>/dev/null; then
            echo "FORCE=on needs FORCE_LIMIT_N as one positive number or two positive numbers "Blue Silver" (newtons), chosen from the measured capacities" >&2; exit 1; fi
        case "$cbf_mode" in on|off) ;; *) echo "CBF must be on or off, not $cbf_mode" >&2; exit 1 ;; esac
        case "$guard_mode" in on|off) ;; *) echo "GUARD must be on or off, not $guard_mode" >&2; exit 1 ;; esac
        if [ "$guard_mode" = off ] && [ "$cbf_mode" = off ]; then echo "GUARD=off with CBF=off is refused: nothing would limit the motion but the deadman" >&2; exit 1; fi
        if [ "$cmd" = warmup-twin ]; then
            # The warm-up session: parameter bank on, deliberately wrong starting material, and an empty work area
            # (no real obstacle model; the virtual collider 50 m below the cell, as in the 2026-11-20 07:53 session)
            # so the CBF does not reshape the warm-up motion. Needs the area under the sheet clear.
            if [ "$profile" = pull ]; then MATERIAL="${MATERIAL:-1 1}"; NOMINAL=1; fi   # the force test runs on the cell's material
            if [ -z "${MATERIAL:-}" ] || { [ "$MATERIAL" = "1 1" ] && [ "${NOMINAL:-0}" != 1 ]; }; then
                echo "warmup-twin needs a distorted start: MATERIAL=\"10 0.1\" (then \"10 10\"); NOMINAL=1 MATERIAL=\"1 1\" on purpose" >&2
                exit 1; fi
            BANK=true
        fi
        if [ "$cmd" = go ] && [ -n "$(twin_pids)" ]; then
            echo "Stopping the compute launch still running from before (its recordings are written first)"; stop_twin; fi
        if [ -n "$(twin_pids)" ]; then echo "A compute launch is already running (pid $(twin_pids | tr '\n' ' ')): fabric_run.sh stop-twin first" >&2; exit 1; fi
        launcher="$repo/../../install/fabric_twin/lib/fabric_twin/twin"
        if ! head -1 "$launcher" | grep -q venvs/fabric_ros; then
            echo "The twin's launcher does not use ~/venvs/fabric_ros (it would die: no warp). Run: fabric_run.sh build-laptop" >&2; exit 1; fi
        preflight || exit 1
        if [ "$cmd" = go ] && [ "${NO_START_POSE:-0}" != 1 ]; then
            "$here/start_pose.sh" || { echo "Not at the start pose: fix it or rerun (NO_START_POSE=1 skips this)" >&2; exit 1; }
            for r in blue silver; do scripts/hw/lab.sh session "$r" start-cell-bridge "/home/oarbot_$r/fabric_ws/experiments/hardware/cell" >/dev/null 2>&1; done
        fi
        if [ "$cmd" = warmup-twin ]; then
            "$here/start_pose.sh" --pose "$repo/experiments/hardware/cell/warmup_grasp.yaml" --check || {
                echo "Warm-up requires its narrower start pose: fabric_run.sh warmup-start" >&2; exit 1; }
        fi
        prefix=live; [ "$cmd" = warmup-twin ] && prefix="warmup_$(echo "${MATERIAL:-1 1}" | tr ' ' '_')"
        [ "$cmd" = warmup-twin ] && [ "$profile" = pull ] && prefix=pull
        run="${1:-$repo/experiments/hardware/sessions/$(date +%F)_fabric_run/${prefix}_$(date +%H%M%S)}"
        mkdir -p "$run"; echo "$run" > "$state/last_run"
        git rev-parse HEAD > "$run/commit.txt"
        # Uncommitted code ran too (2026-12-08): both repos' heads and working diffs, for replay.
        { git diff HEAD -- src scripts; } > "$run/source.diff" 2>/dev/null
        sim_repo="$repo/../fabric_sim_isaacsim_newton"
        if [ -d "$sim_repo/.git" ]; then git -C "$sim_repo" rev-parse HEAD > "$run/commit_sim.txt"; git -C "$sim_repo" diff HEAD > "$run/source_sim.diff"; fi
        cp experiments/hardware/cell/*.yaml "$run/" 2>/dev/null; mkdir -p "$run/cell"; mv "$run"/*.yaml "$run/cell/"
        cell="$repo/experiments/hardware/cell"
        if [ "$cmd" = warmup-twin ]; then
            cell="$run/cell"; rm -f "$cell/obstacle.yaml"; cp experiments/hardware/cell/fabric_cell.rviz "$cell/"
            python3 - "$cell/twin.yaml" "$profile" "${PULL_STEPS:-0.005 0.01 0.015 0.02 0.03 0.04}" "${PULL_ABORT_N:-5.5 11.1}" <<'PY' || exit 1
import sys, yaml
path, profile, steps = sys.argv[1], sys.argv[2], sys.argv[3]
abort = [float(x) for x in sys.argv[4].split()]
abort = abort[0] if len(abort) == 1 else abort  # one value, or Blue Silver
config = yaml.safe_load(open(path))
config['obstacle'] = dict(config['obstacle'], center=[0.0, 0.0, -50.0], half_extents=[0.1, 0.1, 0.1])
config.setdefault('runtime', {})['warmup_only'] = True
config.setdefault('cbf', {})['enabled'] = False
config.setdefault('stretch_guard', {})['enabled'] = False
note = '# Empty work area for the warm-up: virtual collider 50 m below the cell (fabric_run.sh warmup-twin).\n'
if profile == 'pull':
    # Force test: pull staircase only (robots away from the hands, slowly, long holds), ended on the measured pull.
    # PULL_ABORT_N default "5.5 11.1" (Blue Silver): 80 % of the grip slip force measured 2026-12-07 (Blue ~6.9 N, its
    # gripper unpowered; Silver ~13.9 N; lab log section D; user: 20 % below slip, not half). One value: both robots.
    config['warmup'] = dict(insets_m=[], pull_m=[float(x) for x in steps.split()], pull_abort_n=abort,
                            speed_mps=0.01, hold_sec=4.0, settle_sec=3.0)
    note += f'# PROFILE=pull: pull staircase {steps} m, abort above {abort} N measured pull change (Blue Silver).\n'
open(path, 'w').write(note + yaml.safe_dump(config, sort_keys=False))
PY
            echo "Warm-up profile: $cell (CBF OFF, stretch guard OFF; scripted trajectory only). The area under the sheet must be clear."
            [ "$profile" = pull ] && echo "PULL STAIRCASE: robots step AWAY from the hands (${PULL_STEPS:-0.005 0.01 0.015 0.02 0.03 0.04} m), end above ${PULL_ABORT_N:-5.5 11.1} N (Blue Silver). Person: draw the sheet just taut, then hold still; start with fabric_run.sh warmup --nominal --wait 30"
        elif [ "${NO_OBSTACLE:-0}" = 1 ]; then
            # Baseline run with no obstacle: the detected obstacle is not used and twin.yaml's virtual box goes 50 m
            # below the cell (it would otherwise be a 44 x 44 x 32 cm box at the cell centre). CBF and stretch guard ON.
            cell="$run/cell"; rm -f "$cell/obstacle.yaml"; cp experiments/hardware/cell/fabric_cell.rviz "$cell/"
            python3 - "$cell/twin.yaml" <<'PY' || exit 1
import sys, yaml
path = sys.argv[1]
config = yaml.safe_load(open(path))
config['obstacle'] = dict(config['obstacle'], center=[0.0, 0.0, -50.0], half_extents=[0.1, 0.1, 0.1])
open(path, 'w').write('# No-obstacle baseline: virtual collider 50 m below the cell (NO_OBSTACLE=1 fabric_run.sh).\n'
                      + yaml.safe_dump(config, sort_keys=False))
PY
            echo "No-obstacle run: $cell (no obstacle model; CBF and stretch guard ON). Keep the work area clear."
        fi
        # Run condition (E3, 2026-11-21): TWIN=fitted (default: the cell as fitted) | nominal (same mesh, solver and point
        # grips; nominal stretch, no fitted grip offsets) | old (the 2026-11-20 sheet model: 28 x 28, 8 x 6, 3 cm patches,
        # self-contact, nominal stretch, no grip offsets); CBF=on (default) | off (following only: the nominal formation
        # command goes to the arms unfiltered; clearance still computed and logged; stretch guard on). Only the run's own
        # copy of the cell changes; condition.txt records it.
        # GUARD=on (default) | off (E4, 2026-11-21: the stretch guard disabled, CBF on; refused with CBF=off, where nothing
        # model-based would limit the motion). Deadman (toggle) and workspace box are unchanged; the bridge F/T stop is off (bridge.yaml).
        [ "$cmd" = warmup-twin ] && guard_mode=off   # the warm-up profile already runs without guard and CBF
        if [ "$cmd" != warmup-twin ] && { [ "$twin_variant" != fitted ] || [ "$cbf_mode" = off ] || [ "$guard_mode" = off ] || [ "$force_mode" = on ] || [ "$nudge_mode" != gated ]; }; then
            [ "$cell" = "$run/cell" ] || { cell="$run/cell"; cp experiments/hardware/cell/fabric_cell.rviz "$cell/"; }
            python3 - "$cell" "$twin_variant" "$cbf_mode" "$repo/experiments/hardware/sessions/2026-11-20_grip_calibration/cell_before_apply" "$guard_mode" \
                "$force_mode" "${force_limit:-0}" "$stretch_force" "$repo/src/fabric_twin/config/cbf.json" "$nudge_mode" \
                "$repo/experiments/hardware/sessions/2026-11-22_fabric_run/live_010204/cell/twin.yaml" <<'PY' || exit 1
import json, os, re, shutil, sys
from pathlib import Path
import yaml
cell, variant, cbf, old, guard = Path(sys.argv[1]), sys.argv[2], sys.argv[3], Path(sys.argv[4]), sys.argv[5]
force, stretch_force, cbf_default = sys.argv[6], Path(sys.argv[8]), Path(sys.argv[9])
force_limits = [float(value) for value in sys.argv[7].split()]
nudge, november = sys.argv[10], Path(sys.argv[11])
twin = yaml.safe_load((cell / 'twin.yaml').read_text())
notes = []
if variant == 'nominal':
    twin['sheet']['stretch'] = [30000.0, 30000.0, 6000.0]
    fusion = (cell / 'fusion.yaml').read_text()
    (cell / 'fusion.yaml').write_text(re.sub(r'(world_grip_offset_m: )\[[^\]]*\]', r'\1[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]', fusion))
    cal = (cell / 'calibration.yaml').read_text()
    cal, n = re.subn(r'(child: oarbot_(?:blue|silver)/fabric_grip\n  translation: )\[[^\]]*\]', r'\1[0.0, 0.0, 0.0]', cal)
    if n != 2:
        sys.exit('TWIN=nominal: could not find both fabric_grip transforms in calibration.yaml')
    (cell / 'calibration.yaml').write_text(cal)
    notes.append('TWIN=nominal: same mesh, solver and point grips; nominal stretch; no fitted grip offsets')
elif variant == 'old':
    twin['sheet'] = yaml.safe_load((old / 'twin.yaml').read_text())['sheet']
    for name in ('fusion.yaml', 'calibration.yaml'):
        shutil.copy(old / name, cell / name)
    notes.append('TWIN=old: the 2026-11-20 sheet model (28 x 28, 8 x 6, 3 cm patches, self-contact, nominal stretch), '
                 'no grip offsets')
if variant == 'force':
    identified = yaml.safe_load(stretch_force.read_text())
    material = stretch_force.parent / 'material.txt'
    sheet = (dict(l.split('=', 1) for l in material.read_text().split('\n') if '=' in l).get('name', 'november')
             if material.exists() else 'november')
    if identified.get('sheet', 'november') != sheet:
        sys.exit(f"TWIN=force: {stretch_force} was identified on sheet {identified.get('sheet', 'november')}, the cell now "
                 f"holds {sheet}: run the pull staircase on this sheet and pull-apply it (or material restore)")
    weft, warp = identified['stretch_weft_warp']
    twin['sheet']['stretch'] = [float(weft), float(warp), float(twin['sheet']['stretch'][2])]
    notes.append(f"TWIN=force: stretch {weft:g}/{warp:g} identified from the wrist force ({identified['source']}, "
                 f"solver {identified['solver']}, hold RMS {identified['rms_n']:.2f} N)")
if nudge == 'off':
    twin.setdefault('feedback', {})['enabled'] = False
    notes.append('NUDGE=off: no correction of the twin toward the estimate')
elif nudge == 'legacy':
    twin['feedback'] = dict(yaml.safe_load(november.read_text())['feedback'], mode='legacy')
    notes.append('NUDGE=legacy: the November nudger (whole sheet, 3-D error, stiffness 25, integral 5 m/s^2)')
elif nudge == 'gated_k25':
    twin['feedback'] = dict(twin['feedback'], stiffness_per_s2=25.0, damping_per_s=10.0, accel_limit_mps2=5.0)
    notes.append('NUDGE=gated_k25: gated nudging with legacy-strength gain (stiffness 25, damping 10)')
if force == 'on':
    settings = json.loads(cbf_default.read_text())
    # The 7-cell predictor has 12 cm cells. At point grasps, a 6 cm centroid band misses the
    # adjacent triangles on two corners; 10 cm covers them while retaining the strain limits.
    strain = os.environ.get('FABRIC_STRAIN_MODE', 'off') == 'on'
    settings.update(tension_limit=min(force_limits), strain_enabled=strain, strain_band_radius=0.10, tension_corners=[0, 1],
                    strain_corners=[0, 1])
    strain_limit = float(os.environ.get('FABRIC_STRAIN_LIMIT', '0.07'))
    if strain:
        if not 0 < strain_limit < 0.5:
            sys.exit(f'STRAIN_LIMIT {strain_limit}: a stretch fraction in (0, 0.5)')
        settings.update(weft_strain_limit=strain_limit, warp_strain_limit=strain_limit)
    if len(force_limits) == 2:
        settings['robot_tension_limits'] = force_limits
    (cell / 'cbf_force.json').write_text(json.dumps(settings, indent=1))
    twin.setdefault('cbf', {})['config'] = str(cell / 'cbf_force.json')
    notes.append(f'FORCE=on: CBF twin-force rows at the robot grips, {force_limits} N (Blue/Silver; no hand rows)'
                 + (f', strain rows at the robot grips, 10 cm bands, weft/warp {strain_limit:.0%}' if strain else ', strain rows OFF') + f' (cbf_force.json); model={variant}')
if cbf == 'off':
    twin.setdefault('cbf', {})['controller'] = 'none'
    notes.append('CBF=off: following only, the nominal command unfiltered (clearance still computed and logged; '
                 'stretch guard on)')
if guard == 'off':
    twin.setdefault('stretch_guard', {})['enabled'] = False
    notes.append('GUARD=off: stretch guard disabled (CBF on; deadman and workspace box unchanged; no F/T stop)')
(cell / 'twin.yaml').write_text('# Run condition: ' + '; '.join(notes) + '\n' + yaml.safe_dump(twin, sort_keys=False))
print('\n'.join(notes))
PY
        fi
        distort="$(sed -n 's/^spec=//p' "$repo/experiments/hardware/cell/distortion.txt" 2>/dev/null)"
        printf 'TWIN=%s\nCBF=%s\nGUARD=%s\nNO_OBSTACLE=%s\nDISTORT=%s\nFORCE=%s\nFORCE_LIMIT_N=%s\nFT=%s\nSTRAIN=%s\nSTRAIN_LIMIT=%s\nPROFILE=%s\nNUDGE=%s\nSHEET=%s\n' "$twin_variant" "$cbf_mode" "$guard_mode" "${NO_OBSTACLE:-0}" "${distort:-none}" "$force_mode" "${force_limit:-}" "$ft_mode" "$strain_mode" "$([ "$strain_mode" = on ] && echo "$strain_limit")" "$profile" "$nudge_mode" "$(sed -n 's/^name=//p' "$repo/experiments/hardware/cell/material.txt" 2>/dev/null || true)" > "$run/condition.txt"
        echo "Condition: TWIN=$twin_variant CBF=$cbf_mode GUARD=$guard_mode FORCE=$force_mode FT=$ft_mode STRAIN=$strain_mode NUDGE=$nudge_mode$([ "$cbf_mode" = off ] && echo ' (FOLLOWING ONLY: nothing keeps the sheet off the obstacle)')$([ "$guard_mode" = off ] && [ "$cmd" != warmup-twin ] && echo ' (STRETCH GUARD OFF: watch the sheet, press the deadman to stop)')"
        [ -n "$distort" ] && echo "CELL DISTORTED ($distort): fabric_run.sh cell-restore when the E5 block is done"
        if [ -f "$cell/obstacle.yaml" ]; then   # the obstacle this run uses: its model plus the capture's mesh and picture
            obj="$(cat "$repo/experiments/hardware/cell/obstacle_source.txt" 2>/dev/null)"
            [ -d "$obj" ] && [ -f "$obj/obstacle.yaml" ] && cmp -s "$obj/obstacle.yaml" "$cell/obstacle.yaml" || obj="$(sed -n 's/^  object: //p' "$cell/obstacle.yaml")"
            mkdir -p "$run/cell/obstacle_capture"
            case "$obj" in /*) ;; *) obj="$repo/$obj" ;; esac   # the detector writes absolute paths, older models relative
            for f in obstacle.yaml obstacle.obj obstacle.urdf obstacle.png fit.log; do [ -f "$obj/$f" ] && cp "$obj/$f" "$run/cell/obstacle_capture/"; done
            [ -n "$(ls -A "$run/cell/obstacle_capture")" ] || echo "WARNING: obstacle capture files not found in $obj" >&2
            echo "Obstacle: $(sed -n 's/^  shape: //p' "$cell/obstacle.yaml") from $obj"
        elif [ "${NO_OBSTACLE:-0}" = 1 ]; then echo "Obstacle: none (collider 50 m below the cell)"
        else echo "Obstacle: twin.yaml's virtual box (no detected obstacle in use)"; fi
        cat > "$run/RECORDING.txt" <<REC
Recorded in this run (fabric_run.sh $cmd, $(date '+%F %T')); fabric_run.sh save moves the large files to
/home/taha/fabric_hw_data/$(basename "$(dirname "$run")")_$(basename "$run"):
  cell/               twin.yaml (sheet, CBF, stretch guard), estimator.yaml, grasp.yaml, calibration.yaml, bridge.yaml,
                      obstacle.yaml as used (+ obstacle_capture/: mesh, URDF, picture of the detected obstacle)
  twin.npz            twin sheet state (positions, velocities), the four grips, commands sent
  twin.depth.npz      every camera depth point on the sheet (world frame), for offline scoring
  twin.cbf.jsonl.gz   per CBF frame: clearance, barrier h, model tension and strain, violation, slacks, correction,
                      stretch-guard state, box clearance, nominal and sent commands, timings
  twin.status.jsonl   twin diagnostics (faults, commands on/off, material, frame times, lag)
  estimate.npz        estimated sheet state (positions, velocities, covariance, visibility); estimate.hands.npy
  bag/ (mcap)         measured force/torque at both grips, joint states, bridge/guard/camera diagnostics, deadman,
                      e-stops, TF, gloves, hands, camera observations, all /fabric topics, commands and arming
  compute.log, commit.txt; after the run review.txt and cameras/ (perception logs from the hosts)
REC
        echo "Run folder: $run"
        echo "The twin starts once both hands and both robot grips are measured (the estimator needs ~2 min first)."
        read -r start_bend start_shear extra <<< "${MATERIAL:-1 1}"
        if [ -n "${extra:-}" ] || ! python3 -c "import sys; b, s = map(float, sys.argv[1:]); assert 1/16 <= min(b, s) and max(b, s) <= 16" \
                "$start_bend" "${start_shear:-x}" 2>/dev/null; then
            echo "MATERIAL must be two scales in 1/16-16, \"bend shear\" (e.g. MATERIAL=\"10 0.1\"), not \"$MATERIAL\"" >&2; exit 1; fi
        echo "bend $start_bend shear $start_shear" > "$run/material_start.txt"
        [ "${MATERIAL:-1 1}" != "1 1" ] && echo "Twin and bank start DISTORTED: bend x$start_bend, shear x$start_shear (of twin.yaml)"
        # SAM segmentation (sheet B, 2026-12-09): when the cell's estimator reads the SAM observation topics, start SAM
        # first (hands-free first images, confirmed at the laptop: scripts/hw/sam_run.sh) and stop it when the run ends.
        if [ "${SAM:-on}" = off ]; then
            # SAM=off (user, 2026-12-09: "twin only"): no sheet segmentation; with NUDGE=off the twin uses only the
            # measured grips (robot TF + gloves). The estimator still runs but gets no sheet observations.
            echo "Segmentation: none (SAM=off; the estimator gets no sheet observations)" | tee "$run/segmentation.txt"
        elif grep -q '/fabric/sam_shadow/.*/observations' "$cell/estimator.yaml"; then
            echo "Segmentation: SAM (cell estimator.yaml reads /fabric/sam_shadow/*/observations)" | tee "$run/segmentation.txt"
            trap '"$here/sam_run.sh" stop "$run"' EXIT
            "$here/sam_run.sh" start "$run" || { echo "SAM did not start: run not started" >&2; exit 1; }
        else
            echo "Segmentation: colour threshold (normal perception)" | tee "$run/segmentation.txt"
        fi
        ros_env
        launch=(ros2 launch "$repo/src/fabric_cell/launch/compute.launch.py" cell_dir:="$cell"
                nominal_grips:=true twin:=true bank:="${BANK:-false}" commands:=false rviz:=true record:="$run" record_depth:=true
                start_bend:="$start_bend" start_shear:="$start_shear")
        # warm-up: widen the bank's search to reach a one-decade start error (x19.9 instead of x6.73)
        [ "$cmd" = warmup-twin ] && launch+=(search_span:=8 search_rounds:=4 search_workers:="${BANK_WORKERS:-1}"
                                             search_max_seconds:="${BANK_MAX_SECONDS:-600}")
        start_yaml="$repo/experiments/hardware/cell/grasp.yaml"
        [ "$cmd" = warmup-twin ] && start_yaml="$repo/experiments/hardware/cell/warmup_grasp.yaml"
        # SAM's adapters need the world frame, which this launch publishes: check SAM once the launch is up (spoken
        # warning if its observations do not reach the estimator; the twin then waits for observations, no motion).
        [ -d "$run/sam" ] && { sleep 15; "$here/sam_run.sh" check "$run" > /dev/null 2>&1; } &
        if [ "$cmd" != go ]; then
            trap 'true' INT TERM HUP   # Ctrl+C ends the launch, then the arms go back (return_to_pose)
            "${launch[@]}" 2>&1 | tee "$run/compute.log"
            trap - INT TERM HUP
            return_to_pose "$run" "$start_yaml"; exit
        fi
        setsid nohup "${launch[@]}" > "$run/compute.log" 2>&1 < /dev/null &
        sleep 20
        if grep -q "process has died" "$run/compute.log"; then
            grep -B3 "process has died" "$run/compute.log" | tail -8; spd-say "twin failed to start" 2>/dev/null
            echo "A node died at start (log above, $run/compute.log). fabric_run.sh stop-twin, fix, retry." >&2; exit 1
        fi
        # The Kinova driver latches "API stopped" after a >0.2 s gap in its command stream and the bridge still says
        # "Following" (live_213645, 2026-12-07: Silver never moved). Clear it on both arms before every run.
        for r in blue silver; do echo "  $r arm: $(timeout 40 "$here/lab.sh" session "$r" exec ros2 service call "/oarbot_$r/kinova/j2n6s300_driver/in/start" kinova_msgs/srv/Start 2>&1 | sed -n "s/.*start_result='\([^']*\)'.*/\1/p")"; done | tee -a "$run/compute.log"
        echo "Twin running in the background (log $run/compute.log, RViz open). Go to the robots: the laptop speaks."
        trap 'true' INT TERM HUP   # a handler, not '' (ignored would be inherited: Ctrl+C would not reach auto_start); bash runs the wrap-up after it
        python3 "$here/auto_start.py" --run-dir "$run" --cue-seconds "${RUN_CUE_SECONDS:-60}"
        echo "Stopping the twin (writes the recordings), saving, reviewing ..."
        stop_twin; [ -d "$run/sam" ] && "$here/sam_run.sh" stop "$run"; save_run "$run"
        python3 "$here/run_review.py" "$run" > "$run/review.txt" 2>&1; grep -E '^(blue|silver|twin)' "$run/review.txt"
        ( offline_env; ~/venvs/fabric_ros/bin/python "$here/run_check.py" "$run" ) 2>&1 | tee -a "$run/review.txt"
        grep -q ': PASS' "$run/run_check.txt" 2>/dev/null && spd-say -r -10 "Run passed its check." >/dev/null 2>&1 \
            || spd-say -r -10 "Run failed its check. Look at the terminal." >/dev/null 2>&1
        trap - INT TERM HUP
        return_to_pose "$run" "$start_yaml"
        echo "Done. Full review: $run/review.txt. fabric_run.sh go to run again." ;;
    status) ros_env; python3 "$here/twin_monitor.py" "${1:-15}" ;;
    watch)  ros_env; python3 "$here/twin_monitor.py" "${1:-60}" --every 5 ;;
    enable)      # the twin refuses when a hand is not seen at that moment; then nothing is armed (2026-11-19 21:50)
        ros_env
        ok=1
        for attempt in 1 2 3; do
            pub_bool /fabric/twin/enable_commands true
            python3 "$here/warmup.py" enabled --timeout 4 && { ok=0; break; }
            [ "$attempt" -lt 3 ] && echo "retrying enable ($attempt/3)"
        done
        if [ "$ok" -ne 0 ]; then
            echo "NOT ENABLED: bridges left disarmed; the robots will not move."; exit 1
        fi
        for r in blue silver; do pub_bool "/oarbot_$r/fabric_cbf/arm" true; done
        sleep 2; python3 "$here/twin_monitor.py" 6 | tail -1
        echo "Armed. Deadman: release, press, hold. Release stops both arms. fabric_run.sh disable to end." ;;
    warmup-auto) # the whole warm-up test for one operator at the sheet, spoken: both runs, waits for them; --pull [N]: block F
        ros_env; python3 "$here/warmup_auto.py" "$@" ;;
    warmup)      # warm-up calibration: only with commands on, both bridges armed and the deadman held
        ros_env; python3 "$here/warmup.py" start "$@" ;;
    disable)
        ros_env
        pub_bool /fabric/twin/enable_commands false &
        for r in blue silver; do pub_bool "/oarbot_$r/fabric_cbf/arm" false & done
        wait; sleep 1; python3 "$here/twin_monitor.py" 5 | tail -1 ;;
    stop-twin) stop_twin ;;
    preflight) preflight ;;
    run-check) offline_env; ~/venvs/fabric_ros/bin/python "$here/run_check.py" "${@:?run-check <run_dir> [...]}" ;;   # PASS/FAIL per run (go runs it at the end)   # what twin, go and warmup-twin run first; fixes what is down
    save) save_run "${1:?save <run_dir>}" ;;
    check)
        ros_env; python3 "$here/cell_check.py"
        echo "== perception (latest run on each camera host)"
        for m in nuc blue silver; do
            "$LAB_SSH" "${HOST[$m]}" 'd=$(ls -dt /dev/shm/run_*_* 2>/dev/null | head -1); [ -z "$d" ] && { echo "  no perception run"; exit; }
                now=$(date +%s); o=$(wc -l < $d/observations.jsonl 2>/dev/null); g=$(wc -l < $d/gloves.jsonl 2>/dev/null)
                age=$(( now - $(stat -c %Y $d/observations.jsonl 2>/dev/null || echo 0) ))
                hands=$(tail -n 200 $d/gloves.jsonl 2>/dev/null | grep -vc "hands.: \\[\\]")
                echo "  $(basename $d): $o analyses, $g glove frames, last written ${age} s ago, frames with hands (last 200): $hands"' 2>/dev/null | sed "s/^/$m/"
        done
        echo "== camera frame age on each host (want under 0.1 s)"
        for cam in nuc:/nuc blue:/oarbot_blue/azure_kinect silver:/oarbot_silver/azure_kinect; do
            echo "  ${cam%%:*}: $(scripts/hw/lab.sh session "${cam%%:*}" exec python3 fabric_ws/scripts/hw/frame_age.py "${cam#*:}" 3 2>/dev/null | grep '^image' || echo 'NO images')"
        done ;;
    build-laptop)
        # Test guide section 5. The venv's python must run colcon: the installed launchers get its shebang.
        (   set +u; cd "$repo/../.." && source /opt/ros/jazzy/setup.bash
            ~/venvs/fabric_ros/bin/python -m colcon build --packages-select fabric_state_msgs | tail -1
            source install/setup.bash
            ~/venvs/fabric_ros/bin/python -m colcon build --packages-select fabric_perception human_hand_tracking \
                fabric_state_estimator fabric_reference_reconstruction fabric_sim_cell fabric_twin fabric_cell | tail -1
            echo "twin launcher: $(head -1 install/fabric_twin/lib/fabric_twin/twin)" ) ;;
    obstacle)
        sub="${1:-show}"; shift || true
        obs_root="$repo/experiments/hardware/sessions/$(date +%F)_obstacle"
        cell="$repo/experiments/hardware/cell"
        background_ref="$cell/obstacle_background.txt"
        active="$cell/obstacle.yaml"
        detector="$here/obstacle_detect.py"
        obstacle_help() {
            cat <<'EOF'
fabric_run.sh obstacle background   Capture the reusable empty reference at the start pose.
fabric_run.sh obstacle detect [name] [detector options]
                                    Capture depth at the start pose and fit an obstacle candidate.
fabric_run.sh obstacle fit <capture_dir> [--background dir] [detector options]
                                    Fit a saved depth capture offline, using its original background by default.
fabric_run.sh obstacle use [dir]    Select a successful candidate for the next twin launch.
fabric_run.sh obstacle show         Show the selected model, background and latest candidate.
fabric_run.sh obstacle clear        Switch back to the virtual box in twin.yaml.
fabric_run.sh obstacle detect --help
                                    List fit options such as --roi, --expected-size-m and --measured-box-m.
EOF
        }
        replace_file() {
            local tmp
            tmp="$(mktemp "$1.XXXXXX")" || return 1
            if cat > "$tmp" && { [ ! -f "$1" ] || chmod --reference="$1" "$tmp"; } && mv -f "$tmp" "$1"; then
                return 0
            fi
            rm -f -- "$tmp"
            return 1
        }
        saved_background() {
            if [ -f "$background_ref" ]; then
                cat "$background_ref"
            else
                cat "$state/obstacle_background" 2>/dev/null
            fi
        }
        snapshot() {   # all three cameras into $1, in parallel, each on its own host
            local c m prefix root name
            for c in nuc:/nuc:nuc/camera_base:overhead blue:/oarbot_blue/azure_kinect:oarbot_blue/base_link:blue_wrist \
                     silver:/oarbot_silver/azure_kinect:oarbot_silver/base_link:silver_wrist; do
                IFS=: read -r m prefix root name <<< "$c"
                ( if { scripts/hw/lab.sh session "$m" exec python3 - "$prefix" "$root" 2 < "$here/depth_snapshot.py" |
                       sed -n 's/^DEPTHNPZ://p' | base64 -d > "$1/$name.npz"; } 2>"$1/$name.err" &&
                      [ -s "$1/$name.npz" ]; then
                      echo "  $name ok"
                      rm -f "$1/$name.err"
                  else
                      echo "  $name FAILED (see $1/$name.err)" >&2
                      rm -f "$1/$name.npz"
                  fi ) &
            done
            wait
        }
        capture_folder() {
            mkdir -p "$obs_root" && mkdir "$1" && cp "$cell/calibration.yaml" "$1/calibration.yaml"
        }
        summarize_model() {
            sed -n '/^obstacle:/,/^source:/{ /^source:/d; /^    footprint:/d; /^    - /d; p; }' "$active"
        }
        fit_candidate() {
            local capture="$1" bg="$2" output="$3"; shift 3
            if ! python3 -u "$detector" "$bg" "$capture" "$@" --output-dir "$output" 2>&1 | tee "$output/fit.log"; then
                echo "Obstacle fit failed. See $output/fit.log" >&2
                return 1
            fi
            if [ -f "$output/box_registration.json" ]; then
                echo "Wrist registration check passed. Report: $output/box_registration.json"
                return 0
            fi
            printf '%s\n' "$output" | replace_file "$state/obstacle_last" || return 1
            echo "Review $output/obstacle.png and fit.log, then select it with:"
            printf '  scripts/hw/fabric_run.sh obstacle use %q\n' "$output"
        }
        case "$sub" in
            help|-h|--help) obstacle_help ;;
            background)
                [ "$#" -eq 0 ] || { obstacle_help >&2; exit 2; }
                "$here/start_pose.sh" --check || exit 1
                dir="$obs_root/background_$(date +%H%M%S)"; echo "Empty work area -> $dir"
                capture_folder "$dir" || exit 1
                snapshot "$dir" || exit 1
                "$here/start_pose.sh" --check || exit 1
                python3 -u "$detector" "$dir" --check-background 2>&1 | tee "$dir/validation.log" || exit 1
                printf '%s\n' "${dir#"$repo"/}" | replace_file "$background_ref" || exit 1
                echo "Reusable obstacle background: $dir" ;;
            detect)
                name=object
                if [[ "${1:-}" && "$1" != -* ]]; then name="$1"; shift; fi
                if [[ " $* " == *' --help '* || " $* " == *' -h '* ]]; then
                    python3 "$detector" --help
                    exit
                fi
                [[ "$name" =~ ^[a-zA-Z0-9_-]+$ ]] || { echo "Use letters, digits, dashes or underscores in the capture name." >&2; exit 2; }
                bg="$(saved_background)"
                [ -d "$bg" ] || { echo "No background yet: fabric_run.sh obstacle background (work area empty)" >&2; exit 1; }
                "$here/start_pose.sh" --check || exit 1
                dir="$obs_root/${name}_$(date +%H%M%S)"; echo "Object -> $dir (background $bg)"
                capture_folder "$dir" || exit 1
                printf '%s\n' "${bg#"$repo"/}" > "$dir/background.txt" || exit 1
                snapshot "$dir" || exit 1
                "$here/start_pose.sh" --check || exit 1
                fit_candidate "$dir" "$bg" "$dir" "$@" ;;
            fit)
                if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
                    obstacle_help
                    python3 "$detector" --help
                    exit
                fi
                capture="${1:?obstacle fit needs an object capture directory}"; shift
                capture="$(realpath -e -- "$capture")" && [ -d "$capture" ] || exit 2
                if [ "${1:-}" = --background ]; then
                    bg="${2:?--background needs a directory}"; shift 2
                elif [ -s "$capture/background.txt" ]; then
                    bg="$(cat "$capture/background.txt")"
                elif [ -f "$capture/obstacle.yaml" ]; then
                    bg="$(python3 -c 'import sys, yaml; print(yaml.safe_load(sys.stdin).get("source", {}).get("background", ""))' \
                        < "$capture/obstacle.yaml")" || exit 1
                else
                    bg=
                fi
                [ -d "$bg" ] || { echo "Original background unavailable. Pass --background <matching capture directory>." >&2; exit 1; }
                mkdir -p "$obs_root" || exit 1
                output="$(mktemp -d "$obs_root/refit_${capture##*/}_$(date +%H%M%S)_XXXXXX")" || exit 1
                fit_candidate "$capture" "$bg" "$output" "$@" ;;
            use)
                dir="${1:-$(cat "$state/obstacle_last" 2>/dev/null)}"
                [ -n "$dir" ] && [ -f "$dir/obstacle.yaml" ] || { echo "No candidate in '${dir:-latest}'. Pass the output directory from detect or fit." >&2; exit 1; }
                replace_file "$active" < "$dir/obstacle.yaml" || exit 1
                realpath -- "$dir" > "$cell/obstacle_source.txt"   # the selected candidate (a refit has its own mesh/picture)
                echo "Twin obstacle: $dir (experiments/hardware/cell/obstacle.yaml). The next fabric_run.sh go/twin uses it."
                summarize_model ;;
            clear) rm -f "$active" "$cell/obstacle_source.txt" && echo "Twin obstacle: twin.yaml's virtual box" ;;
            show)
                bg="$(saved_background)"
                latest="$(cat "$state/obstacle_last" 2>/dev/null)"
                echo "Reusable background: ${bg:-none}"
                echo "Latest candidate: ${latest:-none in this runtime}"
                if [ -f "$active" ]; then
                    echo "Twin obstacle: $active"
                    summarize_model
                    sed -n '/^  object: /s/^  object: /Capture: /p' "$active"
                else
                    echo "Twin obstacle: twin.yaml's virtual box"
                    sed -n '/^obstacle:/,/^feedback:/p' "$cell/twin.yaml" | sed '$d'
                fi ;;
            *) obstacle_help >&2; exit 2 ;;
        esac ;;
    clocks)
        targets=(oarbot_blue@192.168.1.71 oarbot_silver@192.168.1.110 nuc@192.168.1.90 tablet@192.168.1.99)
        python3 "$here/clock_offsets.py" "${targets[@]}" 2>/dev/null | tee "$state/clocks.txt"
        if [ "${1:-}" = --fix ]; then
            # The lab drop-in (2026-11-17) plus, since 2026-11-21, a 64 s poll cap: timesyncd backed off to 34 min
            # polls while its frequency was ~35 ppm off, so Silver and the NUC swung -22..+28 ms between polls.
            dropin='# Fabric cell (2026-11-17): sync to the compute laptop on the lab LAN first, the campus server second.
# 2026-11-21: poll at most every 64 s (34 min polls let a 35 ppm frequency error drift ~70 ms).
# Revert: delete this file, then: sudo systemctl restart systemd-timesyncd
[Time]
NTP=192.168.1.200 ntp-ipv4.rpi.edu
PollIntervalMinSec=16
PollIntervalMaxSec=64'
            for host in "${targets[@]}"; do
                have="$("$LAB_SSH" "$host" 'cat /etc/systemd/timesyncd.conf.d/fabric-lab.conf 2>/dev/null')"
                server="$(grep "^$host " "$state/clocks.txt" | sed -n 's/.*server \([^ ]*\).*/\1/p')"
                off="$(grep "^$host " "$state/clocks.txt" | awk '{print $2}')"
                limit=5; [[ "$host" == tablet* ]] && limit=10
                if [ "$have" != "$dropin" ] || [ "$server" != 192.168.1.200 ] || awk -v a="${off#[+-]}" -v l="$limit" 'BEGIN {exit !(a > l)}'; then
                    echo "  $host ($off ms, server ${server:-?}): lab timesyncd drop-in written, timesyncd restarted"
                    # password on stdin for sudo, then the file content
                    { cat "$LAB_PW_FILE"; printf '%s\n' "$dropin"; } | "$LAB_SSH" "$host" "sudo -k -S -p '' sh -c 'mkdir -p /etc/systemd/timesyncd.conf.d && cat > /etc/systemd/timesyncd.conf.d/fabric-lab.conf && systemctl restart systemd-timesyncd'"
                fi
            done
            sleep 10; echo "after:"; python3 "$here/clock_offsets.py" "${targets[@]}" 2>/dev/null
        fi ;;
    deadman-watch)
        ros_env; python3 - "${1:-60}" <<'PY'
import sys, time, rclpy
from std_msgs.msg import Bool
rclpy.init(); n = rclpy.create_node('deadman_watch'); st = {}; count = {'deadman': 0, 'e_stop': 0}
def cb(name):
    def f(m):
        count[name] += 1
        if st.get(name) != m.data:
            st[name] = m.data
            print(f"{time.strftime('%H:%M:%S')}  {name}: {'ON' if m.data else 'OFF'}", flush=True)
    return f
for name in count:
    n.create_subscription(Bool, f'/tablet_gui/{name}', cb(name), 10)
end, t0 = time.time() + float(sys.argv[1]), time.time()
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
print('rates: ' + ', '.join(f'{k} {v / (time.time() - t0):.1f} Hz' for k, v in count.items()))
PY
        ;;
    estimator-withheld) offline_env; PYTHONPATH="$repo/src/fabric_reference_reconstruction:$PYTHONPATH" \
        fenced ~/venvs/fabric_ros/bin/python "$here/estimator_withheld.py" "$@" ;;
    prediction-eval) offline_env; fenced ~/venvs/fabric_ros/bin/python "$here/prediction_eval.py" "$@" ;;
    results) offline_env; ~/venvs/fabric_ros/bin/python "$here/results_table.py" "$@" ;;
    paper)   # RA-L analyses (docs/fabric-analysis-procedure.md): experiments/hardware/analysis/, outputs in
             # experiments/hardware/results/paper/<step>/ with provenance.json
        offline_env; ana="$repo/experiments/hardware/analysis"; step="${1:?paper verify|reaudit|catalog|a1..a9|shadow|closed [options]}"; shift
        mountpoint -q /media/taha/ExtermeLinux || echo "WARNING: /media/taha/ExtermeLinux is not mounted (working files go there)" >&2
        case "$step" in
            verify|reaudit|catalog) ~/venvs/fabric_ros/bin/python "$ana/housekeeping.py" "$step" "$@" ;;
            *) script="$(ls "$ana/${step}"_*.py 2>/dev/null | head -1)"
               [ -n "$script" ] || { echo "no analysis script $ana/${step}_*.py" >&2; exit 2; }
               ~/venvs/fabric_ros/bin/python "$script" "$@" ;;
        esac ;;
    rerun)   # simulation re-runs R1-R7 (docs/fabric-analysis-procedure.md §9): experiments/sim_eval/rerun/, data in
             # $SIM_EVAL_DATA/rerun_2026-11/, results in experiments/sim_eval/results_rerun/<r#>/ with provenance.json
        offline_env; rr="$repo/experiments/sim_eval/rerun"; step="${1:?rerun r1..r7 <step> [options]}"; shift
        mountpoint -q /media/taha/ExtermeLinux || { echo "/media/taha/ExtermeLinux is not mounted: Isaac Sim and the sim data are on it" >&2; exit 2; }
        script="$(ls "$rr/${step}"_*.py 2>/dev/null | head -1)"
        [ -n "$script" ] || { echo "no re-run script $rr/${step}_*.py" >&2; exit 2; }
        export PYTHONPATH="$repo/experiments/sim_eval/analysis:$repo/src/fabric_sim_cell:$PYTHONPATH"
        ~/venvs/fabric_ros/bin/python "$script" "$@" ;;
    bases) python3 "$here/base_check.py" "${1:-10}" ;;
    bases-apply) python3 "$here/base_apply.py" "$@" ;;
    bases-b1) ros_env; python3 "$here/base_b1.py" "$@" ;;   # B1: odometry vs roof marker over a 30 cm teleop drive and back
    wrist-floor-fit)  # wrist camera tilt + height from an empty-floor scan: <background_dir> [--write] (then commit, push, deploy-helpers)
        set +u; source /opt/ros/jazzy/setup.bash; python3 "$here/wrist_floor_fit.py" "$@" ;;
    wrist-glove-fit)  # wrist camera turn + sideways from the glove tags vs the overhead: [seconds] [--write] (spoken)
        ros_env; python3 "$here/wrist_glove_fit.py" "$@" ;;
    start-pose-solve) set +u; source /opt/ros/jazzy/setup.bash; python3 "$here/start_pose_solve.py" "$@" 2>&1 | grep -v 'Unknown tag' ;;
    bases-goto)
        # The tablet GUI publishes base commands, base_enable and the control mode: the guard trips on two publishers,
        # so it runs only its deadman/E-stop publisher (toggle) while this drives. Restored on exit, also on Ctrl+C.
        venv=~/venvs/base_nav/bin/python
        [ -x "$venv" ] || { echo "OMPL venv missing: python3 -m venv --system-site-packages ~/venvs/base_nav && ~/venvs/base_nav/bin/pip install ompl" >&2; exit 1; }
        mode="${1:-plan}"
        if [ "$mode" = go ]; then
            scripts/hw/lab.sh session tablet stop >/dev/null 2>&1
            scripts/hw/lab.sh session tablet start-deadman | sed 's/^/  tablet: /' || exit 1
            restore_tablet() { scripts/hw/lab.sh session tablet stop >/dev/null 2>&1; scripts/hw/lab.sh session tablet start | sed 's/^/  tablet: /'; echo "Tablet GUI restored: set its modes again (Fabric Follow etc.)"; }
            trap restore_tablet EXIT
            sleep 4
        fi
        ros_env
        "$venv" -u "$here/base_goto.py" "$@" ;;
    material)  # the sheet in the cell (force test, second fabric): mass and bending into twin.yaml and estimator.yaml
        # material set <name> <mass_g> [bend_Nm]: backup in sessions/<date>_material/<name>_<time>/; the name goes into
        # experiments/hardware/cell/material.txt and every run's condition.txt (SHEET=). The sheet must be cut to the
        # cell's size (twin.yaml width_m x height_m, 0.84 x 0.84 m): grasp pose, grip points and guard depend on it.
        # material show: the current sheet.  material restore <backup dir>: put a backup back.
        sub="${1:?material set <name> <mass_g> [bend_Nm] | show | restore <backup dir>}"; shift
        cellp="$repo/experiments/hardware/cell"
        case "$sub" in
            show) cat "$cellp/material.txt" 2>/dev/null || echo "name=november (the 152 g sheet of 2026-11; no material.txt)"
                  grep -n "areal_density_kg_m2\|^  bend:" "$cellp/twin.yaml" ;;
            set)
                name="${1:?material set <name> <mass_g> [bend_Nm]}"; mass="${2:?mass in grams}"; bend="${3:-}"
                backup="$repo/experiments/hardware/sessions/$(date +%F)_material/${name}_$(date +%H%M%S)"; mkdir -p "$backup"
                cp "$cellp/"{twin,estimator,calibration,fusion}.yaml "$backup/" || exit 1
                [ -f "$cellp/material.txt" ] && cp "$cellp/material.txt" "$backup/"
                [ -f "$cellp/stretch_force.yaml" ] && cp "$cellp/stretch_force.yaml" "$backup/"   # belongs to the old sheet
                python3 - "$cellp" "$name" "$mass" "$bend" <<'PY' || exit 1
import math, re, sys, time
from pathlib import Path
cell, name, mass_g, bend = Path(sys.argv[1]), sys.argv[2], float(sys.argv[3]), sys.argv[4]
import yaml
sheet = yaml.safe_load((cell / 'twin.yaml').read_text())['sheet']
w, h = float(sheet['width_m']), float(sheet['height_m'])
if not math.isfinite(mass_g) or not 10 <= mass_g <= 2000:
    sys.exit('mass in grams, 10-2000')
if bend and (not math.isfinite(float(bend)) or float(bend) <= 0):
    sys.exit('bend must be a finite positive value in N m')
rho = mass_g / 1000 / (w * h)
note = f'# {mass_g:g} g / ({w} m x {h} m), sheet {name} (fabric_run.sh material set {time.strftime("%F %T")})'
updates = {}
for f in ('twin.yaml', 'estimator.yaml'):
    text, n = re.subn(r'(\n  areal_density_kg_m2: )[^\n]*', lambda m: f'{m.group(1)}{rho:.4f}  {note}', (cell / f).read_text())
    if n != 1:
        sys.exit(f'{f}: areal_density_kg_m2 not found once')
    if bend:
        b = float(bend)
        values = f'[{b:.4e}, {b:.4e}, {b:.4e}]'
        if f == 'twin.yaml':
            text, n = re.subn(r'(\n  bend: )\[[^\]]*\]', lambda m: m.group(1) + values, text)
        else:
            # The estimator uses the same physical sheet. Support its block list and later flow-list updates.
            pattern = r'(?m)^(  newton_bend:)(?:[ \t]*\[[^\n]*\][^\n]*|[ \t]*\n(?:  - [^\n]*\n){2}  - [^\n]*)'
            text, n = re.subn(pattern, lambda m: m.group(1) + ' ' + values, text)
        if n != 1:
            sys.exit(f'{f}: bending not found once')
    updates[f] = text
for f, text in updates.items():
    (cell / f).write_text(text)
(cell / 'material.txt').write_text(f'name={name}\nmass_g={mass_g:g}\nbend_Nm={bend or "unchanged"}\nset={time.strftime("%F %T")}\n')
print(f'sheet {name}: areal density {rho:.4f} kg/m2' + (f', bend {float(bend):g} N m' if bend else ', bend unchanged'))
PY
                if [ -f "$cellp/stretch_force.yaml" ]; then rm "$cellp/stretch_force.yaml"; echo "stretch_force.yaml (previous sheet) moved to the backup; TWIN=force needs a new pull-apply"; fi
                echo "backup: $backup. Next: warmup-auto --nominal + fit-apply (shape fit for this sheet); measure its grip slip before carries." ;;
            restore)
                b="${1:?material restore <backup dir>}"; cp "$b/twin.yaml" "$b/estimator.yaml" "$cellp/" || exit 1
                # New backups also preserve the sheet's fitted grip points. Older backups remain usable.
                for f in calibration.yaml fusion.yaml; do [ ! -f "$b/$f" ] || cp "$b/$f" "$cellp/" || exit 1; done
                if [ -f "$b/material.txt" ]; then cp "$b/material.txt" "$cellp/"; else rm -f "$cellp/material.txt"; fi
                if [ -f "$b/stretch_force.yaml" ]; then cp "$b/stretch_force.yaml" "$cellp/"; else rm -f "$cellp/stretch_force.yaml"; fi
                echo "restored the cell's twin.yaml and estimator.yaml from $b" ;;
            bend)   # Peirce cantilever (ASTM D1388) as on 2026-11-17: strips 2.5 x 20 cm, overhang l (cm) where the tip
                    # reaches the 41.5 deg line, both ends x both faces per strip; c = l/2, G = W c^3, W = weight per area
                mass="${1:?material bend <sheet mass_g> <l_cm> <l_cm> ...}"; shift
                python3 - "$mass" "$@" <<'PY' || exit 1
import statistics, sys
mass_g, ls = float(sys.argv[1]), [float(x) for x in sys.argv[2:]]
if len(ls) < 4:
    sys.exit('give at least 4 overhang readings (cm): both ends x both faces of a strip')
W = mass_g/1000*9.81/(0.84*0.84)
l = statistics.mean(ls); se = statistics.stdev(ls)/len(ls)**.5
G = lambda x: W*(x/200)**3   # noqa: E731  (c = l/2, cm -> m)
print(f'l = {l:.2f} +/- {se:.2f} cm (s.e., {len(ls)} readings), c = {l/2:.2f} cm, W = {W:.3f} N/m^2')
print(f'G = {G(l):.3e} N m  ({G(l-2*se):.2e} - {G(l+2*se):.2e} for l +/- 2 s.e.)  -> material set <name> {mass_g:g} {G(l):.3e}')
PY
                ;;
            *) echo "material set|show|restore|bend" >&2; exit 2 ;;
        esac ;;
    replay-check)  # the laptop's live nodes (current code + current cell) on a recorded run's inputs, offline, sim time
        # Domain 44, localhost discovery only: nothing reaches the robots. Commands are never sent. Default: the first
        # REPLAY_SECONDS (150) of the bag from REPLAY_OFFSET (0). Prints PASS/FAIL per check (scripts/hw/replay_check.py).
        src_run="${1:?replay-check <run folder under experiments/hardware/sessions> [out_dir]}"; src_run="$(realpath "$src_run")"
        data="/home/taha/fabric_hw_data/$(basename "$(dirname "$src_run")")_$(basename "$src_run")"
        [ -d "$data/bag" ] || { echo "no bag for $src_run in $data" >&2; exit 1; }
        out="${2:-/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/replay_check/$(basename "$src_run")_$(date +%H%M%S)}"
        mkdir -p "$out/cell"; cp experiments/hardware/cell/*.yaml experiments/hardware/cell/fabric_cell.rviz "$out/cell/"
        rm -f "$out/cell/obstacle.yaml"; [ -f "$src_run/cell/obstacle.yaml" ] && cp "$src_run/cell/obstacle.yaml" "$out/cell/"
        (   set +u; source /opt/ros/jazzy/setup.bash; source "$repo/../../install/setup.bash"
            export ROS_DOMAIN_ID=44 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset CYCLONEDDS_URI ROS_STATIC_PEERS
            # A background job of a non-interactive shell ignores SIGINT; restore it so the launch (and its recorders) stop cleanly.
            setsid python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' \
                ros2 launch "$here/replay_check.launch.py" "cell_dir:=$out/cell" "record:=$out" > "$out/launch.log" 2>&1 &
            launch=$!
            sleep "${REPLAY_WARMUP:-25}"
            inputs=(/tf /tf_static /oarbot_blue/joint_states /oarbot_silver/joint_states
                    /oarbot_blue/force_torque_calibrated /oarbot_silver/force_torque_calibrated)
            for cam in /nuc /oarbot_blue/azure_kinect /oarbot_silver/azure_kinect; do inputs+=("$cam/fabric/observations" "$cam/fabric/gloves"); done
            for cam in overhead blue_wrist silver_wrist; do inputs+=("/fabric/sam_shadow/$cam/observations"); done   # sheet B runs (SAM)
            echo "playing $data/bag (${REPLAY_SECONDS:-150} s from ${REPLAY_OFFSET:-0} s) into the compute nodes; out: $out"
            ros2 bag play "$data/bag" --clock 200 --start-offset "${REPLAY_OFFSET:-0}" --playback-duration "${REPLAY_SECONDS:-150}" \
                --topics "${inputs[@]}" > "$out/play.log" 2>&1
            sleep 3; kill -INT "$launch"
            for _ in $(seq 60); do kill -0 "$launch" 2>/dev/null || break; sleep 1; done
            kill -0 "$launch" 2>/dev/null && { echo "launch did not stop in 60 s: killing its process group" >&2; kill -KILL -- "-$launch"; }
            wait "$launch" 2>/dev/null )
        ~/venvs/fabric_ros/bin/python "$here/replay_check.py" "$out" ;;
    pull-apply)  # the force-identified stretch for TWIN=force (docs/fabric_hardware2_prep.md section 3)
        offline_env; run_dir="${1:?pull-apply <pull run> [solver, default 8x6 as the live twin]}"; solver="${2:-8x6}"
        ~/venvs/fabric_ros/bin/python - "$run_dir" "$solver" "$repo/experiments/hardware/cell/stretch_force.yaml" <<'PY' || exit 1
import json, sys, time
from pathlib import Path
import yaml
run, solver, out = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
result = json.loads((run / 'pull_identify/result.json').read_text())
if solver not in result.get('replay', {}):
    sys.exit(f'no replay for solver {solver} in {run}/pull_identify/result.json: fabric_run.sh paper pull {run} --replay')
r = result['replay'][solver]
grid = [g['scale'] for g in r['grid']]
if r['best_scale'] in (min(grid), max(grid)):
    sys.exit(f'best stretch x{r["best_scale"]} is at the end of the searched grid {grid}: widen --scales and re-run')
stretch = r['best_stretch']
material = out.parent / 'material.txt'   # the sheet this stretch belongs to (fabric_run.sh material set)
sheet = (dict(l.split('=', 1) for l in material.read_text().split('\n') if '=' in l).get('name', 'november')
         if material.exists() else 'november')
out.write_text('# Stretch identified from the wrist force (pull staircase), for TWIN=force. Written by fabric_run.sh pull-apply.\n'
               + yaml.safe_dump(dict(stretch_weft_warp=[stretch, stretch], sheet=sheet, solver=solver, rms_n=r['best_rms_n'],
                                     refined_scale=r.get('refined_scale'), source=str(run), written=time.strftime('%F %T')),
                                sort_keys=False))
print(f'{out}: sheet {sheet}, stretch {stretch:g} (x{r["best_scale"]:g} of the run cell), hold RMS {r["best_rms_n"]:.2f} N, solver {solver}')
PY
        ;;
    ft)  # wrist F/T calibration and checks (docs/fabric_hardware2_prep.md section 1)
        sub="${1:?ft poses|calibrate|apply|validate|session}"; robot="${2:?robot blue|silver}"; shift 2
        case "$robot" in blue|silver) ;; *) echo "robot must be blue or silver" >&2; exit 2 ;; esac
        out="$repo/experiments/hardware/sessions/$(date +%F)_ft"; mkdir -p "$out"
        rws="/home/oarbot_$robot/fabric_ws"
        case "$sub" in
            poses) ( set +u; source /opt/ros/jazzy/setup.bash; source "$repo/../../install/setup.bash" 2>/dev/null
                     python3 "$here/ft_poses.py" "$robot" ) ;;
            calibrate)
                [ -f "$repo/experiments/hardware/cell/ft_poses_$robot.csv" ] || { echo "run: fabric_run.sh ft poses $robot" >&2; exit 1; }
                echo "Sheet OFF this arm, nothing near its wrist; camera and cables mounted and tied as in the runs."
                echo "The arm moves its wrist through 27 poses (Kinova joint action, no deadman): stay clear, e-stop at hand."
                read -r -p "Type yes to restart $robot's session in setup_mode and calibrate: " ok; [ "$ok" = yes ] || exit 1
                scripts/hw/lab.sh session "$robot" stop >/dev/null 2>&1
                scripts/hw/lab.sh session "$robot" start setup_mode:=true | tail -1
                [ "$robot" = blue ] && echo "Blue's sensor is read on Silver's laptop: Silver's session must be running (fabric-ft-blue)."
                stamp="$(date +%H%M%S)"; remote="$rws/run/ft_cal_${robot}_$stamp.yaml"
                scripts/hw/lab.sh session "$robot" exec ros2 launch force_torque_calibration force_torque_calibration.launch.py \
                    "oarbot_namespace:=oarbot_$robot/" "joint_angles_csv:=$rws/experiments/hardware/cell/ft_poses_$robot.csv" \
                    allow_motion:=true "output_file:=$remote" "force_gain_file:=$rws/src/oarbot_launch/config/oarbot_${robot}_ft.yaml" \
                    2>&1 | tee "$out/calibrate_${robot}_$stamp.log"
                # per-pose gravity and mean wrench, written before the fit (kept when the fit fails)
                scripts/hw/lab.sh session "$robot" exec cat "$remote.samples.json" 2>/dev/null | grep -v QSocket > "$out/ft_cal_${robot}_$stamp.samples.json"
                scripts/hw/lab.sh session "$robot" exec cat "$remote" > "$out/ft_cal_${robot}_$stamp.yaml" \
                    && echo "saved $out/ft_cal_${robot}_$stamp.yaml; next: ft apply $robot <that yaml> (both robots), commit, push, deploy-helpers, ft session $robot setup, ft validate $robot rest" ;;
            apply)
                src="${1:?ft apply <robot> <calibration yaml>}"; dst="$repo/src/oarbot_launch/config/oarbot_${robot}_ft.yaml"
                { echo "# Measured $(date +%F) with the cell's tool, camera and cables (fabric_run.sh ft calibrate; $(basename "$src"))."
                  echo "# Previous values (Jazzy port, without the camera stack): git history of this file."
                  cat "$src"; } > "$dst"
                echo "wrote $dst; commit, push, fabric_run.sh deploy-helpers, ft session $robot setup, ft validate $robot rest (validate reads the DEPLOYED compensation), ft session $robot normal, load, drift" ;;
            validate)
                mode="${1:?ft validate <robot> rest|load|drift|motion|record}"; shift
                extra=(); case "$mode" in rest|motion) extra=(--poses "$rws/experiments/hardware/cell/ft_poses_${robot}_validate.csv") ;; esac
                stamp="$(date +%H%M%S)"
                scripts/hw/lab.sh session "$robot" exec python3 "$rws/scripts/hw/ft_validate.py" "$robot" "$mode" "${extra[@]}" "$@" \
                    2>&1 | tee "$out/validate_${robot}_${mode}_$stamp.log"
                grep '^RESULT ' "$out/validate_${robot}_${mode}_$stamp.log" | sed 's/^RESULT //' > "$out/validate_${robot}_${mode}_$stamp.json"
                echo "saved $out/validate_${robot}_${mode}_$stamp.json" ;;
            slip)   # D2 grip slip, spoken cues: n pulls along the edge then n along the diagonal, 20 s each, 15 s to re-seat
                n="${1:-3}"
                for dir in edge diag; do
                    for i in $(seq 1 "$n"); do
                        what="along the $([ $dir = edge ] && echo edge || echo diagonal)"
                        spd-say -w -r -10 "${robot^}, pull $i $what. Hands off for two seconds." >/dev/null 2>&1
                        echo "### $robot slip_${dir}_$i: pull $what, slowly harder until the corner slides"
                        "$0" ft validate "$robot" record --seconds 20 --label "slip_${dir}_$i" 2>&1 | while IFS= read -r line; do
                            case "$line" in
                                recording*) spd-say -r -10 "Pull now, slowly harder, until the corner slides." >/dev/null 2>&1; echo "  $line" ;;
                                *peak*|saved*) echo "  $line" ;;
                            esac
                        done
                        spd-say -w -r -10 "Stop. Re-seat the corner." >/dev/null 2>&1; sleep 15
                    done
                done
                spd-say -r -10 "${robot^} slip recordings done." >/dev/null 2>&1 ;;
            session)   # setup: Kinova position actions, no velocity guard (calibrate, validate rest/motion); normal: as for runs
                case "${1:-}" in
                    setup) scripts/hw/lab.sh session "$robot" stop >/dev/null 2>&1; scripts/hw/lab.sh session "$robot" start setup_mode:=true | tail -1 ;;
                    normal) scripts/hw/lab.sh session "$robot" stop >/dev/null 2>&1; scripts/hw/lab.sh session "$robot" start | tail -1 ;;
                    *) echo "ft session <robot> setup|normal" >&2; exit 2 ;;
                esac
                [ "$robot" = silver ] && echo "Silver's session also hosts Blue's F/T node (fabric-ft-blue): it restarted with it." ;;
            *) echo "ft poses|calibrate|apply|validate|slip|session" >&2; exit 2 ;;
        esac ;;
    camera-view)  # live picture of one camera: camera-view <blue|silver|overhead> (raw RGB over the network, ~1-2 frames/s)
        ros_env; case "${1:?camera-view <blue|silver|overhead>}" in
            blue|silver) topic="/oarbot_$1/azure_kinect/rgb/image_raw" ;; overhead) topic="/nuc/rgb/image_raw" ;;
            *) echo "camera-view <blue|silver|overhead>" >&2; exit 2 ;; esac
        echo "showing $topic"; ros2 run rqt_image_view rqt_image_view "$topic" >/dev/null 2>&1 & disown ;;
    review) ros_env; python3 "$here/run_review.py" "${1:?review <run_dir>}" ;;
    audit) offline_env; ~/venvs/fabric_ros/bin/python "$here/twin_audit.py" "${1:?audit <run_dir>}" "${@:2}" ;;
    identify) offline_env; fenced ~/venvs/fabric_ros/bin/python "$here/identify_replay.py" "${1:?identify <run_dir> [options]}" "${@:2}" ;;
    grip-apply) offline_env; ~/venvs/fabric_ros/bin/python "$here/grip_point_apply.py" "${1:?grip-apply <result.json> --bag <bag>}" "${@:2}" ;;
    mps)
        mkdir -p "$CUDA_MPS_PIPE_DIRECTORY" "$CUDA_MPS_LOG_DIRECTORY"
        running() { pgrep -f "^nvidia-cuda-mps-control" >/dev/null; }
        case "${1:-status}" in
            start)   running && echo "MPS already running" || { nvidia-cuda-mps-control -d && echo "MPS started"; } ;;
            stop)    echo quit | nvidia-cuda-mps-control 2>/dev/null; sleep 2; echo "MPS stopped" ;;
            restart) echo quit | nvidia-cuda-mps-control 2>/dev/null; sleep 2; nvidia-cuda-mps-control -d && echo "MPS restarted" ;;
            status)  running && echo "MPS running ($CUDA_MPS_PIPE_DIRECTORY)" || echo "MPS not running" ;;
            *) echo "mps start|stop|restart|status" >&2; exit 2 ;;
        esac ;;
    warmup-design) offline_env; ~/venvs/fabric_ros/bin/python "$here/warmup_design.py" "$@" ;;
    twin-compare) offline_env; ~/venvs/fabric_ros/bin/python "$here/twin_compare.py" "$@" ;;
    twin-timing) offline_env; ~/venvs/fabric_ros/bin/python "$here/twin_timing.py" "$@" ;;
    bank-replay) offline_env; ~/venvs/fabric_ros/bin/python "$here/bank_replay.py" "$@" ;;
    warmup-calibrate) offline_env; fenced ~/venvs/fabric_ros/bin/python "$here/warmup_calibrate.py" "${1:?warmup-calibrate <warmup_run> --grips <result.json> --out <dir>}" "${@:2}" ;;
    grip-fit)
        run="${1:?grip-fit <run_dir> [--validate <run>:still ...]}"; shift
        if [ -n "$(twin_pids)" ]; then echo "A twin (compute launch) is running: stop it first (its GPU memory and the workers' do not fit together)" >&2; exit 1; fi
        offline_env
        pgrep -f nvidia-cuda-mps-control >/dev/null || { nvidia-cuda-mps-control -d && echo "MPS started"; }
        # Stage 1: grip points from the sheet near them (corner-weighted, user 2026-11-21: an unweighted fit dropped the
        # hands 10-12 cm to imitate the belly's sag). Stage 2: STRETCH only on the whole sheet with the fitted grips held
        # (user: a still hanging sheet's sag is set by stretch; shear and bending are invisible to it, and today's online
        # fits moved shear x0.06..x16 with no change in error). Both on the still window: place, settle, score.
        # GRIP_FIT_STAGES="2" runs stage 2 alone (on an existing grip_fit/grips/result.json).
        common=(--window still:3 --override cells_x=40 cells_y=40 substeps=32 iterations=10 --max-passes 10 \
                --workers 6 --depth-every 1 --points 128)
        stages="${GRIP_FIT_STAGES:-1 2}"
        { if [[ "$stages" == *1* ]]; then echo "== stage 1: grip points (points within 20 cm of a grip weigh 1, the rest 0.1)"
          fenced ~/venvs/fabric_ros/bin/python "$here/grip_point_search.py" "$run" "${common[@]}" --kinds down,in,side \
              --step 0.02 --min-step 0.005 --near-m 0.2 --far-weight 0.1 --out "$run/grip_fit/grips" "$@" || exit 1; fi
          if [[ "$stages" == *2* ]]; then echo "== stage 2: stretch with the fitted grips held (whole sheet)"
          fenced ~/venvs/fabric_ros/bin/python "$here/grip_point_search.py" "$run" "${common[@]}" --kinds "" --start \
              --material stretch --material-step 0.25 --fix-from "$run/grip_fit/grips/result.json" \
              --out "$run/grip_fit/material" "$@"; fi; } 2>&1 | tee -a "$run/grip_fit.log" ;;
    fingers)   # fingers <blue|silver> close|open: the driver's finger action, run on the robot's helper. BYPASSES the
               # command guard and the deadman (the guarded way: deadman press in Fabric Follow closes them); for a
               # person alone at the sheet after a session restart opened them (user, 2026-12-09). Corner in first.
        r="${1:?fingers <blue|silver> close|open}"; what="${2:?fingers <robot> close|open}"
        case "$r" in blue|silver) ;; *) echo "robot must be blue or silver" >&2; exit 2 ;; esac
        case "$what" in close) v=6800 ;; open) v=0 ;; *) echo "close or open" >&2; exit 2 ;; esac
        echo "$r fingers -> $what ($v)"
        timeout 40 scripts/hw/lab.sh session "$r" exec ros2 action send_goal "/oarbot_$r/kinova/j2n6s300_driver/finger_positions" \
            kinova_msgs/action/SetFingersPosition "'{fingers: {finger1: $v.0, finger2: $v.0, finger3: $v.0}}'" 2>&1 | grep -v QSocket | grep -E "accepted|rejected|status|finger" | tail -6
        timeout 30 scripts/hw/lab.sh session "$r" exec timeout 5 ros2 topic echo --once "/oarbot_$r/kinova/j2n6s300_driver/out/finger_position" 2>&1 | grep finger | tr '\n' ' '; echo ;;
    fit-revert)   # undo one fit-apply: its three cell files back from <run>/fit_apply/cell_before (material.txt and
                  # estimator.yaml are not touched by fit-apply, so they stay)
        run="${1:?fit-revert <warmup_run_dir>}"; run="${run%/}"; b="$run/fit_apply/cell_before"
        if [ -n "$(twin_pids)" ]; then echo "A twin (compute launch) is running: stop it first" >&2; exit 1; fi
        for f in calibration.yaml fusion.yaml twin.yaml; do [ -f "$b/$f" ] || { echo "missing $b/$f" >&2; exit 1; }; done
        for f in calibration.yaml fusion.yaml twin.yaml; do cp "$b/$f" "$repo/experiments/hardware/cell/$f"; done
        echo "fit of $(basename "$run") reverted: cell calibration.yaml, fusion.yaml, twin.yaml from $b"
        echo "$(date '+%F %T') fit-revert $run" >> "$run/fit_apply/reverted.txt" ;;
    fit-apply)
        run="${1:?fit-apply <warmup_run_dir>}"; run="${run%/}"
        if [ -n "$(twin_pids)" ]; then echo "A twin (compute launch) is running: stop it first" >&2; exit 1; fi
        name="$(basename "$(dirname "$run")")_$(basename "$run")"; bag="/home/taha/fabric_hw_data/$name/bag"
        [ -d "$bag" ] || { echo "no saved bag for $run ($bag): fabric_run.sh save it first" >&2; exit 1; }
        read -r cx cy ss it <<< "$(python3 -c "import yaml; s=yaml.safe_load(open('$repo/experiments/hardware/cell/twin.yaml'))['sheet']; print(s['cells_x'], s['cells_y'], s['substeps'], s['iterations'])")"
        mkdir -p "$run/fit_apply/cell_before" && cp "$repo"/experiments/hardware/cell/{twin,fusion,calibration}.yaml "$run/fit_apply/cell_before/"
        # Stretch accepted within FIT_MAX_DECADES of twin.yaml (default 0.5 = x0.3-x3); on a distorted cell (E5) 1.5, and the
        # search widened to cover it (a x10 or x0.1 start must be correctable).
        range=(-2.5 0.5); max_dec="${FIT_MAX_DECADES:-0.5}"
        if [ -f "$repo/experiments/hardware/cell/distortion.txt" ]; then range=(-2.5 1.5); max_dec="${FIT_MAX_DECADES:-1.5}"
            echo "Cell distorted ($(sed -n 's/^spec=//p' "$repo/experiments/hardware/cell/distortion.txt")): stretch searched over x10^${range[0]}-x10^${range[1]}, accepted within ${max_dec} decades"; fi
        # FIT_RANGE="lo hi" (log10 of the stretch scale; 2026-12-06): a second sheet may lie outside -2.5..0.5 (x0.003-x3)
        if [ -n "${FIT_RANGE:-}" ]; then read -r -a range <<< "$FIT_RANGE"
            [ "${#range[@]}" = 2 ] || { echo "FIT_RANGE must be two log10 bounds, e.g. FIT_RANGE=\"-1.5 1.5\"" >&2; exit 1; }
            echo "stretch searched over x10^${range[0]}-x10^${range[1]} (FIT_RANGE), accepted within ${max_dec} decades (FIT_MAX_DECADES)"; fi
        echo "== fit at the twin's numerics: ${cx}x${cy}, ${ss}x${it}"
        "$0" static-fit "$run" --override cells_x=$cx cells_y=$cy substeps=$ss iterations=$it --tag fit_apply --bend \
            --stretch-range "${range[@]}" || exit 1
        offline_env
        ~/venvs/fabric_ros/bin/python - "$run" "$repo/experiments/hardware/cell/twin.yaml" "$max_dec" <<'PY' || exit 1
import json, math, re, sys
from pathlib import Path
run, twin, max_dec = Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3])
r = json.loads((run / 'fit_apply/result.json').read_text())
# grip-apply reads grip_point_search's format
(run / 'fit_apply/grips_for_apply.json').write_text(json.dumps(dict(run=str(run.resolve()), window=r['window'],
    names=r['grips']['names'], calibrated=r['grips']['values'])))
scale = float(r['stretch_scale'])
text = twin.read_text()
m = re.search(r'\n  stretch: \[([0-9.e+-]+), ([0-9.e+-]+), ([0-9.e+-]+)\]', text)
weft, warp, shear = (float(x) for x in m.groups())
if abs(math.log10(scale)) > max_dec:
    print(f'stretch x{scale:.3f} relative to twin.yaml is outside x{10**-max_dec:.2g}-x{10**max_dec:.2g}: NOT applied '
          f'(check the fit; the twin keeps {weft:g})')
else:
    new = f'\n  stretch: [{weft*scale:.1f}, {warp*scale:.1f}, {shear:g}]'
    twin.write_text(text[:m.start()] + new + text[m.end():])
    print(f'twin.yaml stretch weft/warp {weft:g} -> {weft*scale:.1f} (x{scale:.3f}, fitted on {run.name})')
# Bending (stage 3, hand-cue motion): written only when identified on both sides; otherwise the measured value stays
# and the verdict and the 1 mm range are reported (2026-11-21: the warm-up gave only a weak upper bound).
b = r.get('bend')
if b:
    lo, hi = b['consistent_log10']
    text = twin.read_text()
    m = re.search(r'\n  bend: \[([0-9.e+-]+), ([0-9.e+-]+), ([0-9.e+-]+)\]', text)
    vals = [float(x) for x in m.groups()]
    if b['identified'] or b.get('start_excluded'):
        s = float(b['bend_scale'])
        twin.write_text(text[:m.start()] + '\n  bend: [' + ', '.join(f'{v*s:.3g}' for v in vals) + ']' + text[m.end():])
        print(f'twin.yaml bending x{s:.3f}: {vals[0]:g} -> {vals[0]*s:.3g} N m ({b["verdict"]}; start {b.get("start_minus_best_mm")} mm '
              f'above the best; within 1 mm: x{10**lo:.3g}-x{10**hi:.3g})')
    else:
        print(f'bending kept at {vals[0]:g} N m: {b["verdict"]} from this warm-up (within 1 mm of the best: '
              f'x{10**lo:.3g}-x{10**hi:.3g} of twin.yaml)')
PY
        echo "== grip offsets into the cell (added to the ones the run was recorded with)"
        "$0" grip-apply "$run/fit_apply/grips_for_apply.json" --bag "$bag" --write
        echo "Cell files before: $run/fit_apply/cell_before (revert = copy back). The next twin start uses the fit." ;;
    cell-distort)
        # E5 (2026-11-21): a deliberately wrong twin, to measure what the warm-up (grip fit, stretch, bending) recovers.
        # Only twin.yaml (stretch, bend) and fusion.yaml (hand grip points) change; the next go / warmup-twin uses them.
        marker="$repo/experiments/hardware/cell/distortion.txt"
        if [ "${1:-show}" = show ]; then [ -f "$marker" ] && cat "$marker" || echo "cell not distorted"; exit 0; fi
        [ -f "$marker" ] && { echo "cell already distorted:"; cat "$marker"; echo "fabric_run.sh cell-restore first"; exit 1; } >&2
        [ -n "$(twin_pids)" ] && echo "note: a twin is running; it keeps its configuration until restarted" >&2
        backup="$repo/experiments/hardware/sessions/$(date +%F)_distort/$(date +%H%M%S)_$(echo "$*" | tr ' =' '_-')"
        mkdir -p "$backup/cell_before" && cp "$repo"/experiments/hardware/cell/{twin,fusion,calibration}.yaml "$backup/cell_before/"
        python3 - "$repo/experiments/hardware/cell" "$@" <<'PY' || { rm -rf "$backup"; exit 1; }
import json, re, sys
from pathlib import Path
cell, args = Path(sys.argv[1]), sys.argv[2:]
spec = {}
for a in args:
    k, _, v = a.partition('=')
    if k not in ('stretch', 'bend', 'hands') or not v:
        sys.exit(f'cell-distort: {a!r}: use stretch=SCALE, bend=SCALE, hands=METRES_HIGHER')
    spec[k] = float(v)
if not spec:
    sys.exit('cell-distort: nothing to distort (stretch=10, bend=30, hands=0.03)')
for k in ('stretch', 'bend'):
    if k in spec and not 1e-3 <= spec[k] <= 1e3:
        sys.exit(f'cell-distort: {k} scale {spec[k]} outside x0.001-x1000')
if 'hands' in spec and abs(spec['hands']) > .1:
    sys.exit('cell-distort: hands offset over 10 cm')
text = (cell / 'twin.yaml').read_text()
for key, i in (('stretch', 2), ('bend', 3)):     # stretch: weft and warp only (shear is the third, not fitted)
    if key not in spec:
        continue
    m = re.search(rf'\n  {key}: \[([0-9.e+-]+), ([0-9.e+-]+), ([0-9.e+-]+)\]', text)
    vals = [float(x) for x in m.groups()]
    new = [v*spec[key] if j < i else v for j, v in enumerate(vals)]
    text = text[:m.start()] + f'\n  {key}: [' + ', '.join(f'{v:.4g}' for v in new) + ']' + text[m.end():]
    print(f'twin.yaml {key}: {vals} -> {[float(f"{v:.4g}") for v in new]} (x{spec[key]:g})')
(cell / 'twin.yaml').write_text(text)
if 'hands' in spec:      # world_grip_offset_m: left xyz, right xyz; +z = up
    fusion = (cell / 'fusion.yaml').read_text()
    m = re.search(r'(world_grip_offset_m: )(\[[^\]]*\])', fusion)
    off = json.loads(m.group(2))
    off[2] += spec['hands']; off[5] += spec['hands']
    (cell / 'fusion.yaml').write_text(fusion[:m.start(2)] + '[' + ', '.join(f'{v:.4g}' for v in off) + ']' + fusion[m.end(2):])
    print(f'fusion.yaml world_grip_offset_m: both hands {spec["hands"]*100:+.1f} cm in z (higher) -> {off}')
PY
        { echo "spec=$*"; echo "since=$(date '+%F %T')"; echo "backup=$backup/cell_before"; } > "$marker"
        cp "$marker" "$backup/distortion.txt"
        echo "Cell DISTORTED ($*); backup $backup/cell_before. Next go/warm-up uses it; fabric_run.sh cell-restore to undo." ;;
    closed-fingers)
        ( ros_env
          if [ -n "${1:-}" ]; then timeout -s INT "$1" ros2 run fabric_cell closed_fingers; else ros2 run fabric_cell closed_fingers; fi ) ;;
    cell-restore)
        marker="$repo/experiments/hardware/cell/distortion.txt"
        [ -f "$marker" ] || { echo "cell not distorted (no $marker)"; exit 0; }
        backup="$(sed -n 's/^backup=//p' "$marker")"
        [ -f "$backup/twin.yaml" ] && [ -f "$backup/fusion.yaml" ] && [ -f "$backup/calibration.yaml" ] || { echo "backup missing: $backup" >&2; exit 1; }
        mkdir -p "$backup/../cell_at_restore" && cp "$repo"/experiments/hardware/cell/{twin,fusion,calibration}.yaml "$backup/../cell_at_restore/"
        cp "$backup"/{twin,fusion,calibration}.yaml "$repo/experiments/hardware/cell/"
        echo "restored=$(date '+%F %T')" >> "$backup/../distortion.txt"; rm -f "$marker"
        echo "Cell restored from $backup (the distorted/fitted cell kept in $(dirname "$backup")/cell_at_restore)."
        git -C "$repo" status --short experiments/hardware/cell ;;
    grip-check)
        # Held-out check of a warm-up's grip fit: recorded vs fitted grips (and hands / robots alone) on the still hold and
        # on the hand-cue motion (scripts/hw/grip_check.py -> <run>/fit_apply/grip_check.json)
        if [ -n "$(twin_pids)" ]; then echo "A twin (compute launch) is running: stop it first" >&2; exit 1; fi
        offline_env
        fenced ~/venvs/fabric_ros/bin/python "$here/grip_check.py" "${1:?grip-check <warmup_run>}" "${@:2}" ;;
    static-fit)
        if [ -n "$(twin_pids)" ]; then echo "A twin (compute launch) is running: stop it first" >&2; exit 1; fi
        offline_env
        pgrep -f nvidia-cuda-mps-control >/dev/null || { nvidia-cuda-mps-control -d && echo "MPS started"; }
        fenced ~/venvs/fabric_ros/bin/python "$here/static_fit.py" "$@" ;;
    grip-search) offline_env; fenced ~/venvs/fabric_ros/bin/python "$here/grip_point_search.py" "${1:?grip-search <run_dir> --out <dir>}" "${@:2}" ;;
    deploy-helpers)
        git fetch -q fork; echo "deploying fork/jazzy-platform-hardening $(git rev-parse --short fork/jazzy-platform-hardening) to both helpers"
        for r in blue silver; do
            ( scripts/hw/lab.sh session "$r" stop >/dev/null 2>&1; scripts/hw/lab.sh setup "$r" > "$state/deploy_$r.log" 2>&1
              echo "$r: $(grep -E '^Deployed|Failed|failed' "$state/deploy_$r.log" | tail -1)" ) &
        done
        wait
        "$here/cell_up.sh"
        echo "Now: fabric_run.sh perception 3600; fabric_run.sh bridges start; fabric_run.sh check" ;;
    *) sed -n '2,/^set -uo/p' "$0" | sed '$d'; exit 2 ;;
esac
exit
}
