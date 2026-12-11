#!/usr/bin/env bash
# SAM shadow trial on sheet B (lab log 2026-12-08): SAM 2.1 Tiny masks from all three cameras feed a SHADOW twin +
# estimator. Robot commands are never published: the twin runs with commands false and every command route is
# remapped to /fabric/sam_shadow/... (scripts/hw/sam_shadow.launch.py). No arm moves; the deadman is not used
# (a deadman press aborts the trial).
#
#   scripts/hw/sam_shadow_trial.sh [seconds=30] [max_age=0.35]
#
# Steps: read-only stream check -> stage relay + observation adapter on NUC/Blue/Silver (/dev/shm, transient
# user units fabric-sam-shadow-relay / fabric-sam-observation-shadow) -> shadow compute -> SAM warm-up ->
# operator holds sheet B open, Enter -> fresh initial images, prompts from PROMPTS (default: the 22:53 trial's, which tracked with zero empty masks) ->
# live trial with spoken cues -> collect host logs, stop everything, check no command publishers -> summary.
# max_age 0.35 s is the user-approved SHADOW value (normal perception stays 0.25 s).
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd -- "$here/../.." && pwd)"
seconds="${1:-30}"; max_age="${2:-0.35}"
prompts="${PROMPTS:-$repo/experiments/hardware/sessions/2026-12-08_sheet_B_silver_latency/profile_223715/live_225300/prompts.json}"
sam_deps="${SAM_DEPS:-$HOME/.local/share/fabric_sam2}"
warm_capture="$repo/experiments/hardware/sessions/2026-12-08_sheet_B_sam_tracking/fresh_212519"
py=/home/taha/venvs/newton_env/bin/python
out="$repo/experiments/hardware/sessions/$(date +%F)_sheet_B_sam_shadow/live_$(date +%H%M%S)"
tag="sam_shadow_$(date +%Y%m%d_%H%M%S)"; remote="/dev/shm/$tag"
declare -A HOST=([nuc]=nuc@192.168.1.90 [blue]=oarbot_blue@192.168.1.71 [silver]=oarbot_silver@192.168.1.110)
declare -A CAMERA=([nuc]=overhead [blue]=blue_wrist [silver]=silver_wrist)
UNITS="fabric-sam-shadow-relay fabric-sam-observation-shadow"

# shellcheck source=lab_ssh.sh
source "$here/lab_ssh.sh"; lab_ssh_setup
ros_env() {
    set +u; source "$here/laptop_env.sh" >/dev/null 2>&1
    export PYTHONDONTWRITEBYTECODE=1 TQDM_DISABLE=1 WARP_CACHE_PATH=/tmp/oarbots-fabric-audit-gpu
    export PYTHONPATH="$repo/src/fabric_state_estimator:$repo/src/human_hand_tracking:$repo/src/fabric_sim_cell:${PYTHONPATH:-}"
}
say() { echo "== $*"; spd-say -r -10 "$*" >/dev/null 2>&1 || true; }
streams() { ( ros_env; timeout 90 python3 "$here/preflight.py" ) > "$1" 2>&1; }

for f in "$prompts" "$sam_deps/sam2.1_hiera_tiny.pt" "$py" "$warm_capture/overhead/rgb/000000.jpg"; do
    [ -e "$f" ] || { echo "Missing $f" >&2; exit 1; }; done
mkdir -p "$out"; cp "$prompts" "$out/prompts.json"
echo "Trial folder: $out"
printf '{"seconds": %s, "observation_max_age_sec": %s, "commands": false, "prompts_from": "%s"}\n' \
    "$seconds" "$max_age" "$prompts" > "$out/scope.json"

echo "== 1/6 Stream check (read-only)"
streams "$out/before_preflight.txt" || true
grep -v '^FIX ' "$out/before_preflight.txt"
if grep -q '^FIX ' "$out/before_preflight.txt"; then
    echo "Something is down. Fix it first: scripts/hw/fabric_run.sh preflight" >&2; exit 1; fi
"$LAB_SSH" "${HOST[silver]}" 'systemctl --user is-active fabric-camera-recovery 2>/dev/null; sha256sum ~/fabric_ws/install/azure_kinect_ros_driver/lib/azure_kinect_ros_driver/node' \
    > "$out/silver_camera_driver.txt" 2>&1 || true
echo "  Silver camera: $(head -1 "$out/silver_camera_driver.txt") ($(cut -c1-12 < <(sed -n 2p "$out/silver_camera_driver.txt")))"

# Shadow cell: the estimator reads the SAM observations instead of the colour-threshold ones.
cp -r "$repo/experiments/hardware/cell" "$out/cell"
sed -i -e 's#/oarbot_blue/azure_kinect/fabric/observations#/fabric/sam_shadow/blue_wrist/observations#' \
       -e 's#/nuc/fabric/observations#/fabric/sam_shadow/overhead/observations#' \
       -e 's#/oarbot_silver/azure_kinect/fabric/observations#/fabric/sam_shadow/silver_wrist/observations#' "$out/cell/estimator.yaml"
[ "$(grep -c '/fabric/sam_shadow/.*/observations' "$out/cell/estimator.yaml")" = 3 ] || { echo "estimator.yaml: SAM sources not set" >&2; exit 1; }
mkdir -p "$out/scripts"; cp "$here"/{sam2_live_shadow.py,sam2_stream.py,sam_observation.py,sam_observation_core.py,sam_rgb_relay.py,sam_shadow.launch.py} "$out/scripts/"
sha256sum "$out/scripts/"* > "$out/script_hashes.txt"

pids=()
cleanup() {
    set +e
    echo "== Cleanup"
    for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done
    sleep 5; for p in "${pids[@]}"; do kill -9 "$p" 2>/dev/null; done
    for m in nuc blue silver; do
        c="${CAMERA[$m]}"
        "$LAB_SSH" "${HOST[$m]}" "systemctl --user stop $UNITS 2>/dev/null; sleep 1
            cat $remote/observations.jsonl" > "$out/adapter_$c.jsonl" 2>/dev/null
        for s in rejected.jsonl summary.json; do
            "$LAB_SSH" "${HOST[$m]}" "cat $remote/observations.$s" > "$out/adapter_$c.$s" 2>/dev/null; done
        "$LAB_SSH" "${HOST[$m]}" "cat $remote/*.log; cat $remote/relay.jsonl" > "$out/host_$c.log" 2>/dev/null
        "$LAB_SSH" "${HOST[$m]}" "systemctl --user is-active $UNITS 2>/dev/null; rm -rf $remote" > "$out/cleanup_$c.txt" 2>&1
    done
}
trap cleanup EXIT
trap 'exit 130' INT TERM

echo "== 2/6 Relay + SAM observation adapter on each camera host"
for m in nuc blue silver; do
    c="${CAMERA[$m]}"
    tar -cf - -C "$out/scripts" sam_rgb_relay.py sam_observation.py sam_observation_core.py -C "$repo/experiments/hardware" cell |
        "$LAB_SSH" "${HOST[$m]}" "mkdir -p $remote && tar -xf - -C $remote"
    "$LAB_SSH" "${HOST[$m]}" "systemctl --user stop $UNITS 2>/dev/null; systemctl --user reset-failed $UNITS 2>/dev/null
        systemd-run --user --quiet --collect --unit=fabric-sam-shadow-relay -p StandardOutput=append:$remote/relay.log -p StandardError=append:$remote/relay.log \
            bash ~/fabric_ws/scripts/hw/fabric_session.sh exec python3 $remote/sam_rgb_relay.py --camera $c --seconds 1200 --cell-dir $remote/cell --out $remote/relay.jsonl
        systemd-run --user --quiet --collect --unit=fabric-sam-observation-shadow -p StandardOutput=append:$remote/adapter.log -p StandardError=append:$remote/adapter.log \
            bash ~/fabric_ws/scripts/hw/fabric_session.sh exec python3 $remote/sam_observation.py --camera $c --cell-dir $remote/cell --out $remote/observations.jsonl --seconds 1200 --max-age $max_age --rgb-source glove-mask"
    echo "  $m ($c) started"
done
sleep 8
for m in nuc blue silver; do
    st="$("$LAB_SSH" "${HOST[$m]}" "systemctl --user is-active $UNITS" 2>&1 | tr '\n' ' ')"
    echo "  $m: $st"; [[ "$st" == "active active " ]] || { echo "$m services not running" >&2; exit 1; }
done

echo "== 3/6 Shadow twin + estimator (commands false, command routes remapped)"
( ros_env; exec ros2 launch "$here/sam_shadow.launch.py" cell_dir:="$out/cell" ) > "$out/compute.log" 2>&1 &
compute=$!; pids+=($compute)
echo "  (the launch file is run from scripts/hw: it finds compute.launch.py relative to itself)"
for _ in $(seq 1 60); do   # wait for the shadow estimator node; a dead launch ends the wait
    kill -0 $compute 2>/dev/null || { tail -5 "$out/compute.log" >&2; echo "Shadow compute launch died" >&2; exit 1; }
    ( ros_env; ros2 node list 2>/dev/null ) | grep -qx /fabric_state_estimator && break; sleep 2
done
sleep 5
( ros_env
  for r in blue silver; do echo "/oarbot_$r/fabric_cbf/cmd_world"; ros2 topic info "/oarbot_$r/fabric_cbf/cmd_world"; done
  ros2 node info /fabric_state_estimator ) > "$out/graph_isolation.txt" 2>&1 || true
if grep -q 'Publisher count: [1-9]' "$out/graph_isolation.txt"; then echo "A robot command topic has a publisher: abort" >&2; exit 1; fi
[ "$(grep -c '/fabric/sam_shadow/.*/observations' "$out/graph_isolation.txt")" = 3 ] || { echo "Shadow estimator not subscribed to SAM (see $out/graph_isolation.txt)" >&2; exit 1; }
echo "  no publishers on either robot command topic; shadow estimator reads SAM"

echo "== 4/6 SAM warm-up (about a minute)"
( ros_env; export PYTHONPATH="$sam_deps/deps:$sam_deps/source:${PYTHONPATH:-}"
  exec "$py" "$out/scripts/sam2_live_shadow.py" --initial "$out/initial" --prompts "$out/prompts.json" --out "$out/tracking" \
    --warmup-capture "$warm_capture" --start-file "$out/GO" --observation-inputs sam_shadow --protocol latency \
    --seconds "$seconds" --spoken-cues ) > "$out/live.log" 2>&1 &
live=$!; pids+=($live)
for _ in $(seq 1 240); do grep -q '^WAITING FOR' "$out/live.log" && break; kill -0 $live 2>/dev/null || break; sleep 1; done
grep -q '^WAITING FOR' "$out/live.log" || { tail -20 "$out/live.log" >&2; echo "SAM warm-up failed" >&2; exit 1; }

echo "== 5/6 Operator (hands-free: spoken cues, no key presses; the operator is holding the sheet)"
# SAM's prompts (box, green = sheet, red = not sheet) are fixed pixel positions on the first images. 23:53 trial: the
# first images were taken before the sheet was up in the wrist views, so Silver tracked the floor all run. So: spoken
# lead time and countdown, capture, prompts drawn on the fresh images, and the run starts only after someone at the
# laptop checks that picture: echo y > <trial>/CONFIRM (start) or echo n > <trial>/CONFIRM (capture again).
overlay() {  # overlay <prompts.json> <image dir> <out.jpg>
    "$py" - "$@" <<'EOF'
import json, sys
from PIL import Image, ImageDraw
p = json.load(open(sys.argv[1])); out = Image.new('RGB', (1920, 360))
for i, c in enumerate(('overhead', 'blue_wrist', 'silver_wrist')):
    im = Image.open(f'{sys.argv[2]}/{c}.jpg').convert('RGB'); d = ImageDraw.Draw(im); q = p[c]
    d.rectangle(q['box'], outline=(255, 255, 0), width=8)
    for (x, y), l in zip(q['points'], q['labels']):
        d.ellipse((x-18, y-18, x+18, y+18), fill=(0, 255, 0) if l else (255, 0, 0))
    out.paste(im.resize((640, 360)), (i*640, 0))
out.save(sys.argv[3])
EOF
}
overlay "$prompts" "$(dirname "$prompts")/initial" "$out/prompts_reference.jpg" || true
echo "   Reference (how the sheet was held when these prompts were made): $out/prompts_reference.jpg"
lead=20
while :; do
    say "SAM ready. Hold sheet B up and open, between both gloves, facing both robots, glove tags visible. First picture in $lead seconds."
    sleep $(( lead - 4 )); for n in 3 2 1; do spd-say "$n" >/dev/null 2>&1; echo "   $n"; sleep 1; done
    rm -rf "$out/initial" "$out/CONFIRM"
    ( ros_env; export PYTHONPATH="$sam_deps/deps:$sam_deps/source:${PYTHONPATH:-}"
      "$py" "$out/scripts/sam2_live_shadow.py" --prepare --out "$out/initial" ) > "$out/initial.log" 2>&1 ||
        { cat "$out/initial.log" >&2; echo "Initial images not captured" >&2; exit 1; }
    overlay "$out/prompts.json" "$out/initial" "$out/prompts_on_initial.jpg"
    say "Picture taken. Keep holding still while it is checked."
    echo "   CHECK $out/prompts_on_initial.jpg  (all three views: green on the sheet, red off it)"
    echo "   then: echo y > $out/CONFIRM   to start,   echo n > $out/CONFIRM   to capture again"
    for _ in $(seq 1 240); do [ -s "$out/CONFIRM" ] && break; sleep 0.5; done
    ok="$(cat "$out/CONFIRM" 2>/dev/null || true)"
    case "$ok" in y*) break ;; n*) lead=10; say "Not right yet. Adjust the sheet, as in the reference picture." ;;
        *) say "No confirmation. Trial cancelled. You can put the sheet down."; echo "No confirmation within 2 min" >&2; exit 1 ;; esac
done
touch "$out/GO"
echo "   Started: ${seconds} s, follow the spoken cues"
wait $live || { tail -20 "$out/live.log" >&2; echo "Live trial failed" >&2; exit 1; }
say "Trial finished. You can relax."

echo "== 6/6 Results"
cleanup; trap - EXIT
streams "$out/after_preflight.txt" || true
echo "  after: $(grep -c '^  OK  ' "$out/after_preflight.txt")/20 streams OK"
( ros_env; "$py" "$here/sam_shadow_analyse.py" "$out" ) > "$out/analysis.txt" 2>&1 || { tail -5 "$out/analysis.txt"; }
"$py" - "$out/summary.json" <<'EOF' || true
import json, sys
s = json.load(open(sys.argv[1]))
print(f"  safety events: {s['safety_events'] or 'none'}")
for c, e in s['cameras'].items():
    print(f"  {c:13s} masks {e['masks']:4d} ({e['mask_hz']:.2f} Hz, {e['empty']} empty)  accepted {e['accepted_observations']:4d}"
          f" = {100*e['acceptance_fraction']:5.1f} %  ({e['observation_hz']:.2f} Hz)  age p50/p95 {e['publication_age_ms_p50_p95']} ms")
EOF
echo "Folder: $out"
