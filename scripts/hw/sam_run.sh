#!/usr/bin/env bash
# SAM 2.1 segmentation for real runs (sheet B, carbon: the colour threshold misses it; user 2026-12-09: "SAM is good
# enough, just use it"). fabric_run.sh twin / go / warmup-twin call this by themselves when the cell's estimator.yaml
# reads /fabric/sam_shadow/<camera>/observations (topic names kept from the shadow tests). Gloves still come from the
# normal perception.
#
#   scripts/hw/sam_run.sh start <run_dir>   relay + observation adapter on NUC/Blue/Silver, SAM tracker on the laptop
#                                           GPU, hands-free first images: spoken lead + countdown, prompts drawn on
#                                           the fresh images, checked AUTOMATICALLY (sam_prompt_check.py; no one at
#                                           the laptop): fail -> spoken cue and a new picture, 6 tries
#                                           Returns with SAM tracking; SAM keeps running.
#   scripts/hw/sam_run.sh check <run_dir>   after the twin launch is up (it publishes the world frame the adapters
#                                           need): waits up to 90 s for SAM observations from all three cameras
#   scripts/hw/sam_run.sh stop [run_dir]    stop the tracker and host services, collect their logs into <run_dir>/sam
#   scripts/hw/sam_run.sh install           SAM 2.1 source (pinned commit), its pure-Python deps and the Tiny checkpoint
#                                           (sha256 checked) into $SAM_DEPS. Was /tmp/sheet_b_sam2 until a reboot wiped
#                                           it (2026-12-09 08:53); now ~/.local/share/fabric_sam2, kept across reboots.
#
# SAM_CHECK_ARGS: extra sam_prompt_check.py options, DRY RUNS ONLY (e.g. "--min-score 0 --min-fill 0" with no sheet held).
# SAM_MAX_AGE (default 0.35 s): observation age limit. The normal colour pipeline uses 0.25 s; SAM's are 255-320 ms
# old (live_235806), so 0.25 s would reject most. 0.35 s approved for the shadow tests, used for runs since 2026-12-09.
# SAM_PROMPTS: prompts file (default: the 22:53 trial's, checked again on fresh images at 23:58 at the start pose).
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd -- "$here/../.." && pwd)"
state="${XDG_RUNTIME_DIR:-/tmp}/fabric_lab"; mkdir -p "$state"
max_age="${SAM_MAX_AGE:-0.35}"
prompts="${SAM_PROMPTS:-$repo/experiments/hardware/sessions/2026-12-08_sheet_B_silver_latency/profile_223715/live_225300/prompts.json}"
sam_deps="${SAM_DEPS:-$HOME/.local/share/fabric_sam2}"
sam_commit=2b90b9f5ceec907a1c18123530e92e794ad901a4
sam_ckpt_sha=7402e0d864fa82708a20fbd15bc84245c2f26dff0eb43a4b5b93452deb34be69
warm_capture="$repo/experiments/hardware/sessions/2026-12-08_sheet_B_sam_tracking/fresh_212519"
py=/home/taha/venvs/newton_env/bin/python
declare -A HOST=([nuc]=nuc@192.168.1.90 [blue]=oarbot_blue@192.168.1.71 [silver]=oarbot_silver@192.168.1.110)
declare -A CAMERA=([nuc]=overhead [blue]=blue_wrist [silver]=silver_wrist)
UNITS="fabric-sam-shadow-relay fabric-sam-observation-shadow"
remote=/dev/shm/sam_run

# shellcheck source=lab_ssh.sh
source "$here/lab_ssh.sh"; lab_ssh_setup
ros_env() {
    set +u; source "$here/laptop_env.sh" >/dev/null 2>&1
    export PYTHONDONTWRITEBYTECODE=1 TQDM_DISABLE=1
}
say() { echo "== SAM: $*"; spd-say -r -10 "$*" >/dev/null 2>&1 || true; }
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

stop_sam() {
    local run="${1:-$(cat "$state/sam_run_dir" 2>/dev/null)}" pid owner
    set +e
    # One SAM at a time, shared state: a stop for run X must not stop the SAM of a newer run Y (9 Dec 09:20: an
    # orphaned start of a Ctrl-C'd warm-up timed out and stopped the next run's SAM).
    owner="$(cat "$state/sam_run_dir" 2>/dev/null)"
    if [ -n "${1:-}" ] && [ -n "$owner" ] && [ "$(realpath -m "$1")" != "$(realpath -m "$owner")" ]; then
        echo "SAM belongs to $owner, not $1: left running"; return 0; fi
    pid="$(cat "$state/sam_tracker.pid" 2>/dev/null)"
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
        kill -INT "$pid"; for _ in $(seq 20); do kill -0 "$pid" 2>/dev/null || break; sleep 0.5; done
        kill -0 "$pid" 2>/dev/null && kill -9 "$pid"
    fi
    rm -f "$state/sam_tracker.pid"
    for m in nuc blue silver; do
        c="${CAMERA[$m]}"
        "$LAB_SSH" "${HOST[$m]}" "systemctl --user stop $UNITS 2>/dev/null; true" >/dev/null 2>&1
        if [ -n "$run" ] && [ -d "$run/sam" ]; then
            "$LAB_SSH" "${HOST[$m]}" "cat $remote/observations.jsonl" > "$run/sam/adapter_$c.jsonl" 2>/dev/null
            for s in rejected.jsonl summary.json; do
                "$LAB_SSH" "${HOST[$m]}" "cat $remote/observations.$s" > "$run/sam/adapter_$c.$s" 2>/dev/null; done
            "$LAB_SSH" "${HOST[$m]}" "cat $remote/relay.log $remote/adapter.log" > "$run/sam/host_$c.log" 2>/dev/null
        fi
        "$LAB_SSH" "${HOST[$m]}" "rm -rf $remote" >/dev/null 2>&1
    done
    echo "SAM stopped${run:+ (logs in $run/sam)}"
}

start_sam() {
    local run="${1:?sam_run.sh start <run_dir>}" out live lead ok
    out="$run/sam"; mkdir -p "$out"; echo "$run" > "$state/sam_run_dir"
    for f in "$prompts" "$sam_deps/sam2.1_hiera_tiny.pt" "$py" "$warm_capture/overhead/rgb/000000.jpg"; do
        [ -e "$f" ] || { echo "SAM: missing $f (run: scripts/hw/sam_run.sh install)" >&2; return 1; }; done
    stop_sam "" >/dev/null 2>&1 || true   # anything left from before
    cp "$prompts" "$out/prompts.json"
    printf 'max_age %s\nprompts %s\n' "$max_age" "$prompts" > "$out/settings.txt"

    echo "== SAM 1/4 relay + observation adapter on each camera host (age limit $max_age s)"
    for m in nuc blue silver; do
        c="${CAMERA[$m]}"
        tar -cf - -C "$here" sam_rgb_relay.py sam_observation.py sam_observation_core.py -C "$repo/experiments/hardware" cell |
            "$LAB_SSH" "${HOST[$m]}" "rm -rf $remote; mkdir -p $remote && tar -xf - -C $remote"
        "$LAB_SSH" "${HOST[$m]}" "systemctl --user stop $UNITS 2>/dev/null; systemctl --user reset-failed $UNITS 2>/dev/null
            systemd-run --user --quiet --collect --unit=fabric-sam-shadow-relay -p StandardOutput=append:$remote/relay.log -p StandardError=append:$remote/relay.log \
                bash ~/fabric_ws/scripts/hw/fabric_session.sh exec python3 $remote/sam_rgb_relay.py --camera $c --seconds 7200 --cell-dir $remote/cell
            systemd-run --user --quiet --collect --unit=fabric-sam-observation-shadow -p StandardOutput=append:$remote/adapter.log -p StandardError=append:$remote/adapter.log \
                bash ~/fabric_ws/scripts/hw/fabric_session.sh exec python3 $remote/sam_observation.py --camera $c --cell-dir $remote/cell --out $remote/observations.jsonl --seconds 7200 --max-age $max_age --rgb-source glove-mask"
    done
    sleep 8
    for m in nuc blue silver; do
        ok="$("$LAB_SSH" "${HOST[$m]}" "systemctl --user is-active $UNITS" 2>&1 | tr '\n' ' ')"
        [[ "$ok" == "active active " ]] || { echo "SAM: $m services not running ($ok):" >&2
            "$LAB_SSH" "${HOST[$m]}" "tail -5 $remote/relay.log $remote/adapter.log" >&2; return 1; }
    done

    echo "== SAM 2/4 tracker warm-up on the laptop GPU (about a minute)"
    rm -f "$out/GO" "$out/CONFIRM"
    ( ros_env; export PYTHONPATH="$sam_deps/deps:$sam_deps/source:${PYTHONPATH:-}"
      exec setsid "$py" "$here/sam2_live_shadow.py" --initial "$out/initial" --prompts "$out/prompts.json" --out "$out/tracking" \
        --warmup-capture "$warm_capture" --start-file "$out/GO" --observation-inputs sam_shadow --protocol run --seconds 7200 --checkpoint "$sam_deps/sam2.1_hiera_tiny.pt" \
    ) > "$out/tracker.log" 2>&1 < /dev/null &
    live=$!; echo "$live" > "$state/sam_tracker.pid"
    for _ in $(seq 1 240); do grep -q '^WAITING FOR' "$out/tracker.log" && break; kill -0 $live 2>/dev/null || break; sleep 1; done
    grep -q '^WAITING FOR' "$out/tracker.log" || { tail -20 "$out/tracker.log" >&2; echo "SAM warm-up failed" >&2; return 1; }

    echo "== SAM 3/4 first images (hands-free; operator holds the sheet)"
    overlay "$prompts" "$(dirname "$prompts")/initial" "$out/prompts_reference.jpg" || true
    # Automatic first-image check (2026-12-09: the operator is alone and holds the sheet; nobody can confirm at the
    # laptop): sam_prompt_check.py runs SAM on the fresh images with the prompts. PASS -> start; FAIL -> spoken cue and
    # a new picture, up to 6 tries (~3 min), then the run is cancelled. Thresholds from the 9 Dec good/bad pictures.
    lead=20; try=0
    while :; do
        try=$((try + 1))
        say "Hold sheet B up and open, your two corners in the gloves, tags visible. Picture in $lead seconds."
        sleep $(( lead - 4 )); for n in 3 2 1; do spd-say "$n" >/dev/null 2>&1; echo "   $n"; sleep 1; done
        rm -rf "$out/initial" "$out/CONFIRM"
        ( ros_env; export PYTHONPATH="$sam_deps/deps:$sam_deps/source:${PYTHONPATH:-}"
          "$py" "$here/sam2_live_shadow.py" --prepare --out "$out/initial" ) > "$out/initial.log" 2>&1 ||
            { cat "$out/initial.log" >&2; echo "SAM: first images not captured" >&2; return 1; }
        overlay "$out/prompts.json" "$out/initial" "$out/prompts_on_initial.jpg"
        say "Picture taken. Keep holding still while it is checked."
        if ( export PYTHONPATH="$sam_deps/deps:$sam_deps/source"; cd / &&
             "$py" -W ignore "$here/sam_prompt_check.py" "$out/initial" "$out/prompts.json" --out "$out/prompt_check_$try" ${SAM_CHECK_ARGS:-} ) \
             2>"$out/prompt_check_$try.log" | grep -E '^  |PROMPT CHECK'; then
            echo "y (automatic check, try $try)" > "$out/CONFIRM"; break; fi
        cp "$out/prompts_on_initial.jpg" "$out/prompts_on_initial_$try.jpg"
        [ "$try" -ge 6 ] && { say "The sheet was not found in six pictures. Run cancelled. You can put the sheet down."
                              echo "SAM: first-image check failed $try times (see $out/prompt_check_*.jpg)" >&2; return 1; }
        lead=10; say "Sheet not found where expected. Hold it up and open between the robots, tags visible."
    done
    touch "$out/GO"

    say "Segmentation running. Keep holding the sheet; the twin starts next."
}

check_sam() {   # after the compute launch is up: the adapters need its world frame (9 Dec: SAM before the twin = all rejected)
    local run="${1:?sam_run.sh check <run_dir>}" out
    out="$run/sam"
    echo "== SAM 4/4 waiting for SAM observations from all three cameras"
    ( ros_env; timeout 100 python3 - <<'EOF'
import time, rclpy
from rclpy.qos import qos_profile_sensor_data
from fabric_state_msgs.msg import FabricObservations
rclpy.init(); n = rclpy.create_node('sam_run_check'); seen = {}
for c in ('overhead', 'blue_wrist', 'silver_wrist'):
    n.create_subscription(FabricObservations, f'/fabric/sam_shadow/{c}/observations',
                          lambda m, c=c: seen.__setitem__(c, seen.get(c, 0)+1), qos_profile_sensor_data)
end = time.time()+90
while time.time() < end and not (len(seen) == 3 and min(seen.values()) >= 5):
    rclpy.spin_once(n, timeout_sec=.1)
print('  SAM observations:', {c: seen.get(c, 0) for c in ('overhead', 'blue_wrist', 'silver_wrist')})
raise SystemExit(0 if len(seen) == 3 and min(seen.values()) >= 5 else 1)
EOF
    ) || { say "Segmentation is not reaching the estimator. Look at the laptop."; echo "SAM observations not flowing from all three cameras (adapter rejections: sam_run.sh stop collects them)" >&2; return 1; }
    echo "SAM observations flowing from all three cameras"
}

install_sam() {
    mkdir -p "$sam_deps"
    if [ ! -d "$sam_deps/source/.git" ]; then
        git clone -q https://github.com/facebookresearch/sam2.git "$sam_deps/source"; fi
    git -C "$sam_deps/source" fetch -q origin "$sam_commit" 2>/dev/null || true
    git -C "$sam_deps/source" checkout -q "$sam_commit"
    # pure-Python deps only; PyTorch comes from newton_env; no CUDA extension (SAM runs without it)
    "$py" -m pip install -q --target "$sam_deps/deps" --no-deps hydra-core omegaconf 'antlr4-python3-runtime==4.9.3' iopath portalocker packaging PyYAML tqdm
    # torchvision for the image predictor of the automatic first-image check (sam_prompt_check.py); matches torch 2.11 cu130
    "$py" -m pip install -q --target "$sam_deps/deps" --no-deps torchvision==0.26.0 --index-url https://download.pytorch.org/whl/cu130
    ck="$sam_deps/sam2.1_hiera_tiny.pt"
    [ -s "$ck" ] || curl -fsSL -o "$ck" https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_tiny.pt
    echo "$sam_ckpt_sha  $ck" | sha256sum -c - || { echo "SAM: checkpoint hash differs from the one used 8 Dec" >&2; return 1; }
    ( export PYTHONPATH="$sam_deps/deps:$sam_deps/source"; cd /
      "$py" -c "from sam2.build_sam import build_sam2_video_predictor as b; b('configs/sam2.1/sam2.1_hiera_t.yaml', '$ck', device='cuda', apply_postprocessing=False); print('SAM: model loads on the GPU')" )
    echo "SAM installed in $sam_deps (commit $sam_commit)"
}

case "${1:-}" in
    start) shift; mkdir -p "${1:?}/sam"; start_sam "$@" 2>&1 | tee -a "$1/sam/start.log"; rc=${PIPESTATUS[0]}
           if [ "$rc" != 0 ]; then
               say "Segmentation failed to start. The run is not started. Details in the run folder, sam, start log."
               stop_sam "${1:-}" >/dev/null 2>&1; exit 1; fi ;;
    stop)  shift; stop_sam "${1:-}" ;;
    install) install_sam ;;
    check) shift; check_sam "$@" 2>&1 | tee -a "${1:?}/sam/start.log"; exit "${PIPESTATUS[0]}" ;;
    *) sed -n '2,18p' "$0"; exit 2 ;;
esac
