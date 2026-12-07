#!/usr/bin/env bash
# Paper figures from the pooled data: run.sh plots | render | extract | scene | timeline | mc [N] | replays <steps>
#   plots     redraw all figures from $WORK (about 2 min, CPU)        -> figures/*.pdf, *.png and data/*.json
#   render    3D panels (VTK offscreen, needs a display)              -> $WORK/renders
#   extract   pool the 48 recordings (CPU, seconds once cached)       -> $WORK/pooled
#   scene     the recorded instant of the system figure, and timeline the 0.6 s of the runtime figure
#   mc        randomised full-state simulation (GPU)                  -> $WORK/mc
#   mc-baseline [N] [variants]  the same cases with the grasp-distance baseline, for v5 (GPU)  -> $WORK/mc_baseline
#   mc-material ["3 0.3 0.1"] [N] [variants]   the same cases on other stretch stiffnesses, for v5 (GPU) -> $WORK/mc_material
#   mc-converge ["3 1"] ["10,16,8 40,32,8"] [N] [variants]   a few cases with more solver iterations / substeps (GPU) -> $WORK/mc_converge
#   mc-v6 ablation|soft|weight|lag N [only]   studies for paper_claude/v6 (src/mc_v6.py); PILOT=1 uses other motions -> $WORK/mc_v6[_pilot]/<study> (GPU)
#   replays   nudging calib grips landscape observer predict (GPU)    -> $WORK/replays
set -euo pipefail
export CUDA_MPS_PIPE_DIRECTORY="$HOME/.cache/mps/pipe" CUDA_MPS_LOG_DIRECTORY="$HOME/.cache/mps/log"   # parallel GPU jobs: fabric_run.sh mps start
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export WORK="${FIG_WORK:-/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/figures_work}"
mountpoint -q /media/taha/ExtermeLinux || { echo "external drive not mounted"; exit 1; }
ISAAC=/media/taha/ExtermeLinux/isaacsim6.2
FABRIC=/home/taha/ros2_colcon_ws/src/fabric_sim_isaacsim_newton
newton_python() {
  PYTHONPATH="$FABRIC:$ISAAC/extscache/omni.warp.core-1.17.0+lx64:$ISAAC/exts/isaacsim.pip.newton/pip_prebundle:$ISAAC/exts/omni.pip.compute/pip_prebundle:$(ls -d "$ISAAC"/extscache/omni.kit.pip_archive-*/pip_prebundle)" \
  OPENBLAS_NUM_THREADS=1 "$ISAAC/kit/python/bin/python3" "$@"
}
ros_env() { set +u; source /opt/ros/jazzy/setup.bash; source "$HERE/../../../../install/setup.bash" 2>/dev/null; set -u; }
case "${1:-}" in
  mc) newton_python "$HERE/src/mc_fullstate.py" --n "${2:-25}" --output "$WORK/mc" ;;
  mc-baseline) newton_python "$HERE/src/mc_fullstate.py" --n "${2:-25}" --output "$WORK/mc_baseline" --variants "${3:-dist_qp_00,dist_qp_35,dist_post_00,dist_qp_10,dist_qp_20,dist_post_35}" ;;
  mc-material) for x in ${2:-3 0.3 0.1}; do
      newton_python "$HERE/src/mc_fullstate.py" --n "${3:-25}" --material "$x" --output "$WORK/mc_material/x$x" --variants "${4:-filter,no_force_strain,dist_qp_00,dist_qp_10,filter_model1}" || exit 1; done ;;
  mc-converge) for x in ${2:-3 1}; do for it in ${3:-10,16,8 40,32,8 10,16,16}; do
      PLANT_ITERATIONS="$it" newton_python "$HERE/src/mc_fullstate.py" --n "${4:-1}" --material "$x" --output "$WORK/mc_converge/x$x/$it" --variants "${5:-filter,dist_qp_00}" || exit 1; done; done ;;
  mc-v6) d=mc_v6; [ -n "${PILOT:-}" ] && { d=mc_v6_pilot; export SEED_OFFSET=1000; }
      newton_python "$HERE/src/mc_v6.py" "$2" --n "$3" --output "$WORK/$d/$2${TAG:-}" --only "${4:-}" ;;
  mc-v6-predictor) newton_python "$HERE/src/mc_v6_predictor.py" --n "$2" --output "$WORK/mc_v6/predictor" ;;
  replays) shift; ros_env
    repo="$(cd "$HERE/../.." && pwd)"
    export WARP_CACHE_PATH=/tmp/oarbots-fabric-audit-gpu
    export PYTHONPATH="$repo/src/fabric_twin:$repo/src/fabric_state_estimator:$repo/src/human_hand_tracking:$repo/src/fabric_reference_reconstruction:${PYTHONPATH:-}"
    case "$1" in predict) script=predict_scene.py; shift ;; observer) script=time_observer.py; shift ;; *) script=pooled_replays.py ;; esac
    ~/venvs/fabric_ros/bin/python "$HERE/src/$script" "$@" ;;
  extract) python3 "$HERE/src/extract_pooled.py" ;;
  timeline) shift; ros_env; python3 "$HERE/src/extract_timeline.py" "$@" ;;      # used: live_162658 22.0 0.6
  scene) shift; ros_env; python3 "$HERE/src/extract_scene.py" "$@" ;;            # used: live_162658 20.68 sys (then: replays predict sys)
  render) cd "$HERE/src"; python3 render_panels.py; python3 render_envelope.py ;;
  plots) cd "$HERE/src"; for f in fig_identification fig_safety fig_nudging; do python3 $f.py >/dev/null; done
    cp "$WORK/renders/landscape_full.png" "$WORK/renders/landscape.png"
    for f in fig_system fig_runtime fig_barriers fig_avoidance; do python3 $f.py >/dev/null; done; ls "$HERE/figures" ;;
  *) sed -n 2,11p "$0"; exit 1 ;;
esac
