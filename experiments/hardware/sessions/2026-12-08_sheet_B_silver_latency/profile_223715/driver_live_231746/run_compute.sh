#!/usr/bin/env bash
set -eo pipefail
cd /home/taha/ros2_colcon_ws/src/oarbots
source scripts/hw/laptop_env.sh >/dev/null
export PYTHONDONTWRITEBYTECODE=1 TQDM_DISABLE=1
export WARP_CACHE_PATH=/tmp/oarbots-fabric-audit-gpu
export PYTHONPATH=/home/taha/ros2_colcon_ws/src/oarbots/src/fabric_state_estimator:/home/taha/ros2_colcon_ws/src/oarbots/src/human_hand_tracking:/home/taha/ros2_colcon_ws/src/oarbots/src/fabric_sim_cell:"${PYTHONPATH:-}"
exec ros2 launch /home/taha/ros2_colcon_ws/src/oarbots/scripts/hw/sam_shadow.launch.py cell_dir:=/home/taha/ros2_colcon_ws/src/oarbots/experiments/hardware/sessions/2026-12-08_sheet_B_silver_latency/profile_223715/driver_live_231746/cell
