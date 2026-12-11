#!/usr/bin/env bash
set -eo pipefail
cd /home/taha/ros2_colcon_ws/src/oarbots
source scripts/hw/laptop_env.sh >/dev/null
export PYTHONDONTWRITEBYTECODE=1 TQDM_DISABLE=1
export PYTHONPATH=/tmp/sheet_b_sam2/deps:/tmp/sheet_b_sam2/source:"${PYTHONPATH:-}"
exec /home/taha/venvs/newton_env/bin/python /home/taha/ros2_colcon_ws/src/oarbots/scripts/hw/sam2_live_shadow.py --initial /home/taha/ros2_colcon_ws/src/oarbots/experiments/hardware/sessions/2026-12-08_sheet_B_silver_latency/profile_223715/driver_live_231746/initial --prompts /home/taha/ros2_colcon_ws/src/oarbots/experiments/hardware/sessions/2026-12-08_sheet_B_silver_latency/profile_223715/driver_live_231746/prompts.json --out /home/taha/ros2_colcon_ws/src/oarbots/experiments/hardware/sessions/2026-12-08_sheet_B_silver_latency/profile_223715/driver_live_231746/tracking --warmup-capture /home/taha/ros2_colcon_ws/src/oarbots/experiments/hardware/sessions/2026-12-08_sheet_B_sam_tracking/fresh_212519 --start-file /home/taha/ros2_colcon_ws/src/oarbots/experiments/hardware/sessions/2026-12-08_sheet_B_silver_latency/profile_223715/driver_live_231746/GO --observation-inputs sam_shadow --protocol latency --seconds 30
