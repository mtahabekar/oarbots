#!/usr/bin/env bash
set -eo pipefail
fix=/dev/shm/sheet_B_silver_driver_fix_20261208
camera=/home/oarbot_silver/fabric_ws/install/azure_kinect_ros_driver/lib/azure_kinect_ros_driver/node
systemctl --user is-active --quiet fabric-stack
systemctl --user show fabric-stack -p MainPID > "$fix/stack_before.txt"
sha256sum "$camera" > "$fix/binary_before.sha256"
start_camera() {
    systemd-run --user --quiet --collect --unit=fabric-camera-recovery \
        -p BindsTo=fabric-stack.service -p After=fabric-stack.service \
        -p KillMode=control-group -p TimeoutStopSec=15 \
        -p "StandardOutput=append:$fix/camera.log" -p "StandardError=append:$fix/camera.log" \
        --setenv=RMW_IMPLEMENTATION=rmw_cyclonedds_cpp --setenv=ROS_DOMAIN_ID=17 \
        --setenv=CYCLONEDDS_URI=file:///home/oarbot_silver/fabric_ws/run/cyclonedds.xml \
        --setenv=ROS_LOG_DIR=/home/oarbot_silver/fabric_ws/run/ros_log \
        --setenv=DISPLAY=:2 --setenv=__GLX_VENDOR_LIBRARY_NAME=nvidia \
        --setenv=__NV_PRIME_RENDER_OFFLOAD=1 --setenv=__VK_LAYER_NV_optimus=NVIDIA_only \
        bash -c 'source /opt/ros/jazzy/setup.bash; source /home/oarbot_silver/fabric_ws/install/setup.bash; exec "$@"' \
        camera "$camera" --ros-args -r __ns:=/oarbot_silver/azure_kinect --params-file "$fix/params.yaml"
}
systemctl --user stop fabric-camera-recovery
if ! cmake --install /home/oarbot_silver/fabric_ws/build/azure_kinect_ros_driver > "$fix/install.log" 2>&1; then
    cp "$fix/node.before" "$camera"
    start_camera
    echo 'Camera installation failed; restored original binary and camera service' >&2
    exit 1
fi
start_camera
sleep 5
if ! systemctl --user is-active --quiet fabric-camera-recovery; then
    systemctl --user stop fabric-camera-recovery 2>/dev/null || true
    cp "$fix/node.before" "$camera"
    start_camera
    echo 'Patched camera failed startup; restored original binary' >&2
    exit 1
fi
systemctl --user show fabric-stack -p MainPID > "$fix/stack_after.txt"
cmp "$fix/stack_before.txt" "$fix/stack_after.txt"
sha256sum "$camera" > "$fix/binary_after.sha256"
echo 'Silver camera-only pacing fix started; robot-stack PID unchanged; original camera parameters retained'
