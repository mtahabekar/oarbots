set -euo pipefail
params=/tmp/launch_params_rgrcfxk1
camera=/home/oarbot_silver/fabric_ws/install/azure_kinect_ros_driver/lib/azure_kinect_ros_driver/node
if pgrep -f "^${camera}( |$)" >/dev/null; then
    echo 'Camera driver already running; leaving it alone'; exit 1
fi
test -r "$params"
systemctl --user is-active --quiet fabric-stack
systemd-run --user --quiet --collect --unit=fabric-camera-recovery \
    -p BindsTo=fabric-stack.service -p After=fabric-stack.service \
    -p KillMode=control-group -p TimeoutStopSec=15 \
    -p StandardOutput=append:/home/oarbot_silver/fabric_ws/run/fabric-camera-recovery.log \
    -p StandardError=append:/home/oarbot_silver/fabric_ws/run/fabric-camera-recovery.log \
    --setenv=RMW_IMPLEMENTATION=rmw_cyclonedds_cpp --setenv=ROS_DOMAIN_ID=17 \
    --setenv=CYCLONEDDS_URI=file:///home/oarbot_silver/fabric_ws/run/cyclonedds.xml \
    --setenv=ROS_LOG_DIR=/home/oarbot_silver/fabric_ws/run/ros_log \
    --setenv=DISPLAY=:2 --setenv=__GLX_VENDOR_LIBRARY_NAME=nvidia \
    --setenv=__NV_PRIME_RENDER_OFFLOAD=1 --setenv=__VK_LAYER_NV_optimus=NVIDIA_only \
    bash -c 'source /opt/ros/jazzy/setup.bash; source /home/oarbot_silver/fabric_ws/install/setup.bash; exec "$@"' \
    recovery "$camera" --ros-args -r __ns:=/oarbot_silver/azure_kinect --params-file "$params"
echo 'Camera-only recovery started; arm driver and gripper unchanged'
