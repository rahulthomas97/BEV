#!/usr/bin/env bash
# Start Gazebo, the ROS bridge, steering controls and the BEV node together.
set -e

workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$workspace"

# ROS Humble on this machine uses system Python, not Anaconda's Python.
export PATH="/usr/bin:/bin:$PATH"
source /opt/ros/humble/setup.bash

entry="$workspace/install/car_sim/lib/car_sim/bev"
if [[ ! -x "$entry" || ! -x "$workspace/install/car_sim/lib/car_sim/steering" ]] ||
   [[ -n "$(find "$workspace/src/car_sim" -type f \( -name '*.py' -o -name '*.sdf' -o -name '*.config' -o -name '*.cfg' -o -name 'package.xml' \) -newer "$entry" -print -quit)" ]]; then
  /usr/bin/python3 -m colcon build --packages-select car_sim
fi
source "$workspace/install/local_setup.bash"

model_dir="$(ros2 pkg prefix car_sim)/share/car_sim/models"
export IGN_GAZEBO_RESOURCE_PATH="$model_dir${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
world="$(ros2 pkg prefix car_sim)/share/car_sim/worlds/parking_test.sdf"

# Make room for both panels in a temporary copy of the Fortress layout.
gui_config=$(mktemp /tmp/bev-gui.XXXXXX.config)
sed 's|<width>1000</width>|<width>1320</width>|' \
  /usr/share/ignition/ignition-gazebo6/gui/gui.config > "$gui_config"
cat >> "$gui_config" <<'EOF'

<plugin filename="ImageDisplay" name="Car BEV">
  <ignition-gui>
    <title>Car BEV</title>
    <property key="state" type="string">floating</property>
    <property key="x" type="double">550</property>
    <property key="y" type="double">70</property>
    <property key="width" type="double">400</property>
    <property key="height" type="double">450</property>
  </ignition-gui>
  <topic>/car/bev/image</topic>
  <topic_picker>false</topic_picker>
</plugin>

<plugin filename="Teleop" name="Car controls">
  <ignition-gui>
    <title>Car controls</title>
    <property key="state" type="string">floating</property>
    <property key="x" type="double">960</property>
    <property key="y" type="double">70</property>
    <property key="width" type="double">350</property>
    <property key="height" type="double">620</property>
    <property key="cardBackground" type="string">#f5f5f5</property>
  </ignition-gui>
  <topic>/car/teleop</topic>
  <max_forward_velocity>1.0</max_forward_velocity>
  <max_yaw_velocity>0.16</max_yaw_velocity>
</plugin>
EOF

sim_pid=
bridge_pid=
bev_pid=
steering_pid=
cleanup() {
  trap - EXIT INT TERM
  for pid in "$steering_pid" "$bev_pid" "$bridge_pid" "$sim_pid"; do
    if [[ -n "$pid" ]]; then
      kill -TERM -- "-$pid" 2>/dev/null || true
    fi
  done
  for pid in "$steering_pid" "$bev_pid" "$bridge_pid" "$sim_pid"; do
    if [[ -n "$pid" ]]; then
      wait "$pid" 2>/dev/null || true
    fi
  done
  rm -f -- "$gui_config"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

bridge_topics=()
for view in front rear left right; do
  bridge_topics+=("/car/$view/image@sensor_msgs/msg/Image[ignition.msgs.Image")
  bridge_topics+=("/car/$view/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo")
done
bridge_topics+=("/car/bev/image@sensor_msgs/msg/Image]ignition.msgs.Image")
bridge_topics+=("/car/teleop@geometry_msgs/msg/Twist[ignition.msgs.Twist")
bridge_topics+=("/model/car/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist")

# Fortress can unload Teleop while Qt still holds its types during shutdown.
# Keep the plugin loaded for the Gazebo process only.
gazebo_env=()
for plugin in /usr/lib/*-linux-gnu/ign-gui-6/plugins/libTeleop.so; do
  if [[ -f "$plugin" ]]; then
    gazebo_env+=("LD_PRELOAD=$plugin${LD_PRELOAD:+:$LD_PRELOAD}")
    break
  fi
done
setsid env "${gazebo_env[@]}" ign gazebo -r --gui-config "$gui_config" "$world" &
sim_pid=$!
setsid ros2 run ros_gz_bridge parameter_bridge "${bridge_topics[@]}" &
bridge_pid=$!
setsid ros2 run car_sim steering &
steering_pid=$!
setsid ros2 run car_sim bev &
bev_pid=$!

echo 'In Gazebo, select Car controls → Keyboard. W/S drive forward/back. A/D steer left/right in either gear.'
echo 'Close Gazebo or press Ctrl-C to stop the demo.'
wait -n "$sim_pid" "$bridge_pid" "$bev_pid" "$steering_pid"
