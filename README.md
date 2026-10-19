# Purdue sentry navigation simulation

Kickoff, October 19, 2026. Three ROS 2 packages implement a parameterized provisional differential-drive model, a self-contained Fortress training world, sensor/odometry bridges, and a C++ chassis command gate. **Built and unit-tested here; simulation motion and sensors have not run here.** Fortress and ROS–Gazebo bridge packages are missing, and the agent sandbox denies DDS sockets. No autonomous navigation or sensor localization is claimed.

The robot dimensions, drive type and sensor mounts are placeholders, not measured Purdue hardware. No firmware or UART nodes are started. See [hardware questions](docs/hardware_assumptions.md), [architecture](docs/architecture.md), [interfaces](docs/interfaces.md), [reference audit](docs/reference_audit.md), [test evidence](docs/validation.md), and [owner backlog](docs/milestones.md).

## Fresh checkout on Ubuntu

Use native Ubuntu 22.04 x86_64, ROS 2 Humble and Ignition Fortress / Gazebo 6. Install ROS Humble from its official Ubuntu packages first. From the project root:

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install ignition-fortress ros-humble-ros-gz ros-humble-robot-state-publisher \
  python3-colcon-common-extensions python3-rosdep python3-yaml python3-pytest \
  ros-humble-ament-cmake-python ros-humble-ament-cmake-pytest ros-humble-ament-cmake-gtest
# Only if rosdep has never been initialized on this machine:
# sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
colcon test
colcon test-result --verbose
python3 tools/check_assets.py
```

Installation commands above await execution on an unrestricted machine. The three-package build and tests were executed successfully here. `dependencies.repos` is intentionally empty: the baseline requires no source dependency imports, large meshes or prior point clouds. Do not build from the parent workspace: reference snapshots contain duplicate upstream package names. Run colcon from this repository only.

To retrieve the required audit checkouts as siblings, with network access:

```bash
bash tools/get_references.sh
```

All three original clone attempts failed with `Could not resolve host: github.com`. Selected files were inspected through the GitHub connector and retained at `../references/source_snapshots/`. They are source snapshots, not clones. Exact revisions and submodule pins are in [reference_revisions.json](docs/reference_revisions.json). Existing checkouts are never changed by the retrieval script.

## Current demo command

The command below is implemented but requires Fortress/bridges before it can run:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch prm_sentry_sim sim.launch.py headless:=true command_source:=manual
```

`headless:=false` starts the Gazebo GUI. The world starts unpaused (`-r`), robot spawns with 5 mm nominal contact clearance, and the launch stops if a required process exits or spawning fails. Ctrl-C stops the launch. Check for remaining processes with `pgrep -a -f 'ign gazebo|ignition-gazebo|parameter_bridge|command_gate'`; do not indiscriminately kill unrelated simulations.

In another sourced terminal, drive forward or turn, in separate trials:

```bash
ros2 topic pub --rate 10 /sim/cmd_vel_manual geometry_msgs/msg/Twist '{linear: {x: 0.2}, angular: {z: 0.0}}'
# Ctrl-C the publisher; the gate outputs zero after 0.3 wall seconds.
ros2 topic pub --rate 10 /sim/cmd_vel_manual geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.4}}'
# Explicit stop:
ros2 topic pub --once /sim/cmd_vel_manual geometry_msgs/msg/Twist '{}'
```

Positive X is forward, positive yaw is counterclockwise, m/s and rad/s. Sideways commands are rejected for this profile. Gate defaults clamp X to ±0.5 m/s and yaw to ±1 rad/s. Only the source chosen at launch is subscribed; `command_source:=autonomous` subscribes `/sim/cmd_vel_autonomous` instead. No autonomous producer is included yet. Stop/relaunch to change ownership; never publish directly to `/sim/chassis/cmd_vel` during operation.

Inspect data:

```bash
python3 tools/inspect_sim.py --duration 10
ros2 topic echo /sim/odom --once
ros2 topic echo /sim/scan --once --qos-reliability best_effort
ros2 topic echo /sim/imu --once --qos-reliability best_effort
ros2 topic echo /clock --once
ros2 run tf2_ros tf2_echo odom base_link --ros-args -p use_sim_time:=true
ros2 run tf2_ros tf2_echo base_link lidar_link --ros-args -p use_sim_time:=true
ros2 topic info /sim/chassis/cmd_vel --verbose
ros2 topic info /tf --verbose
```

For sensor visualization, run `ros2 run rviz2 rviz2 --ros-args -p use_sim_time:=true`, set Fixed Frame to `odom`, add TF and LaserScan `/sim/scan` with Best Effort reliability. The lightweight URDF exposes base/sensor transforms; the full physical model is visible in Gazebo. Wheel joint visualization in RViz is outside this slice.

## Runtime and troubleshooting

Observed: Ubuntu 22.04.5 x86_64, Python 3.10.12, rclcpp 16.0.21, Nav2 1.1.20, robot_state_publisher 3.0.3, colcon 0.21.3. Fortress, ros_gz_sim, ros_gz_bridge and Xacro were absent. Apt candidates were Gazebo 6.18.0, ignition-sensors6 6.9.0, ros_gz_bridge 0.244.26; these are not verified installed versions. This model uses YAML plus a small standard-library SDF template expander, so Xacro is not required. No Gazebo Classic plugins are used.

Headless laser rendering still needs working Ogre2/EGL. This sandbox exposed DISPLAY/Wayland variables and Mesa libraries but no `/dev/dri`, `glxinfo` or `eglinfo`; rendering support is unverified. On Linux check `ign gazebo --versions`, `ls /dev/dri`, and `glxinfo -B` or `eglinfo`. If EGL fails, try a Linux display session with `headless:=false`; software rendering via `LIBGL_ALWAYS_SOFTWARE=1` is an experiment, not an assured fix. Record the renderer and real-time factor used. An empty scan is a failed sensor check, even if odometry works.

For Mac editing, build/run on the team Ubuntu host over SSH or a remote desktop. Keep Gazebo and RViz on Linux; retrieve logs/results through Git or file transfer. Apple Silicon, GUI forwarding and GPU access in containers are not validated; a container alone does not establish compatibility. Restricted DDS sockets must be resolved in the host environment before any ROS runtime test can pass. No privileged package installation was attempted by the agent.

The local Git repository has no fictional remote or configured identity. Review and commit using your own identity. Final semester target remains December 4; the October 16 reference-demo target is overdue and uncompleted.
