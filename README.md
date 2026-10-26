# Purdue sentry navigation simulation

The default is now a photo-informed, provisional **omnidirectional** robot for flat-ground development. It has a chassis, elevated tower/overhang, a fixed neutral launcher envelope, explicit sensor mounts, a C++ guarded chassis proxy, and ROS bridges. Geometry, mass, dynamics and mount relationships remain placeholders.

The navigation baseline includes the official TurtleBot4 flat maze, a matching generated occupancy map, upstream Nav2 with an omnidirectional DWB controller, RViz, and mutually exclusive ground-truth or AMCL localization. No ramps or external model downloads. Both modes have host navigation smoke-test evidence; AMCL has one recorded three-goal run, not a repeatability study. Neither is production-ready or a physical sensor-fidelity claim.

October 20 evidence: the user reported passing live sensor-rate, omni-axis, source-isolation and stopping checks on the Ubuntu host. After correcting a DWB/goal-checker tolerance mismatch, ground-truth trials succeeded for an open route and a static detour; cancellation was acknowledged with an observed stop, and an occupied goal was rejected. A subsequent AMCL run completed forward, detour and return goals; its saved CSV has 1,755 matched samples with 0.02766 m position RMS. The four-package build and 56 reported automated tests pass here, including the new AMCL configuration and evaluation checks. The agent sandbox denies Gazebo sockets, so live execution is host-provided evidence; saved files were inspected locally. See [validation](docs/validation.md) for measurements and limitations and [navigation workflow](docs/navigation.md) for reproduction.

See [hardware evidence](docs/hardware_assumptions.md), [architecture](docs/architecture.md), [interfaces](docs/interfaces.md), [validation](docs/validation.md), and [source provenance](docs/upstream_sources.md). The user's robot photograph is retained unchanged only in the local workspace. Images, videos, generated maps/results and reference checkouts are excluded from version control; the photo is not required to run the model.

The existing Purdue firmware/ROS command semantics are audited in [hardware contract](docs/purdue_hardware_contract.md). A hardware adapter is intentionally not implemented until controls confirms the deployed yaw/frame policy.

New collision instrumentation samples native physics contacts every step, excludes only normal support-ground and self-contact, and writes separate CSV/JSON evidence. Status is bridged on /sim/collision/status; missing/unverified measurement stays unknown. This feature still needs its intentional-contact host test; see [collision workflow](docs/collisions.md). Historical collision counts remain null.

## Setup and build

Use native Ubuntu 22.04, ROS 2 Humble and Ignition Fortress (Gazebo 6). From this repository, not its parent directory:

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install ignition-fortress ros-humble-ros-gz ros-humble-robot-state-publisher \
  python3-colcon-common-extensions python3-rosdep python3-yaml python3-pytest
# Only on a host where rosdep has never been initialized:
# sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
python3 tools/check_assets.py
ign sdf -k src/prm_sentry_sim/worlds/training.sdf
ign plugin -i -p install/prm_sentry_sim/lib/libprm_guarded_omni_drive.so
```

The new plugin requires Fortress development headers; rosdep resolves ignition-gazebo6 to libignition-gazebo6-dev. No source dependency import, prior point cloud, external mesh, physical robot, NVIDIA GPU or Xacro is required. Rendering support still must be verified on the execution host.

Installed versions inspected here: Ubuntu 22.04.5 x86_64, Gazebo 6.18.0, SDFormat 12.9.0, Ignition Transport 11.4.2, Sensors 6.9.0, ROS–Gazebo bridge/sim 0.244.26, rclcpp 16.0.21 and Nav2 1.1.20. rosdep installs the individual Nav2 dependencies; nav2_bringup is not required. These are the current build target, not a claim of validation on every patch release.

## Official maze and first autonomous goal

Stop any previous simulation first. Build/source as above, then in terminal A:

```bash
ros2 launch prm_sentry_bringup navigation.launch.py headless:=false rviz:=true
```

In terminal B, source /opt/ros/humble/setup.bash and install/setup.bash, then:

```bash
ros2 lifecycle get /bt_navigator
python3 tools/inspect_sim.py --duration 10
python3 tools/nav_goal.py --x 2 --y 0 --yaw 0
```

Wait for bt_navigator to report active before sending a goal. RViz's Nav2 Goal tool is also available. The goal runner saves action status, wall/simulation duration and final physical pose error under ignored results/. New runs also capture contact-episode deltas when verified monitoring is available; use --require-collision-monitor to refuse an unmeasured start. Contact instrumentation still needs host validation. No second manual publisher should be active; the launch selects autonomous command ownership.

For a manual-only look at the maze, instead launch:

```bash
ros2 launch prm_sentry_sim sim.launch.py world:=maze headless:=false command_source:=manual
```

The map is generated during the build from the preserved official collision geometry (5 cm cells, southwest origin -10.5, -10.5). It is a map of this environment, not a competition field or evidence of Purdue sensor accuracy. World provenance and Apache notices are retained in src/prm_sentry_sim/licenses/.

## AMCL mode: initial host smoke run recorded

Stop the previous launch. In terminal A, with the rebuilt workspace sourced:

```bash
ros2 launch prm_sentry_bringup navigation.launch.py localization:=amcl headless:=false rviz:=true
```

In terminal B, source the workspace and seed the known experimental starting location with uncertainty:

```bash
python3 tools/set_initial_pose.py --x 0 --y 0 --yaw 0
ros2 lifecycle get /bt_navigator
# Wait for active, inspect /amcl_pose and scan alignment, then:
python3 tools/nav_goal.py --localization amcl --x 2 --y 0 --yaw 0
```

Before initialization, navigation activation can wait for map->odom. Do not wait for bt_navigator to become active BEFORE supplying AMCL's initial guess. The seed utility does not read ground truth. Nav2 now uses /sim/odom, still explicitly command-integrated rather than real wheel feedback. AMCL alone publishes map->odom; no ground-truth correction is launched. An AMCL-only planar base_footprint preserves nominal base_link height; the existing GT mode is unchanged. Full workflow, longer-route trial and limitations: [AMCL instructions](docs/amcl.md).

Both modes default to read-only localization error recording at up to 10 Hz simulation time. Unique CSV files under ignored results/ compare map/base_link TF to physical world/base_link at matching timestamps; normal Ctrl-C shutdown writes a JSON with RMS/max errors and sample coverage. No matched samples means null metrics, not a pass. record_localization:=false disables recording; results_dir:=/absolute/path changes its destination. This recorder never feeds navigation, and does not measure collisions. Goal JSON now identifies the supported active mode from Nav2's velocity input and reports progress while waiting.

## Launch and manually drive

In terminal A, on an unrestricted Linux desktop:

```bash
cd /home/purduerm/Desktop/robomasters/purdue_sentry_nav
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch prm_sentry_sim sim.launch.py headless:=false command_source:=manual
```

For server/EGL rendering use headless:=true. The world starts unpaused. The model spawns at the configured base height plus 5 mm clearance. The launch supplies the installed plugin path and cleans up its generated model file. A required-process exit or failed spawn requests shutdown of the remaining launch processes.

In terminal B, source the same workspace. Run each command separately; Ctrl-C its publisher before the next trial:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
# Forward, +X:
ros2 topic pub --rate 10 /sim/cmd_vel_manual geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
# Left, +Y:
ros2 topic pub --rate 10 /sim/cmd_vel_manual geometry_msgs/msg/Twist '{linear: {y: 0.2}}'
# Diagonal:
ros2 topic pub --rate 10 /sim/cmd_vel_manual geometry_msgs/msg/Twist '{linear: {x: 0.2, y: 0.2}}'
# Counterclockwise, +yaw:
ros2 topic pub --rate 10 /sim/cmd_vel_manual geometry_msgs/msg/Twist '{angular: {z: 0.4}}'
# Explicit stop:
ros2 topic pub --once /sim/cmd_vel_manual geometry_msgs/msg/Twist '{}'
```

Units are m/s and rad/s in chassis/base_link axes at the base_link origin. The default total planar speed limit is 0.5 m/s, not 0.5 per axis; yaw limit is 1 rad/s. The gate outputs zero after 0.3 wall seconds without input. The simulator has an independent 0.5 wall-second receipt timeout, then applies bounded braking forces. Stopping distance is not instantaneous or a hardware guarantee.

command_source:=autonomous subscribes only /sim/cmd_vel_autonomous. The navigation launch selects it automatically; a standalone sim launch does not start Nav2. Change ownership by relaunching. Do not drive /sim/chassis/cmd_vel directly except in the isolated backend diagnostic below.

## Inspect and test

With the simulation running:

```bash
python3 tools/inspect_sim.py --duration 10
ros2 topic echo /sim/ground_truth --once
ros2 topic echo /sim/odom --once
ros2 run tf2_ros tf2_echo base_link lidar_mount_link --ros-args -p use_sim_time:=true
ros2 run tf2_ros tf2_echo odom base_link --ros-args -p use_sim_time:=true
```

/sim/scan is a LOW diagnostic planar scanner in debug_scan_link. It is not the elevated Livox sensor. lidar_mount_link and camera_mount_link are mounting placeholders only; no Livox cloud, camera image or moving gimbal is simulated. Scan returns may include self-geometry; self-filtering belongs to the later perception integration.

/sim/odom is explicitly open-loop command-integrated dead reckoning for the omni proxy. It is neither wheel feedback nor ground truth, and will diverge under acceleration, braking, collision or slip. /sim/ground_truth is a separate observation of physical simulator pose. Standalone sim has no map-to-odom transform. Only the navigation launch adds a ground-truth correction; this is not a sensor-localization claim.

For a finite motion check, start a FRESH default training world at origin, leave all manual publishers stopped, then:

```bash
python3 tools/smoke_sim.py --drive
```

This checks forward/backward/lateral/diagonal motion, yaw direction, translation at rotated headings, inactive-source rejection, and ROS stale-command stopping using physical ground truth. It sends simulated motion for roughly 45 seconds and ends with zero commands. Bounds are proposed diagnostics, not agreed semester acceptance criteria.

For the independent simulator watchdog, restart the world in terminal A:

```bash
ros2 launch prm_sentry_sim sim.launch.py headless:=false start_gate:=false
```

Then in terminal B:

```bash
python3 tools/check_backend_timeout.py --drive
```

This deliberately sends commands directly to the isolated backend, then sends nothing while Gazebo stays alive. It first proves motion occurred, then checks stopping. It rejects a competing chassis publisher. Keep start_gate:=true for normal operation.

Ctrl-C terminal A to stop the launch. After a normal shutdown, check for remaining processes with:
`pgrep -a -f 'ign gazebo|ignition-gazebo|parameter_bridge|command_gate'`.
Inspect matches before taking action; other simulations may belong to you.

## Legacy profile, references and troubleshooting

The original differential profile remains available for diagnostics:

```bash
ros2 launch prm_sentry_sim sim.launch.py headless:=false \
  profile:=$PWD/src/prm_sentry_description/config/provisional_diff_drive.yaml
python3 tools/inspect_sim.py --duration 10 --scan-frame lidar_link
```

That legacy built-in drive does not have the new simulator-side timeout. The gate rejects lateral commands in that profile.

Headless Ogre2 still requires a functioning EGL/rendering setup. An empty scan is a failed sensor check even if motion works. No /dev/dri device was exposed in this sandbox; GPU availability is not established. Use the native Ubuntu desktop for GUI validation. Mac editing can use the Linux host over SSH/remote desktop; containers alone do not establish GUI or Apple Silicon compatibility.

If errors include getifaddrs or Error creating socket: Operation not permitted, run in the normal host terminal. The agent environment also denies writes to the default ~/.ignition log directory. ROS_LOG_DIR can redirect ROS logs, but it does not solve denied Gazebo networking. Launch may return zero after child failures; inspect its logs and live checks instead of relying only on its exit code.

Reference checkouts remain separate from src. Original Git clones failed due GitHub DNS access; selected source snapshots were audited. Retrieve full pinned references with `bash tools/get_references.sh` on a connected host. See [audit](docs/reference_audit.md) and [exact revisions](docs/reference_revisions.json). Build/install/log, bags and generated results are ignored. No reference algorithm or physical hardware interface was copied into the new omni backend.
