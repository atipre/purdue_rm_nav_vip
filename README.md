# Purdue Sentry Navigation Simulation

A ROS 2 Humble and Gazebo Fortress simulation of Purdue RoboMasters’ provisional omnidirectional sentry. Drive manually in the training world or send Nav2 goals in the flat TurtleBot4 maze. NavFn uses Dijkstra’s algorithm for global planning, and DWB follows the route with obstacle avoidance. The two localization modes are ground-truth correction for navigation debugging and AMCL for planar scan-based localization.

## Setup and build

Use a native Ubuntu 22.04 desktop with [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html), its APT repository configured, and working graphics for Gazebo and RViz. The inspected stack uses Gazebo 6.18.0, ROS–Gazebo 0.244.26, and Nav2 1.1.20. No source dependency import, external map download, or robot hardware is required.

```bash
sudo apt update
sudo apt install git ignition-fortress ros-humble-ros-gz \
  python3-colcon-common-extensions python3-rosdep
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
rosdep update

git clone https://github.com/atipre/purdue_rm_nav_vip.git "$HOME/purdue_sentry_nav"
cd "$HOME/purdue_sentry_nav"
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

The private repository requires GitHub read access. If you already cloned it, use your checkout directory. `rosdep` installs the Fortress development headers and the declared ROS dependencies. Stop and resolve any failed setup command before launching.

## Prepare each terminal

Run this in both terminals used for a demo. If domain 71 is in use, choose another free ID and set the same value in both terminals. Run one demo launch at a time and stop it with Ctrl-C before switching modes.

```bash
cd "$HOME/purdue_sentry_nav"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=71
export IGN_PARTITION="prm-sentry-$(id -u)"
```

If `install/setup.bash` is missing, check that you are in the repository root and the build completed. Run `ros2 pkg prefix prm_sentry_bringup` to verify that ROS sees this workspace.

## Autonomous maze demo

Terminal A, choose one localization mode:

```bash
# Ground-truth correction, for testing planning and path following
ros2 launch prm_sentry_bringup navigation.launch.py localization:=ground_truth headless:=false rviz:=true
```

```bash
# AMCL, for testing scan-based localization
ros2 launch prm_sentry_bringup navigation.launch.py localization:=amcl headless:=false rviz:=true
```

For AMCL only, seed the known spawn pose from terminal B. This publishes an initial guess with uncertainty. In RViz, **2D Pose Estimate** at the same pose is an alternative.

```bash
python3 tools/set_initial_pose.py --x 0 --y 0 --yaw 0
```

Check that the navigator reports `active [3]` before sending the first goal from the fresh spawn.

```bash
ros2 lifecycle get /bt_navigator
```

For ground-truth mode:

```bash
python3 tools/nav_goal.py --localization ground_truth --x 2 --y 0 --yaw 0
```

For AMCL mode:

```bash
python3 tools/nav_goal.py --localization amcl --x 2 --y 0 --yaw 0
```

The goal runner checks readiness before sending the goal. For a detour from a fresh spawn, use `--x -2 --y 2 --yaw 0`. To send a goal in RViz, choose **Nav2 Goal**, click a free spot on the map, drag in the final heading, and release. AMCL must be seeded before Nav2 can become active. See the [AMCL workflow](docs/amcl.md) and [maze scenarios](docs/navigation.md).

### Results

The launcher prints the localization CSV path. A normal Ctrl-C stop writes a matching JSON summary with sample coverage and XY/yaw error. Results are written to the ignored `results/` folder by default. Goal JSON records action status and final goal error. In AMCL mode, localization error compares the estimated pose with Gazebo’s physical pose at matching timestamps. Zero matched samples means the error is unknown.

```bash
ls -lt results/localization_amcl_*.csv results/localization_amcl_*.json
```

## Manual training world

Terminal A:

```bash
ros2 launch prm_sentry_sim sim.launch.py world:=training headless:=false command_source:=manual
```

Terminal B, after the robot spawns:

```bash
python3 tools/inspect_sim.py --duration 10
ros2 topic pub --rate 10 --times 20 /sim/cmd_vel_manual geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
ros2 topic pub --once /sim/cmd_vel_manual geometry_msgs/msg/Twist '{}'
```

Positive X is forward, positive Y is left, and positive yaw is counterclockwise. Command inputs are body-frame m/s and rad/s. The navigation launch selects autonomous commands, and this launch selects manual commands. See the [topic and TF contract](docs/interfaces.md).

## Troubleshooting

- Navigation waits for `odom` or the initial pose has timestamp zero. Run `python3 tools/inspect_sim.py --duration 10` in the isolated terminal, adding `--odom-child base_footprint` for AMCL. Check that Gazebo is running, simulation time is advancing, and odometry and scans arrive before seeding or sending a goal.
- Need a readiness diagnosis before sending any goal. Run `python3 tools/nav_preflight.py --localization amcl --timeout 45` after seeding, or replace `amcl` with `ground_truth` for that mode. Investigate reported blockers before sending a goal.
- No scan data or poor simulation speed. Confirm a working desktop renderer. `headless:=true rviz:=false` is the server option for navigation and still requires working EGL rendering for scans. Socket permission errors require a normal host session.
- RViz closes during startup. Restart with `rviz:=false headless:=false` and use the goal CLI while Gazebo stays visible.

## Scope and further reading

The model uses a planar diagnostic laser, generic IMU and command-integrated odometry. The geometry and dynamics are provisional. The sensor, chassis, and firmware interfaces for the physical robot are covered in the [hardware assumptions](docs/hardware_assumptions.md) and [hardware contract](docs/purdue_hardware_contract.md).

The [validation record](docs/validation.md) distinguishes build checks from live runs and summarizes the three-goal AMCL recording. The [maintainer checks](docs/maintainer_checks.md) cover automated regressions and simulator diagnostics. [Evaluation](docs/evaluation.md) covers repeatable scenarios and the experimental MPPI comparison. [Architecture](docs/architecture.md) and [source provenance](docs/upstream_sources.md) explain the package boundaries and maze attribution. Build output, recordings, CAD, photographs, and sibling reference checkouts are excluded from version control.
