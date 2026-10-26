# Official maze navigation workflow

Status: implemented and build/unit/schema checked. The first host goal aborted 0.212 m short; after correcting the DWB/goal-checker tolerance mismatch, open-route and detour goals succeeded. The user also confirmed cancellation with an observed stop, occupied-goal rejection, and no visually observed collision on the detour. See validation.md for exact trial results; repeatability and instrumented collisions are not established. Ground-truth mode deliberately isolates planning/following from sensor-localization errors. It is not evidence that AMCL, LIO or real sensors work. The low planar scan is a diagnostic substitute, not a Livox MID360 simulation.

## First host run

Stop the previous simulation and all manual publishers. From the repository root:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
ros2 launch prm_sentry_bringup navigation.launch.py headless:=false rviz:=true
```

In another terminal, source the same two setup scripts. Wait for all five Nav2 nodes to become active. Start with inspection, then the first short open goal:

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /behavior_server
ros2 lifecycle get /bt_navigator
python3 tools/inspect_sim.py --duration 10
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
# Stop tf2_echo, then:
python3 tools/nav_goal.py --x 2 --y 0 --yaw 0
```

Origin is (0,0,0 yaw) in both world XY and the matching map. Inspect the map overlay, scan wall returns, footprint and physical ground truth before goals. map-to-base_link should agree with world/base_link ground truth, including settled Z; map-to-odom is generally NOT identity because command odometry differs from physical motion. Do not click RViz's initial-pose tool: there is no AMCL here. Use Nav2 Goal, not a second velocity publisher.

headless:=true rviz:=false is the remote/server variant, still requiring EGL for scans. It is not a workaround for denied sockets or unsupported rendering. This page describes localization:=ground_truth. The mutually exclusive localization:=amcl workflow is in amcl.md; one host three-goal AMCL run is recorded, not broad acceptance validation.

## Repeatable trials

Restart the launch between independent trials; do not use in-place world reset with Fortress OdometryPublisher. Open/detour/cancel/occupied-goal trials have initial host evidence; the constrained passage and repeated evaluation dataset remain pending. Confirm visible free space and footprint clearance in RViz; do not alter obstacles to manufacture a pass.

| Scenario | Goal / procedure | Expected observation |
|---|---|---|
| Open route | From fresh origin, --x 2 --y 0 --yaw 0 | Goal action succeeds and actual robot follows the path |
| Static detour | From fresh origin, --x -2 --y 2 --yaw 0 | Planner routes around the box at x=-1..1, y=1..10 rather than crossing it |
| Constrained passage | First inspect widths with the conservative 1.00 x 0.64 m envelope plus padding; select and record a start/goal pair | A physically traversable narrow passage succeeds; an undersized one is refused. Scenario coordinates remain pending baseline review |
| Occupied/unreachable goal | From fresh origin, --x 0 --y 5 --timeout 60 | Bounded recovery then failed action; no collision or endless retry |
| Cancellation | From fresh origin, --x -2 --y 2 --cancel-after 3 | Canceled action and independently observed stop |

All invocations use python3 tools/nav_goal.py followed by the arguments above. Detour heading/path and timings are not tuned yet. The runner's timeout and cancellation intervals are WALL time; it also records simulation time so low real-time factor is visible. Cancel with Ctrl-C to request action cancellation. If cancellation cannot be confirmed, inspect/stop the launch; do not assume a cancellation request is a stop guarantee.

The JSON file in results/ records attempted goals, action outcome, wall/simulation durations and final XY/yaw error from a fresh physical world pose, independently of command-integrated odom. For a dataset, success rate is successful actions divided by attempted goals (exclude startup failures with attempted=0, retain them as failures of setup). Use fixed profiles, map revision, seeds if introduced, and the same trials for controller comparisons. These goals are debugging cases, not an agreed acceptance dataset.

Native physics contact measurement is implemented but still needs the host positive-control test in collisions.md. New goal runs record episode deltas and collision_free only with verified telemetry; --require-collision-monitor refuses an unmeasured start. Historical collisions=null stays unknown, not zero. Continue observer-noted contact/tipping evidence separately. Path tracking error still needs synchronized truth-to-path distance recording. Ground truth is independent of dead reckoning but guides this mode: its results cannot quantify sensor localization accuracy.

## Troubleshooting and limits

No map->odom: inspect /sim/odom and /sim/ground_truth frame IDs, clocks and rates. The correction warns when timestamp alignment is unavailable. It permits only exact or bracketing interpolation (<=50 ms span), never latest-pose composition or extrapolation. Do not add a static map-to-odom transform on top of it.

Costmaps not current or all trajectories rejected: inspect scan timestamps/TF, scan self-returns, the projected collision footprint, and obstacle placement. Footprint clearing is enabled; a real self-filter may still be needed for tower returns. The global map knows static geometry while the local costmap uses the low planar scan. Missing scan/costmap evidence must be resolved before controller tuning.

No progress: check active lifecycle states and /sim/cmd_vel_autonomous vs /sim/chassis/cmd_vel. Only the latter goes to the isolated simulator. Confirm no old manual sim remains. Initial DWB tuning uses a conservative original configuration, not PolarBear's pursuit controller. Avoid claiming an algorithm improvement until a baseline and repeatable metrics exist.

A stop around 0.15–0.25 m from the goal exposed differing DWB/checker thresholds in the first run. FollowPath.xy_goal_tolerance is now explicitly 0.15 m, matching goal_checker.xy_goal_tolerance; Humble's RotateToGoal otherwise defaults its separate threshold to 0.25 m. Restart the full navigation launch after configuration changes: it uses a temporary parameter snapshot, so editing YAML alone does not update running nodes. Confirm both values with ros2 param get /controller_server FollowPath.xy_goal_tolerance and ros2 param get /controller_server goal_checker.xy_goal_tolerance. Both must report 0.15. Do not increase the checker tolerance or progress timeout to hide a stall.

The watchdogs use wall time while Nav2 runs on simulation time. At very low real-time factor a healthy 20 Hz simulation-time controller may miss the 0.3 s wall-time input deadline. Record real-time factor and reduce rendering/compute load first; do not silently relax a stopping bound and call it a performance improvement.

Ctrl-C the launch and check owned process IDs. The sandbox startup failure required forced lifecycle-manager termination after the service call lost its peer; normal live shutdown remains a separate host check. Never kill unrelated simulator processes.
