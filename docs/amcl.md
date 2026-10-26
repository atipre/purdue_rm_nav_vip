# AMCL diagnostic-scan localization

Implemented and build/unit checked, with one host three-goal navigation run and a saved localization-error recording inspected locally. See docs/validation.md for the measurements; repeatability, offset-initialization recovery and collision counts remain unvalidated. This is a flat-world, planar-scanner baseline, not Livox emulation or a calibrated physical-wheel model. The existing ground_truth launch remains the debugging baseline.

## Build and first run

Stop all previous simulator/navigation launches and manual publishers. From the repository root:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
ros2 launch prm_sentry_bringup navigation.launch.py localization:=amcl headless:=false rviz:=true
```

Terminal B, same repository and setup scripts:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 lifecycle get /amcl
python3 tools/set_initial_pose.py --x 0 --y 0 --yaw 0
ros2 lifecycle get /bt_navigator
```

AMCL must report active before initialization. The seed tool waits up to 30 wall seconds for active AMCL and a nonzero simulation clock, then submits a map/base_footprint initial guess with nonzero uncertainty (default standard deviations 0.25 m XY and 0.15 rad yaw). Check advancing clock/sensor data separately; a nonzero clock alone does not prove the simulation is unpaused. Origin is a known experimental starting condition; no truth message is read. The seed request being accepted does NOT prove convergence. RViz's 2D Pose Estimate tool is an alternative; do not reinitialize continuously from simulator truth.

The lifecycle manager starts map_server and AMCL before the navigation servers. Before seeding, planner activation can wait for map->odom; that is expected. After seeding, wait for bt_navigator to report active and inspect map/scan alignment and /amcl_pose:

```bash
ros2 topic echo /amcl_pose --once
python3 tools/inspect_sim.py --duration 10 --odom-child base_footprint
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
# Stop tf2_echo before the next command.
ros2 param get /controller_server odom_topic
ros2 param get /bt_navigator odom_topic
python3 tools/nav_goal.py --localization amcl --x 2 --y 0 --yaw 0
```

Both odom_topic values MUST be /sim/odom. The goal utility checks the actual navigator velocity input and refuses a requested mode mismatch before sending motion. It reports accepted goals/progress and records the detected mode in its JSON. It reads ground truth only for independent final-goal error evaluation, never to initialize or guide navigation.

## Frames and truth isolation

| Mode | Global correction owner | Local dynamic edge | Fixed base edge | Nav2 velocity input |
|---|---|---|---|---|
| ground_truth (default) | ground_truth_correction | odom->base_link, command dead reckoning | no base_footprint | /sim/ground_truth (debugging truth leak, deliberate) |
| amcl | upstream AMCL only | odom->base_footprint, command dead reckoning | base_footprint->base_link, RSP, nominal profile base_height | /sim/odom (provisional, not measured wheels) |

AMCL estimates planar map/base_footprint pose. base_link and scan mounts retain the physical nominal height in map/odom; the extra SDF frame is virtual and changes no physical mass, collision geometry or dynamics. Chassis/footprint XY origins and yaw axes coincide; their vertical displacement adds no XY velocity term for planar yaw-only motion. Tilting terrain is not supported by this nominal-height construction. The old ground-truth mode keeps its existing TF contract unchanged.

Ground truth stays bridged for evaluation but has no localization/command path in AMCL mode. Do not add a static map->odom transform, launch the ground-truth corrector separately, or run two navigation modes together. Every node uses simulation time. AMCL's upstream transform_tolerance=0.2 s is a TF validity horizon: map->odom is forward-dated by AMCL; /amcl_pose retains the scan stamp. This is not a claim of a future sensor measurement.

AMCL uses the upstream OmniMotionModel and likelihood-field sensor model. Motion noise, particle counts and sensor parameters are proposed baseline configuration, not fitted hardware values. Local odometry STILL integrates guarded commands; acceleration/contact/slip mismatch can introduce drift. AMCL correcting this drift establishes software integration, not real encoder fidelity. The 100 Hz generic IMU is not fused by AMCL. The mounted Livox and camera frames remain placeholders.

## Error recording

record_localization:=true is the navigation-launch default in both modes. The original C++ localization_error_recorder subscribes to physical world/base_link truth and TF, performs read-only lookups of map->base_link at the SAME truth timestamp (up to 10 Hz simulation time), and writes unique CSV files under results/. It never publishes TF, poses, commands or a navigation input. The launch prints the exact CSV path. Override results_dir:=/absolute/writable/path or disable with record_localization:=false.

CSV columns: epoch, simulation_seconds, gt_x/y/z/yaw, estimated_x/y/z/yaw, xy_error_m, yaw_error_rad. Map coordinates equal maze world coordinates. TF interpolation is allowed only inside its existing history; missing transforms are retried for up to 1 simulation second, then counted as dropped. There is no fallback to latest TF or extrapolation. An uninitialized filter produces missing samples, NOT zero error. Startup seeding wait therefore lowers whole-run coverage; inspect matched counts and the selected time interval when comparing runs.

Normal Ctrl-C shutdown flushes CSV and saves a same-stem JSON with matched/requested/dropped/pending counts, RMS/max XY and wrapped-yaw errors, clock epochs, and collisions=null. Zero matched samples give null error statistics, never a pass. Unexpected SIGKILL/power loss can prevent the summary; CSV is flushed at roughly one-simulation-second intervals. Recording does not measure collisions or path tracking error. GT-mode error results are only a consistency diagnostic because GT already guides navigation.

## Repeat the smoke scenarios, then a longer route

Restart and seed each independent trial. Run the existing open route, detour, cancel-after-3 and occupied-goal tests with --localization amcl; use docs/navigation.md coordinates. Confirm physical stopping and observer-noted contact separately. The recorded AMCL run covers open/detour/return goals, not AMCL cancellation or occupied-goal rejection.

For a longer drift/correction experiment, start a fresh seeded AMCL run and send these goals sequentially WITHOUT resetting or reseeding between them:

```bash
python3 tools/nav_goal.py --localization amcl --x 2 --y 0 --yaw 0
python3 tools/nav_goal.py --localization amcl --x -2 --y 2 --yaw 0
python3 tools/nav_goal.py --localization amcl --x 0 --y 0 --yaw 0
```

Stop the sequence if any goal fails; inspect logs/scan/TF before proceeding. Repeat the sequence only after all three succeed. Preserve each goal JSON and the continuous localization CSV. One host sequence succeeded; this is not yet a repeated benchmark. As a separate initialization test, restart and deliberately seed a small documented offset (for example x=0.15, y=-0.10, yaw=0.10) while keeping the actual spawn at origin; inspect correction before sending a goal. Do not move obstacles or relax tolerances to manufacture convergence.

## Troubleshooting

No map->odom before seed is expected. After seed, check map delivery, /sim/scan timestamps, odom->base_footprint, RSP's base_footprint->base_link and scanner transform, and whether AMCL receives scans. Only one node may publish map->odom. The unfiltered low scan may include tower self-returns; this remains a perception limitation to investigate if alignment is biased. Costmap footprint clearing does not itself filter AMCL's input. A validated upstream self-filter can be added if live evidence requires it.

No /amcl_pose: inspect initial guess/frame and lifecycle state. The pose is scan/filter-update driven, not promised at a fixed rate while stationary. Runtime diagnosis must distinguish filter updates from AMCL's TF republishes. No controller progress: confirm the 0.15 m DWB/checker tolerance consistency remains, inspect command-derived velocity input and estimated pose before tuning. Keep the 0.3 s wall-time gate watchdog; very low real-time factor can cause command expiry.

The agent sandbox still denies Gazebo sockets; native host validation is required. No physical UART nodes, firmware edits or hardware-calibrated limits are introduced by this mode.
