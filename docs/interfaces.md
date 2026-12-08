# Interface contract — default omni mode

REP 103: meters, kilograms, seconds, radians; right-handed X forward/Y left/Z up; positive yaw counterclockwise. All commands use base_link axes at the base_link origin. The default odom is command dead reckoning, not wheel feedback. In the navigation launch, map equals the official maze's world coordinates.

Single robot: root ROS namespace, /sim data/commands, global /tf and /tf_static, unprefixed frame IDs. Namespace and frame-prefix support are not implemented.

| Topic/action | Type | Sole producer | Consumer | Frame / units | Timestamp | Requested rate |
|---|---|---|---|---|---|---|
| /clock | rosgraph_msgs/msg/Clock | Fortress bridge | all ROS nodes | simulation epoch, s/ns | simulator | physics stepping |
| /sim/cmd_vel_manual | geometry_msgs/msg/Twist | manual CLI or smoke script | gate if selected | base_link, m/s and rad/s | unstamped; steady receipt age | documented 10 Hz |
| /sim/cmd_vel_autonomous | geometry_msgs/msg/Twist | Nav2 controller_server (nonzero) | gate if selected | same | unstamped | 20 Hz sim while following |
| /sim/chassis/cmd_vel | geometry_msgs/msg/Twist | gate | bridge then omni proxy | same | unstamped | 50 Hz wall |
| /sim/odom | nav_msgs/msg/Odometry | GuardedOmniDrive bridge | inspection, ground_truth_correction | pose in odom, twist/base child in base_link | simulation time | 50 Hz sim |
| /sim/ground_truth | nav_msgs/msg/Odometry | upstream OdometryPublisher bridge | correction, Nav2 velocity input in GT mode, evaluation | pose in world, child base_link; SI | simulation time | 50 Hz sim |
| /sim/scan | sensor_msgs/msg/LaserScan | gpu_lidar bridge | inspection, local/global obstacle layers | debug_scan_link, m/rad | simulation sensor update | 10 Hz sim |
| /sim/imu | sensor_msgs/msg/Imu | Imu system bridge | inspection | imu_link, m/s² and rad/s | simulation sensor update | 100 Hz sim |
| /tf | tf2_msgs/msg/TFMessage | proxy bridge for odom/base; correction for map/odom | TF consumers | distinct edges below | simulation time | up to 50 Hz sim per edge |
| /tf_static | tf2_msgs/msg/TFMessage | robot_state_publisher | TF consumers | fixed structure and mounts | static geometry | transient-local startup |
| /map | nav_msgs/msg/OccupancyGrid | Nav2 map_server | static layer, RViz | map, 0.05 m cells | ROS sim time on load | transient-local on activation |
| /plan | nav_msgs/msg/Path | NavFn through planner_server | FollowPath via action, RViz | map, m/quaternions | ROS sim time | replan nominally 1 Hz |
| /local_costmap/costmap | nav_msgs/msg/OccupancyGrid | local_costmap | RViz/inspection | odom | ROS sim time | 2 Hz publication, 10 Hz update |
| /global_costmap/costmap | nav_msgs/msg/OccupancyGrid | global_costmap | RViz/inspection | map | ROS sim time | 1 Hz publication, 2 Hz update |
| /navigate_to_pose | nav2_msgs/action/NavigateToPose | bt_navigator server | tools/nav_goal.py or RViz client | map goals | ROS sim time | action |
| /navigate_through_poses | nav2_msgs/action/NavigateThroughPoses | bt_navigator server | later waypoint client | map goals | ROS sim time | action; client not supplied |

Requested rates are configuration, not observed performance. Sensor inspection uses Best Effort. Static TF uses Transient Local. Commands bridge ROS_TO_GZ only; clock/data/TF bridge GZ_TO_ROS only. No bridge loops. Every launched ROS node has use_sim_time=true. Gate/backend freshness uses steady elapsed time so pausing simulation does not indefinitely retain input.

## TF ownership

odom -> base_link: GuardedOmniDrive only.
base_link -> tower_left_link, tower_right_link, tower_link, gimbal_yaw_link, imu_link, debug_scan_link and proxy supports: robot_state_publisher.
tower_link -> lidar_mount_link: robot_state_publisher, provisional fixed relationship.
gimbal_yaw_link -> gimbal_pitch_link -> camera_mount_link: robot_state_publisher, fixed neutral relationships.
map -> odom: ground_truth_correction only in ground_truth mode OR upstream AMCL only in amcl mode; absent in standalone sim.

AMCL-mode override: the proxy alone publishes odom -> base_footprint (Z=0), and robot_state_publisher alone publishes fixed base_footprint -> base_link at nominal profile base_height. /sim/odom child_frame_id becomes base_footprint with identical aligned planar command velocities. Ground truth remains world/base_link. Sensor TF still descends from base_link. The physical model is unchanged and no second odom/base TF is published. AMCL's base_frame_id is base_footprint; other Nav2 base frames remain base_link. The original ground_truth/default standalone contracts above remain unchanged.

In AMCL mode both Nav2 odom_topic values are /sim/odom, and the correction node is absent. /sim/scan also feeds AMCL. New interfaces:

| Topic/service/output | Type | Producer | Consumer | Frame/units/time | Rate |
|---|---|---|---|---|---|
| /initialpose or /set_initial_pose | geometry_msgs/msg/PoseWithCovarianceStamped or nav2_msgs/srv/SetInitialPose | RViz or explicit seed utility | AMCL only | map/base_footprint, m/rad, current sim stamp | explicit initialization, not continuous truth |
| /amcl_pose | geometry_msgs/msg/PoseWithCovarianceStamped | AMCL | inspection/RViz | map/base_footprint, scan timestamp | filter updates, movement/scan driven |
| map->odom TF | tf2_msgs/msg/TFMessage | AMCL only in amcl mode | Nav2/inspection | map/odom, scan stamp + 0.2 s validity horizon | scan-driven publication |
| results/localization_MODE_ID.csv and .json | text CSV / JSON | localization_error_recorder | offline evaluation | map/base_link vs world/base_link at same physical timestamp; XY m, wrapped yaw rad | up to 10 Hz sim + normal-shutdown summary |

The recorder subscribes to /sim/ground_truth and TF but publishes no navigation input or transform. Matched/requested/dropped/pending/invalid counts accompany errors; missing alignment is never silently replaced with latest TF. Ground truth in AMCL mode is allowed only in evaluation/goal tools, not localization or initialization. Pose metrics do not imply collision-free motion. See amcl.md for complete timing/initialization semantics.

World ground truth is bridged as a message only; /sim/ground_truth_tf_unused is not bridged. Thus base_link never receives a second TF parent from world. The SDF model origin and physical base_link coincide, with the spawn height applied to the model. odom starts at the commanded planar origin with Z=0; world ground truth includes physical base height and settling.

The default URDF mirrors rigid box geometry and fixed mount/support frames. Decorative wheel rows are Gazebo-only visuals. There are no moving gimbal or wheel joint-state producers in this slice.

## Drive and freshness semantics

Supported default axes: linear.x, linear.y, angular.z. Total XY speed is clamped radially without changing direction. Z/roll/pitch commands above 1e-6 and all nonfinite components are rejected and clear preceding motion. Freshness is receipt age, not originating-command age because Humble Twist is unstamped. A delayed hardware/network command interface would need an explicit stamped contract.

The gate selects exactly one input subscription; this is ownership selection, not DDS access control. Direct commands can still be published to the backend, so the backend independently validates/clamps/expires them. start_gate:=false is reserved for check_backend_timeout.py in an isolated fresh world.

Navigation command ownership is autonomous only. Wait recovery publishes no moving commands. Nav2 lifecycle deactivation/cancellation can send zero through the controller/behavior interfaces; these belong to the same autonomous owner, not manual/autonomous arbitration. Do not launch a second command gate or another simulator. In GT mode Person 3 owns map-to-odom correction and Nav2; Person 1 owns clock, odom, world truth and sensors; Person 2 owns fixed-frame contract review and later estimated localization. Each dynamic TF edge still has exactly one producer.

Default timing: gate expires at 0.3 wall seconds; backend expires at 0.5 wall seconds if bridge/gate traffic disappears. The backend applies finite braking force; physical stopping time must be measured. Shutdown final-zero delivery is best effort, and coupled launch shutdown also stops Gazebo.

The legacy differential profile uses DiffDrive wheel odom/TF and lidar_link for its planar sensor. It rejects Y commands and has no independent backend watchdog. Do not compare its feedback semantics to omni command dead reckoning as if they were the same measurement.

## Collision evaluation (both localization modes and standalone simulation)

| Topic | Type | Producer / consumers | Frame / units | Stamp / rate |
|---|---|---|---|---|
| /sim/collision/status | ros_gz_interfaces/msg/ParamVec | Person 1 CollisionMonitor via one-way bridge / Person 3 goal and diagnostic tools | Aggregate, no TF frame; episode/step counts, booleans, seconds, scoped entity paths | Physics simulation time; 20 Hz plus episode onsets |

The monitor reads every robot collision's Fortress physics feedback at each unpaused physics step. It owns no TF or motion command. Ground support identities are exact configuration; body-floor contact is counted. Healthy zero requires full coverage plus observed normal floor contact; loss/invalidity is unknown. Native CSV/summary writing defaults on; results_dir is shared with navigation's localization recorder. The goal runner records a cumulative-counter window separately from action success; a pre-existing active contact is not collision-free even with zero new episodes. See collisions.md for schema, 0.1 s episode separation, resets, positive-control test and remaining live-validation requirement.

## November 9 evaluation and stress interfaces

| Topic / service | Type | Producer / consumers | Frame / units | Stamp / expected rate |
|---|---|---|---|---|
| /plan | nav_msgs/msg/Path | Upstream NavFn / DWB or MPPI and passive trajectory_recorder | map; meters | Planner simulation stamp; planning/replanning driven, not guaranteed fixed rate |
| /sim/scan_nav (scan stress only) | sensor_msgs/msg/LaserScan | C++ synthetic_scan_stress / AMCL and both obstacle layers | Original debug_scan_link; meters/radians | Original raw stamp; noise retains input rate, dropout intentionally reduces it stochastically |
| /NODE/get_state | lifecycle_msgs/srv/GetState | Each upstream lifecycle node / preflight | N/A | Wall-bounded read-only startup requests |
| /NODE/get_parameters | rcl_interfaces/srv/GetParameters | Existing ROS parameter services / preflight | Parameter-specific | Wall-bounded requests; mode, actual scan/controller and use_sim_time verification |

trajectory_recorder reads /plan and independent /sim/ground_truth, never publishes control/TF, and writes up to 10 Hz simulation-time CSV. Its same-world/map convention is specific to this maze. Synthetic odometry scaling changes the EXISTING sole odom/TF publisher's dead-reckoning pose/twist, not physics/truth or TF ownership. The scan stress node never changes stamps/frame or raw /sim/scan. Default nominal mode adds no scan node and preserves existing inputs. Benchmark isolation uses ROS_DOMAIN_ID plus per-trial IGN_PARTITION; it is single-robot execution, not multi-robot support or a hardware security boundary. See evaluation.md for exact measurement definitions, process ownership and unvalidated runtime checks.

## Hardware boundary

No UART node, firmware changes or custom ROS messages. Before real integration confirm the controls team's existing command and feedback contract, including whether yaw means rate or angle and whether forward follows chassis, gimbal or field.

For displaced reference points in identical axes, v_B = v_A + omega cross r_AB; then rotate axes if needed. A frame rotation alone does not handle origin displacement. Camera optical frames/intrinsics and moving gimbal feedback will be added only when their real convention is known.
