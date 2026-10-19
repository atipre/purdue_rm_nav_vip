# Interface contract

REP 103: SI units, right-handed X forward/Y left/Z up, positive yaw counterclockwise. REP 105: odom is continuous wheel odometry; map is a future global correction frame. Current simulator is a single robot with root ROS namespace. `/sim/` prefixes simulation data/commands; frame IDs deliberately remain `odom`, `base_link`, `lidar_link`, `imu_link`, `world`. `/tf` and `/tf_static` are global. No namespace launch argument or multi-robot support is claimed; a future namespace feature must change both frame IDs and TF topic routing together.

| Topic/action | Type | Producer (owner) | Consumers | Frame/reference | Units | Timestamp source | Expected rate |
|---|---|---|---|---|---|---|---|
| `/clock` | rosgraph_msgs/msg/Clock | Fortress via bridge (P1) | all ROS nodes | simulation epoch | s/ns | simulator | simulation stepping; inspect live |
| `/sim/cmd_vel_manual` | geometry_msgs/msg/Twist | CLI/teleop (P3) | gate only if selected | base_link origin/axes | m/s, rad/s | unstamped; steady receipt time | 10 Hz documented |
| `/sim/cmd_vel_autonomous` | geometry_msgs/msg/Twist | future Nav2 pipeline (P3) | gate only if selected | base_link origin/axes | m/s, rad/s | unstamped Humble output | planned 20 Hz |
| `/sim/chassis/cmd_vel` | geometry_msgs/msg/Twist | command_gate (P3) | bridge→DiffDrive | same base_link origin/axes | m/s, rad/s | unstamped | 50 Hz wall time |
| `/sim/odom` | nav_msgs/msg/Odometry | DiffDrive via bridge (P1) | inspection, future Nav2/AMCL (P2/P3) | pose in odom, child base_link | m, quaternion, m/s, rad/s | simulator | 50 Hz sim time |
| `/sim/ground_truth` | nav_msgs/msg/Odometry | OdometryPublisher via bridge (P1) | inspection; future correction/evaluation (P2/P3) | world→base_link | m, quaternion, velocities | simulator | 50 Hz sim time |
| `/sim/scan` | sensor_msgs/msg/LaserScan | gpu_lidar via bridge (P1) | inspection; future AMCL/costmap (P2/P3) | lidar_link | m, rad | simulator sensor update | 10 Hz sim time |
| `/sim/imu` | sensor_msgs/msg/Imu | Imu system via bridge (P1) | inspection; future fusion (P2) | imu_link | m/s², rad/s, quaternion | simulator sensor update | 100 Hz sim time |
| `/tf` | tf2_msgs/msg/TFMessage | DiffDrive via bridge (P1) | TF consumers | odom→base_link | m/quaternion | simulator | 50 Hz sim time |
| `/tf_static` | tf2_msgs/msg/TFMessage | robot_state_publisher (P1) | TF consumers | base_link→lidar_link/imu_link | m/quaternion | fixed geometry; transient local | on startup |
| `/navigate_to_pose` (future) | nav2_msgs/action/NavigateToPose | future bt_navigator (P3) | goal client/evaluation | map goals | m/quaternion | ROS sim clock | action, not stream |

Expected sensor/odometry rates are requested configuration rates, not measured results. `inspect_sim.py` reports observed rates in simulation time. Sensor subscriptions use Best Effort; TF static consumers need Transient Local. Only command traffic is ROS_TO_GZ; all sensor/clock/TF bridges are GZ_TO_ROS, preventing bridge feedback loops. Each ROS Node in the launch has use_sim_time=true; the gate's steady timer is a deliberate exception for watchdog elapsed time, not a separate timestamp epoch.

The laser is a 720-ray horizontal 360° scan, range 0.1–12 m, centered at the profile's lidar_pose. It is a generic planar scanner, not a Livox scan. Sensors are attached physically to base_link with local poses; `ignition_frame_id` explicitly assigns the corresponding URDF sensor frame. The IMU pose includes its mounting rotation. No claim of real sensor noise, rolling scan timing, IMU bias or synchronization suitable for LIO. Ground-truth twist conventions and sensor headers must be inspected at the installed Fortress version before downstream consumers rely on them.

Exactly one producer per TF edge:

| Edge | Current producer | Future mode restriction |
|---|---|---|
| map→odom | absent | ground-truth correction OR AMCL OR mapping, never simultaneously |
| odom→base_link | DiffDrive TF bridge | retain when global localization added; disable before substituting fused odometry |
| base_link→lidar_link | robot_state_publisher fixed mount | never duplicate with static_transform_publisher |
| base_link→imu_link | robot_state_publisher fixed mount | same rule |

World ground truth is bridged as data only; its TF output is not bridged. No world→base_link edge is added to the ROS TF tree, so it cannot give base_link two parents. The full wheel model is SDF-only; the URDF is intentionally a base/sensor TF description and there is no joint-state publisher in this slice.

Future hardware integration must agree with the controls team on velocity reference axes AND reference point. If moving a twist from point A to point B, `v_B = v_A + omega × r_AB` in the same axes, then rotate axes as needed; rotation alone cannot account for a displaced origin. Do not assume the existing UART field named yaw_rad is a yaw-rate contract. Confirm sign, units, freshness, acknowledgements and feedback timestamps before any live adapter is implemented. Simulation topics never connect to UART by default.
