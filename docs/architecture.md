# Architecture and implementation boundary

The shipped execution path is `sim.launch.py`: Fortress Physics + DiffDrive + OdometryPublisher + Sensors/Imu systems, `ros_gz_bridge`, one robot_state_publisher, one C++ command gate. It uses Ubuntu 22.04/Humble/Fortress, matching the reference simulator's `gz_version=6`. No runtime migration and no Classic plugin mixing. Binary packages supply the upstream algorithms; no extra source packages are imported.

`prm_sentry_description` owns a numeric YAML profile, an SDF template and the small Python model expander used by launch. It computes box/cylinder/sphere inertias and one matching fixed-sensor URDF from a single parameter set. This avoids an unavailable Xacro dependency without introducing a runtime description node. `prm_sentry_sim` owns a bounded 12×10 m world, spawning and bridges. `prm_sentry_interfaces` contains a real C++ runtime command policy, not custom message definitions. Bringup/evaluation packages will be added when their runtime implementations exist; there are no empty packages.

```mermaid
flowchart LR
  Manual[Manual Twist] --> Gate[C++ command gate]
  Future[Future Nav2 Twist] --> Gate
  Gate --> Bridge[ROS-Gazebo bridges]
  Bridge --> Drive[Fortress DiffDrive]
  Drive --> Wheel[Wheel odometry and TF]
  Sensors[Laser and IMU] --> Bridge
  Truth[World pose] --> Bridge
  Bridge --> ROS[ROS sensor and odometry topics]
```

Only one gate input is selected when launching. The graph's two input possibilities are mutually exclusive subscriptions. The gate does no frame rotation because both command reference point and axes are base_link. It rejects unsupported axes/nonfinite values, saturates supported axes, and uses steady time for a 0.3 s freshness watchdog even during a simulation pause. With unstamped Humble Twist it measures receipt age, not originating-command age. A future delayed network/hardware path needs a stamped command contract. SIGINT/SIGTERM requests a final zero before ROS context shutdown; delivery is best effort if the bridge has already exited. Crashing/killing the gate cannot guarantee stopping a separately running simulator because DiffDrive retains its last command. The launch shuts down the coupled simulation when the gate exits. This is a simulation policy, not a hardware emergency stop.

The provisional drive has physical wheel joints, two sliding sphere supports and collision geometry. No claim is made that its tire friction, mass, inertia or motion fidelity matches Purdue. Lateral motion would require replacing the drive model and policy with a confirmed holonomic implementation, then selecting an appropriate Nav2 controller. PolarBear's pursuit controller emits lateral velocity and is unsuitable for this differential profile. Planned initial navigation uses upstream NavFn plus DWB with zero Y samples and a body-footprint-derived costmap, not a custom planner.

## Localization modes and next vertical slice

Current mode is **manual wheel odometry only**. DiffDrive produces odom→base_link and wheel-integrated `/sim/odom`. `/sim/ground_truth` is a separate world-pose observation, not a localization estimate. There is no map→odom publisher, map server, Nav2 goal server or LIO node in the current launch.

Stage 3 will add mutually exclusive `localization:=ground_truth|amcl` bringup, after physical/sensor checks pass. Retain wheel odometry as the sole odom→base_link producer. In ground_truth mode compute a time-aligned correction:

`T_map_odom(t) = T_map_base_GT(t) * inverse(T_odom_base_wheel(t))`.

Define map axes against the training world and include the world→map origin convention. Account for the elevated base_link origin and spawn settling; use planar XY/yaw deliberately for Nav2. Do not publish the world pose as both transform edges, and do not call a static map→odom identity plus drifting wheel odometry “ground truth navigation.” In AMCL mode disable that correction publisher completely: AMCL alone produces map→odom from `/sim/scan`, the matching occupancy map and wheel TF. An optional later SLAM Toolbox mapping mode also exclusively owns map→odom. Ground truth remains available solely as independent evaluation data.

Generate the Stage 3 occupancy map from the training world's box footprints (same origin/resolution, walls and obstacles), or scan and save it with SLAM Toolbox. Check map alignment against Gazebo before goal trials. The baseline world is self-contained; no external PCD is needed. Sensor-based localization is a required later deliverable; ground truth does not demonstrate it.

A physically meaningful LIO path needs verified cloud field types, acquisition times/scan order, motion distortion, calibrated LiDAR↔IMU transforms, synchronized simulation timestamps and a matching prior map for relocalization. The current 2D scan has no per-point timing or 3D cloud. AMCL is therefore the chosen next localization baseline; adding fabricated time fields is explicitly excluded.
