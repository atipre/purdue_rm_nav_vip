# Architecture — provisional omni slice, October 20, 2026

The default launch uses Fortress Physics, Sensors, Imu and upstream OdometryPublisher; one original Purdue GuardedOmniDrive system; one ROS–Gazebo bridge; one robot_state_publisher; and one C++ command gate. Target remains Ubuntu 22.04 / Humble / Fortress. No Classic plugins or runtime migration.

## Model and drive

The user confirmed omni capability. The photograph supports double-row omni-style wheels, an elevated frame/overhang, and a separate launcher assembly. Wheel kinematics and all numerical dimensions remain unconfirmed. The default YAML has a new provisional_omni profile; the older differential profile is an explicitly selected diagnostic.

Omni geometry is generated once into SDF and a matching URDF. Fixed box links represent the chassis, uprights, top beam and neutral launcher; each has an analytic mass/inertia. Explicit low-friction spherical contacts support the proxy. Decorative paired wheel disks are not an assertion about wheel count, axle layout, roller dynamics or encoder feedback. The tower mount is fixed to the chassis and launcher yaw/pitch are held fixed at neutral as reversible assumptions.

GuardedOmniDrive is a bounded planar body-wrench servo. It rotates measured world XY velocity into body axes, computes velocity error, limits the total planar force, rotates that force back to world axes, and limits yaw torque. Gravity and contacts remain the responsibility of Fortress physics. It applies no commanded Z/roll/pitch support. Stability, pushing against obstacles and braking must be measured on the host; the proxy is not a validated model of Purdue traction.

The simulator-side guard reuses the same tested CommandPolicy as the ROS gate. It independently clamps XY norm/yaw, rejects nonfinite/unsupported axes, and expires receipt freshness after 0.5 steady seconds. Expiration requests zero velocity through bounded braking forces, not an instantaneous freeze. A simulation pause does not refresh command age; stale commands are zero on resume. Backward simulation time clears the command/odometry state; restart the world for repeatable tests.

## Command and feedback path

```mermaid
flowchart LR
  Input[Selected manual OR autonomous Twist] --> Gate[C++ ROS command gate]
  Gate --> Bridge[One-way ROS-to-Gazebo bridge]
  Bridge --> Guard[Simulator watchdog and omni wrench proxy]
  Guard --> Physics[Fortress physics and contacts]
  Guard --> Odom[Open-loop command-integrated odom and TF]
  Physics --> Truth[Upstream world-pose OdometryPublisher]
  Sensors[Diagnostic scan and IMU] --> ROS[One-way Gazebo-to-ROS bridges]
  Truth --> ROS
  Odom --> ROS
```

All Twist axes and reference points are base_link. No velocity-reference rotation or displaced-origin conversion is needed in the current contract. XY saturation preserves direction and bounds total speed, including diagonal commands. Source selection is one subscription remapped at launch; inactive input is not consumed. Immutable gate parameters come from the selected YAML.

The ROS gate expires in 0.3 wall seconds and publishes at 50 Hz wall time. Its SIGINT/SIGTERM handler sends a final zero while the ROS context is alive; delivery is best effort if the bridge has already exited. The independent simulator guard handles disappearance of the gate/bridge command stream while Gazebo remains alive. The launch also requests coupled shutdown on any required-process exit. This is not a hardware emergency stop or a security boundary; ROS topics are not access-controlled.

Omni /sim/odom integrates the guarded command twist using exact constant-twist SE(2) integration and simulation dt. It starts at zero; pose is in odom and twist in base_link. It intentionally differs from actual physics under acceleration, braking and contact. It is neither measured wheel odometry nor a sensor-based estimate. /sim/ground_truth is independently produced from simulator world pose at the model origin, which coincides with base_link. Ground-truth TF is not bridged. Legacy differential mode instead uses built-in DiffDrive's wheel odometry.

## Collision evaluation

Contact evaluation is an independent physics branch: CollisionMonitor requests per-shape ContactSensorData, counts robot-wide episodes in PostUpdate at physics rate, and writes native CSV/JSON plus a one-way status bridge. It does not feed Nav2 or change contacts/forces. Only exact wheel/support-ground and self pairs are excluded; chassis-floor is counted. A heartbeat proves complete coverage and observed normal floor feedback before zero can be measured. Goal tools consume cumulative counters, so intermediate ROS status loss cannot erase brief contacts. Full definitions, freshness/reset rules and required host positive control are in collisions.md. No new world collision geometry or contact-sensor mounts are introduced.

## Sensors and transforms

The low scanner uses debug_scan_link, 720 horizontal rays, 0.1–12 m, 10 Hz. The generic IMU uses imu_link at 100 Hz. The tower's lidar_mount_link and launcher's camera_mount_link have no sensor plugins; no exact Livox model, camera intrinsics, acquisition pattern, per-point timing or IMU hardware placement is claimed. Fixed mounts are generated consistently into SDF and URDF. Self-returns and scanner field of view need runtime inspection before perception reuse.

Only the drive produces odom-to-base_link. robot_state_publisher owns the fixed structural/mount edges. Standalone sim has no map-to-odom publisher; navigation explicitly adds the correction below. All ROS nodes use_sim_time=true; steady time is used only for freshness and publication scheduling, not data timestamp generation. Namespace is single-robot root, data under /sim, global /tf and /tf_static, unprefixed frame IDs. No multi-robot support is implied.

## Ground-truth Nav2 baseline (initial host smoke trials recorded)

prm_sentry_bringup launches upstream map_server, NavFn, controller_server with DWB, behavior_server with Wait only, bt_navigator, a lifecycle manager and optional RViz. DWB samples X/Y/yaw; no PolarBear pursuit controller is copied. Baseline tuning precedes comparisons with alternative algorithms. The speed ceiling is 0.3 m/s total XY and 0.8 rad/s yaw, further bounded by the profile. Acceleration per XY axis is bounded so diagonal acceleration stays within the proxy limit. These are provisional software settings, not hardware constraints.

The official TurtleBot4 Humble maze has preserved collision geometry and poses. The build rasterizes all static boxes at 5 cm resolution into a self-contained map; thin boundary walls survive conservative cell/box intersection. Outside the 20 m square is unknown. No robot inflation is baked into the map. Unsupported rotated/mesh/moving obstacles fail map generation instead of producing a misleading map. A conservative rectangular footprint is projected from the selected robot's physical collision geometry, including high overhangs; costmaps add 2 cm padding. Profile geometry is still provisional.

Nav2 owns /sim/cmd_vel_autonomous while the gate selects that source. Only FollowPath produces nonzero motion; recovery behaviors clear costmaps and wait, not blind reverse or spin. An active manual subscription is never added. DWB and bt_navigator use the physical ground-truth twist for current velocity, not command-integrated odom twist. This deliberately leaks truth into the debugging mode and must change before evaluating sensor-based localization.

The C++ ground_truth_correction node is simulation-only and the sole map-to-odom publisher in this launch. It accepts world/base_link truth and odom/base_link dead reckoning. Map coordinates equal world coordinates, including the physical elevated base pose. With dead reckoning retained, it computes:
T_map_odom(t) = T_map_base_GT(t) * inverse(T_odom_base_dead_reckoning(t)).
Samples are matched at identical timestamps, or odom is interpolated between bracketing samples at the ground-truth timestamp (linear position, quaternion SLERP, maximum bracket 50 ms). No extrapolation or forward-dating is used. Buffers are bounded; stale/invalid/frame-mismatched input is rejected and backward clock jumps clear history. A warning identifies missing aligned input. The composed map-to-base transform therefore represents physical truth without counting movement twice. Unit tests cover displaced/rotated odom, yaw wrap, invalid poses and no extrapolation; live TF alignment remains a host check.

localization:=ground_truth remains the default, preserving the host-tested frame/velocity path. localization:=amcl is a mutually exclusive new mode: it removes the corrector, switches both Nav2 velocity consumers to /sim/odom, and launches upstream AMCL as the sole map-to-odom producer. No LIO is included. The generic IMU is not fused by AMCL.

AMCL uses diagnostic scans, the matching static map and upstream OmniMotionModel. It requires an explicit user/RViz initial map/base_footprint guess; it never initializes itself from truth. To keep a valid planar base without altering the GT baseline, only AMCL mode selects proxy odom->base_footprint at Z=0 plus RSP's fixed base_footprint->base_link at the nominal profile base_height. This is a virtual SDF frame and URDF root, not a physical body or second TF parent. XY origins/axes coincide, so vertical offset adds no planar-yaw velocity shift. No tilt/ramps are supported.

Command dead reckoning remains provisional local odometry: it is not wheel feedback and can diverge under the proxy's physical lag/contact. AMCL scans are sensor input, but this integration is not a model of physical encoder or LiDAR accuracy. Self-returns remain a live validation issue; costmap footprint clearing does not filter AMCL scans. Replacing the low scanner with a confirmed 3D LiDAR pipeline requires validating fields, scan pattern, timing, mounting and self-filtering. Firmware-specific dimensions, limits and transform candidates are documented without automatic adoption in purdue_hardware_contract.md.

The original C++ localization_error_recorder is a separate read-only evaluation branch. It queries estimated map->base_link at physical truth timestamps, uses bounded TF history without latest/extrapolation fallback, and records CSV plus coverage/RMS/max summary. No truth reaches AMCL, initialization or Nav2 through it. Ground-truth-mode errors only test consistency. AMCL post-dates its TF by the configured upstream validity horizon; the measurement evaluates the resulting Nav2 TF pose at each requested time, not just sparse /amcl_pose updates. Build/unit checks do not establish live localization or navigation performance. See amcl.md for runtime acceptance.
