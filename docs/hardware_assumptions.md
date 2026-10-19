# Hardware questions and provisional values

No current chassis measurements were supplied. ALL YAML numeric values are placeholders; inferred software integration evidence is separately listed below. No placeholder is described as measured or Purdue-accurate.

| Required input | Current evidence / provisional choice | Impact | Owner to obtain |
|---|---|---|---|
| Chassis kinematics, wheel count/roller geometry | Current upstream Purdue model uses planar motion; UART has X/Y fields. Neither proves the current sentry drive. Provisional two-wheel differential drive | Replaces drive system, policy Y-axis rules and Nav2 controller | P1 + controls |
| CAD and collision envelope | No confirmed CAD; box 0.60×0.45×0.20 m | Passage clearance, footprint, collision evaluation | P1 |
| Chassis mass/center of mass/inertia | 20 kg body, analytic box inertia; 0.5 kg per wheel and 0.1 kg per caster | Stability, traction and acceleration fidelity | P1 |
| Wheel geometry/material | radius 0.10 m, width 0.04 m, separation 0.54 m; friction coefficient 1; sliding support friction 0 | Odometry scaling and contact behavior | P1 |
| Base reference point/height | base_link at body center, nominal world Z 0.22 m; spawn +0.005 m clearance | Odometry origin and map/ground-truth correction | P1/P2 |
| LiDAR type, mounting xyz/rpy, obstructions | Generic planar 10 Hz scan; lidar_pose `[0.15,0,0.18,0,0,0]` relative to body center | Scan geometry/localization; cannot assert MID360 fidelity | P2 + P1 |
| IMU type/rate/axes/extrinsics/noise | Generic ideal 100 Hz IMU at base origin | Fusion, calibration, covariance and future LIO feasibility | P2 |
| Sensor on chassis versus moving gimbal | Fixed chassis sensor in baseline | Whether dynamic gimbal TF is required | P2 |
| STM32 chassis command/feedback contract | Existing ControlCommunicatorNode has Twist input/UART and odom output, but current firmware contract unconfirmed | Units, signs, reference point, message ownership, rate, failure handling | P3 + controls |
| Speed/acceleration bounds | Gate ±0.5 m/s, ±1 rad/s, 0.3 s watchdog are provisional simulation defaults | Controller tuning and later safety constraints | P3 + controls |
| Field and navigation goals | Small synthetic world; no external arena fidelity claim | Map, scenarios, competition constraints | shared |

Parameter source: `src/prm_sentry_description/config/provisional_diff_drive.yaml`; C++ limits are immutable ROS parameters on command_gate. Base mass and gear masses are distinct; total provisional mass is 21.2 kg, not a claim of measured robot weight. Sensor mounts currently add no independent collision mass. Joint and inertial axes are documented by the source model; wheel collision cylinders rotate around Y.

Software facts inferred from audited code: Purdue's `src/prm_autobot_2023/launch/lidar_control_launch.py` launches `msg_MID360_launch.py`; ControlCommunicatorNode publishes base_link→laser at `[0.19,0,0.52]` and base_link→yaw_link at Z 0.478. These are historical/current repository configuration values, not verified physical mounts, so they were not copied into the provisional profile. Confirm authoritative TF ownership before combining with auto-aiming; that node already publishes chassis/sensor transforms.
