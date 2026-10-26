# Purdue source-backed integration contract — October 20, 2026

This is a read-only source audit, NOT a confirmed deployed hardware contract. No firmware/serial code is imported or launched by the simulator. Keep the current conservative provisional profile until controls/mechanical confirm the items below.

Inspected auto-aiming main c1c8eb13da6918eda0b01e65ecdb149c9527bcec and Embedded-Control main f9045990046a85d03fd4e7c3eb301c33ba250c91. The organization inventory exposed 47 repositories through the connection; current private/unlisted deployments cannot be inferred. The auto-aiming sentry branch was an ancestor of main when checked. Embedded-Control has additional branches; the flashed robot revision is unknown.

## Existing ROS/MCU boundary

Paths in auto-aiming:

* src/prm_control/control_communicator/src/ControlCommunicatorNode.cpp::nav_handler subscribes geometry_msgs/Twist on cmd_vel, copies linear.x/y and angular.z into the existing NAV packet, and sets state=1. No body-frame conversion, source arbitration or stale-input watchdog is added in that callback.
* include/messages.h (under that package) defines X/Y in m/s and yaw_rad in rad/s. PackageIn comments describe global position and gimbal orientation/velocity. A custom serial packet ALREADY exists; do not invent a new one.
* ControlCommunicator.cpp::start_uart_connection configures 1,152,000 baud, 8N1, no flow control. Node main hardcodes /dev/ttyTHS1. This is existing software configuration, not evidence of current wiring.
* read_uart publishes nav_msgs/Odometry on odom and odom->base_footprint TF using host receipt time. It publishes fixed base_footprint->base_link, base_link->laser/yaw_link and pitch_link->camera_link, plus dynamic yaw_link->pitch_link. It does not publish a full raw sensor_msgs/Imu stream or MCU acquisition timestamps.

Paths in Embedded-Control:

* control-base/devices/inc/jetson_orin.h and src/jetson_orin.c define the matching NAV fields and telemetry path, nominal telemetry period 4 ms. UART configuration is in control-base/typec-board-base/Core/Src/usart.c. Wire packing/partial-read behavior must be covered by offline tests before deployment; the existing ROS read function does not require a full packet-sized read before inspecting its contents.
* Sentry/src/chassis_task.c::Chassis_Process_Target_Velocity uses UART navigation translation when the remote right switch is UP: v_x_in_gimbal=-received_y, v_y_in_gimbal=received_x. Chassis_Ctrl_Loop then rotates this by the gimbal/chassis relationship. This is NOT our simulator's unmodified body-frame Twist contract.
* The MCU parses navigation.yaw_angular_rate, but the inspected active sentry chassis path does not use it as independent chassis yaw control. Chassis yaw instead follows the gimbal or uses spintop logic; integration of NAV yaw into the gimbal target is commented out in Sentry/src/gimbal_task.c. auto-aiming's existing Nav2 YAML also sets max_vel_theta/max_speed_theta=0. Do not assume a Twist angular.z command has our simulated physical effect.
* Sentry/src/robot.c gates enable/manual/autonomous behavior using the remote. Offline/right-switch-DOWN disables motors; UP selects navigation translation. This needs controls-owned confirmation and a bench acceptance procedure, not ROS inference.
* ORIN_NAV_TIMEOUT_MS=200 clears received navigation X/Y/yaw after nominal 200 ms without NAV data. Heartbeat/UART timeout is 3000 ms. The daemon period is 10 ms. Clearing received commands is NOT proof that separately controlled spin/follow yaw stops or that physical braking finishes within 200 ms.

## Candidate robot/sensor values (code-defined, not measured)

| Item | Source evidence | Simulator decision |
|---|---|---|
| Wheel geometry | Sentry/inc/chassis_task.h: diameter 0.15 m, center-to-wheel distance 0.225 m, mounting angle pi/4 | Record as candidates; do not replace proxy geometry automatically |
| Drive motors | Sentry/src/chassis_task.c: four M3508_PLANETARY channels; odometry motor order FL, BL, BR, FR | Suitable eventual kinematic contract after verification, not measured traction |
| Wheel scale ambiguity | control-base/algo/{inc,src}/omni_locomotion.* calls R a diameter but uses 1/R and motor-angle*R; motor API returns reduced radians | Controls must confirm effective wheel radius/calibration before adoption |
| Limits | Macros 2.0 m/s and 6.28 rad/s, but desaturation/rate-limiter calls are commented; spin logic has other rates | Retain simulation 0.5 m/s XY, 1 rad/s yaw; Nav2 currently lower. No physical limits inferred |
| MCU IMU | control-base/devices/{inc,src}/imu_task.* initializes BMI088, nominal 1 ms task, used for gimbal yaw feedback | Model/location/axes and raw ROS availability need confirmation; do not call it chassis-fixed |
| LiDAR | auto-aiming src/livox_ros_driver2/launch_ROS2/msg_MID360_launch.py: MID360, PointCloud2, 10 Hz, frame laser | Strong software evidence for MID360, not confirmation of installed sensor/mount |
| LiDAR orientation | config/MID360_config.json: roll=180 degrees | Confirm actual mount and driver extrinsic handling; do not blindly apply twice |
| LiDAR IMU | src/livox_ros_driver2/src/lddc.cpp publishes livox/imu in livox_frame while cloud uses configured laser frame | Must reconcile frame/extrinsic/timestamp semantics before any LIO; AMCL uses neither IMU |
| Mount candidates | ControlCommunicatorNode: base->laser (0.19,0,0.52) m, base->yaw (0,0,0.478), pitch->camera (0.1587,0,0.0475) | Historical software candidates, not a measured current tower/launcher chain |
| Base height | Node fixed base_footprint->base_link Z=0; legacy robot_rm.urdf Z=0.132 m | Different execution paths have different definitions; choose one authority, do not combine blindly |
| Mass/inertia | Legacy URDF uses 0.01 kg body and generic inertia/geometry; no reliable current mass properties found in inspected paths | Keep all simulator masses and envelope dimensions provisional; request CAD/measurements |

Telemetry position/velocity comes from control-base/algo/src/omni_locomotion.c::Update_Omni_Odometry and wheel-angle/IMU inputs. Jetson_Orin_Send_Data remaps position/velocity axes and sends IMU yaw. The velocity implementation is differentiated from accumulated world position, while the ROS packet comments describe a gimbal frame and the ROS odometry child is base_footprint. These conventions must be reconciled explicitly; neither a frame rename nor a blind planar rotation establishes a valid reference-point/velocity contract.

## Current simulation contract and approval gate

The simulation consumes base_link-origin, body-axis X/Y velocity and independent yaw rate (REP 103), never the real UART node. AMCL's virtual base_footprint is vertically displaced only; its XY origin/yaw matches base_link. The gimbal remains fixed neutral in the model. A future adapter must account for both axis rotation and omega cross r for displaced origins, with tests at rotated headings and nonzero offsets. Do not modify firmware or fabricate a protocol to resolve a software assumption.

Before implementing real integration, controls must confirm: flashed repo/branch/SHA; independent chassis yaw versus translation-plus-gimbal-follow policy; feedback pose/twist reference frames and origins; wheel scale/gear ratio; packet framing/timing, telemetry age and covariance; remote override and full-chassis timeout behavior. Mechanical must supply the full swept collision envelope, mass/COM/inertia, wheel arrangement and moving mount transforms. Sensor owner must confirm the installed MID360, IMU locations, driver output/extrinsics and acquisition timestamps. Only then select a hardware-informed robot profile and adapter acceptance tests.

Primary sources: https://github.com/PurdueRM/auto-aiming/tree/c1c8eb13da6918eda0b01e65ecdb149c9527bcec and https://github.com/PurdueRM/Embedded-Control/tree/f9045990046a85d03fd4e7c3eb301c33ba250c91. PurdueRM-Wiki main 6a43d4feeeb4510e91491c091d68dbd90136e8cc / gh-pages 61dd13fa2987867533c6447c0cd5b074b7cb1f41 was inspected: its mechanical pages describe older Standard robots, not measured current sentry CAD. No images, CAD archives or reference repositories are copied into this project.
