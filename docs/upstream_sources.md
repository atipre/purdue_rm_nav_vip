# Source provenance and dependency decisions

No PolarBear robot meshes, maps, controllers, firmware protocol or runtime implementation were copied into the Purdue packages. The shared command policy, omni body-wrench proxy, SE(2) integration, model generation, launch and test scripts are original project implementation under the repository's Apache-2.0 license.

## Inspected references

Exact repository/submodule revisions are in reference_revisions.json. Historical findings are in reference_audit.md. Selected snapshots live outside the project at ../references/source_snapshots. Verify their retained bytes from the parent workspace with:
`sha256sum -c purdue_sentry_nav/docs/reference_snapshot.sha256`.
This inventory describes the retained text snapshots, not complete Git checkouts.

PolarBear navigation 12c4da5318e114044c9d897dd7044b33470f14ff informed one-way bridge design, explicit velocity frames, and local odometry versus global correction separation. Companion simulator b42d7832500e5a9ad31a09c2edc7bc4fe5b5ce03 informed Fortress system composition. Purdue auto-aiming c1c8eb13da6918eda0b01e65ecdb149c9527bcec identifies existing hardware/TF integration boundaries. These are references, not proof of Purdue hardware fidelity.

rmoss_gazebo 7443ff06c345752d0e23172c479d99b27207e2c7, rmoss_gz_plugins/plugins/mecanum_drive2/MecanumDrive2.cc was inspected. Its direct chassis wrench/PID approach and ground-truth odometry are documented in the audit. It was not adopted: wheel arrangement and gimbal command semantics do not yet match confirmed Purdue inputs. The new proxy explicitly transforms world feedback into body axes and supplies its own simulator-side receipt watchdog.

## Fortress source assessment

Installed binary Gazebo: 6.18.0. Inspected official Gazebo source tag ignition-gazebo6_6.18.0, commit b90cd2c41a193102d6951857c2d83e13f59bb64b:
https://github.com/gazebosim/gz-sim/tree/b90cd2c41a193102d6951857c2d83e13f59bb64b

src/systems/velocity_control/VelocityControl.cc and .hh: built-in VelocityControl supports generic body velocity commands but retains the last target without a receipt timeout. It was not selected because the approved slice needs backend stale-command stopping and bounded force/contact behavior.
src/systems/odometry_publisher/OdometryPublisher.cc: reused unchanged as a binary plugin for physical world-pose observations, separate from command dead reckoning. Its TF output is deliberately unbridged.
Installed LinearVelocityCmd/Link headers clarified entity-frame commands versus world-frame feedback and Link.AddWorldWrench behavior. The new backend uses the public Fortress Link API rather than copying either upstream implementation.
The installed MecanumDrive system was identified but not selected: omni capability alone does not establish mecanum wheel geometry.
Fortress 6 has no ISystemReset interface; the implementation detects backward simulation time and clears command/dead-reckoning state instead. Restart is the supported repeatable-trial procedure.

The source checks justify a small custom runtime system for the proxy/watchdog. Physics, contact resolution, sensor generation, ROS message conversions, model spawning and ground-truth publication remain upstream components. No Nav2 algorithm is reimplemented.

## Contact measurement source assessment — October 26, 2026

Inspected the same Fortress 6.18.0 source revision b90cd2c41a193102d6951857c2d83e13f59bb64b: src/systems/contact/Contact.cc, ContactPrivate::CreateSensors/UpdateSensors and ContactSensor::Publish; src/systems/physics/Physics.cc, PhysicsPrivate::UpdateCollisions. The standard contact system requests ContactSensorData per monitored collision, but its transport publisher emits only nonempty contact lists. Physics fills requested components every update, clears empty data, and supplies collision entity IDs (names are optional) plus positions. See https://github.com/gazebosim/gz-sim/blob/b90cd2c41a193102d6951857c2d83e13f59bb64b/src/systems/physics/Physics.cc and the neighboring contact/Contact.cc.

The original Purdue model-level monitor uses that public component API, retains upstream contact resolution, samples each physics step and adds cumulative episodes, explicit backend/coverage health and native files. Stock nonempty-only transport cannot by itself distinguish no collision from a missing sensor/backend or provide an empty heartbeat. This justifies the small C++ evaluation system; no contact solver or upstream implementation is copied. Exact hierarchy lookup and contact-feedback requests are tested with a real EntityComponentManager without starting Gazebo.

Installed ROS–Gazebo bridge 0.244.26 headers and matching official source ros_gz_bridge/src/convert/ros_gz_interfaces.cpp were inspected: convert_gz_to_ros(Param, ParamVec) preserves header and flat typed names. The monitor reuses ignition.msgs.Param -> ros_gz_interfaces/msg/ParamVec unchanged, not a custom ROS message. Source: https://github.com/gazebosim/ros_gz/blob/0.244.26/ros_gz_bridge/src/convert/ros_gz_interfaces.cpp. New counter, registry helper, plugin, parser, diagnostics and tests are original Apache-2.0 project code. No source dependency or maze asset is added.

## November 9 MPPI assessment and original evaluation code

Installed nav2_mppi_controller is 1.1.20-1jammy.20260908.012051. Inspected its installed motion_models.hpp, models/optimizer_settings.hpp and mppic.xml plus official Navigation2 tag 1.1.20 nav2_mppi_controller/README.md and src/optimizer.cpp. Motion model Omni supports lateral control; model_dt is tied to the 20 Hz controller period. This Humble revision has no newer ax_max/ay_max-style optimizer constraints, so such parameters are NOT invented. Reuse is through unchanged binary plugins. Reference: https://github.com/ros-navigation/navigation2/tree/1.1.20/nav2_mppi_controller.

The parameter structure in new config/mppi.yaml is adapted from that Apache-2.0 README example, with attribution retained: Omni instead of differential, reduced matched component limits, full-footprint CostCritic, a shorter/lower-batch proposed CPU workload, no forward-preference/path-heading bias and no visualization. Critic weights/other source-default-like fields are provisional settings, not tuned results. Default DWB is untouched; dwb_matched is the explicit speed-envelope comparator. No PolarBear controller or MPPI implementation is copied into the project.

The original preflight checks lifecycle state rather than assuming an action endpoint is active. AMCL pose QoS/service/initialization behavior was rechecked against nav2_amcl/src/amcl_node.cpp at tag 1.1.20 (reliable transient-local pose publication). The new C++ trajectory and synthetic-scan processors, pose-stop diagnostics, isolated runner/reporting, static scenario checks and read-only CAD preparation are original Apache-2.0 project code. No custom ROS messages or additional source dependency imports are introduced. The team CAD is user-confirmed current design, not an upstream asset licensed for automatic redistribution; only small original handoff metadata is added, never CAD/images.

## Licenses

Project source: Apache-2.0; standard license text retained as LICENSE.
Gazebo / ROS–Gazebo / robot_state_publisher are binary dependencies under their respective upstream licenses; no source was vendored.
PolarBear root navigation/companion and rmoss sources carry Apache-2.0 notices.
Point-LIO and the pointcloud_to_laserscan fork declare BSD; Point-LIO also contains separately licensed third-party code. Terrain packages declare BSD in manifests while inspected files carry Apache headers. Preserve both sets of notices and resolve provenance before any future source adaptation.
Purdue control_communicator manifest has a TODO license declaration; it was inspected but not copied.
Source snapshots retain the acquired headers/licenses and remain outside the build workspace.
The robot photo was supplied by the user as reference evidence. No separate redistribution license is inferred, and it is not required by the installed simulator.

## Official TurtleBot4 maze adaptation — October 20, 2026

Source: https://github.com/turtlebot/turtlebot4_simulator/tree/0ea4a60c51e49ed4a9e25b4f9971ff0f0c9a08fe (Humble branch revision inspected).
Inspected README.md, LICENSE, turtlebot4_ignition_bringup/package.xml and worlds/maze.sdf, plus repository tree. This is an official simulation environment, not a RoboMaster arena or navigation benchmark with an achieved score.

Adapted file: turtlebot4_ignition_bringup/worlds/maze.sdf -> src/prm_sentry_sim/worlds/turtlebot4_maze.sdf. All 41 collision shapes and model/link/collision poses were compared against the fetched source and preserved. It is a flat plane with 40 axis-aligned boxes, no ramps, meshes, nested includes or remote assets. The adaptation adds Fortress Sensors/Ogre2 and Imu systems, uses 1 ms steps and 9.81 m/s² gravity, and removes placeholder __default__ plugins and schema-invalid link/static and collision/material tags. SDFormat validation then passes. The original obstacle arrangement is not retuned to make the Purdue robot pass.

Raw fetched world SHA256 (without trailing newline): f8efe4e456e4152ed94d330e5c52a168b7acbbfb759bc589bd8d2d092f1e62d2. Adapted world SHA256 after trailing-whitespace cleanup: af58e52fcd801916f6853d2800e58acaec05d83084776611632fdb32e1a1b68a. The build-generated map retains a digest of its input world in maps/PROVENANCE.txt. It is an offline derived asset, not a runtime perception shortcut or measured map accuracy result.

Copied license: upstream LICENSE -> src/prm_sentry_sim/licenses/TURTLEBOT4_LICENSE. Added attribution/change inventory in TURTLEBOT4_NOTICE, installed beside the world. Upstream has no repository NOTICE or per-world copyright header to retain. No TurtleBot4 robot description, controller, meshes or launch implementation is copied. Nav2 is reused through installed Humble binary packages; Purdue launch/config/BT files and map generation are original project work.

## AMCL and Purdue hardware-contract assessment — October 20, 2026

AMCL is reused unchanged from the installed Humble nav2_amcl 1.1.20 binary, not vendored. Official Navigation2 source at tag 1.1.20 was inspected: nav2_amcl/src/amcl_node.cpp, nav2_amcl/include/nav2_amcl/amcl_node.hpp and nav2_amcl/src/motion_model/omni_motion_model.cpp. Lifecycle/initial-pose handling, SetInitialPose service, planar base frame and forward-dated global correction informed the original launch/configuration. See https://github.com/ros-navigation/navigation2/tree/1.1.20/nav2_amcl. The C++ read-only error recorder, pose-seeding utility and AMCL launch integration are original project source; no upstream algorithm was copied or reimplemented.

Read-only Purdue organization inspection found Embedded-Control main f9045990046a85d03fd4e7c3eb301c33ba250c91 and reconfirmed auto-aiming main c1c8eb13da6918eda0b01e65ecdb149c9527bcec. The exact relevant files/symbols and remaining command/yaw/frame ambiguities are recorded in purdue_hardware_contract.md and reference_revisions.json. No firmware, UART implementation, historical URDF or Livox driver was copied or imported. Source constants are candidates requiring deployed-revision and mechanical confirmation, not calibrated simulator parameters.
