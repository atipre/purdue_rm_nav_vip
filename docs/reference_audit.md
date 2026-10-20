# Reference audit — October 19, 2026

## Acquisition and reproducibility

Workspace was empty apart from protected metadata directories; no applicable parent AGENTS.md or existing reference checkout was found. A separate local `purdue_sentry_nav/.git` was initialized, with no remote or identity configuration. These exact acquisitions were attempted from the parent workspace, independently:

```bash
git clone --recurse-submodules https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav.git references/pb2025_sentry_nav
git clone https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator.git references/rmu_gazebo_simulator
git clone https://github.com/PurdueRM/auto-aiming.git references/purdue_auto_aiming
```

Each failed with `fatal: unable to access 'https://github.com/...': Could not resolve host: github.com`. No Git checkout or submodule initialization was possible. Read-only GitHub connector requests to commit/tree APIs and revision-pinned raw source URLs succeeded. Selected text source snapshots are retained in `../references/source_snapshots/{nav,sim,purdue,...}/`; these are **not complete repositories or a reproduced upstream build**. Commit API responses, not branch names or abbreviated hashes, identify the following inspected revisions:

| Repository | Exact commit |
|---|---|
| [pb2025_sentry_nav](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav/tree/12c4da5318e114044c9d897dd7044b33470f14ff) | `12c4da5318e114044c9d897dd7044b33470f14ff` |
| [rmu_gazebo_simulator](https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator/tree/b42d7832500e5a9ad31a09c2edc7bc4fe5b5ce03) | `b42d7832500e5a9ad31a09c2edc7bc4fe5b5ce03` |
| [Purdue auto-aiming](https://github.com/PurdueRM/auto-aiming/tree/c1c8eb13da6918eda0b01e65ecdb149c9527bcec) | `c1c8eb13da6918eda0b01e65ecdb149c9527bcec` |

All navigation gitlinks from `.gitmodules`/the recursive tree are recorded in [reference_revisions.json](reference_revisions.json), including controller `b542c5794b91fba2bb3fe2cbdc72fcf854fedb1a`, Point-LIO `e85e79558cf746f6699888a54285fe48b3b0ac71`, small_gicp_relocalization `1df063ee6f67b592e1da47e2a21ded00321c0906`, scan conversion `5efaa8ba391bf4450a02cc5bb794b586c9f7d267`. Purdue's current tree contains `src/pointcloud_to_laserscan` gitlink `7e1a30ff261fbfc943341c87aee9f8a0933dd94a`; it was recorded, not recursively cloned or independently audited at that revision. Companion has no gitlinks at this revision; its source dependencies are separate repositories listed below. Snapshots remained outside the new project's src and were not edited after acquisition; a checksum inventory accompanies this audit.

## Navigation bringup and obstacle path

Read both root READMEs, Dockerfile, `.gitmodules`, package manifests, simulation/reality/localization/SLAM/bringup/navigation launches, simulation Nav2 YAML, map metadata and navigate-to-pose behavior tree. Paths below are relative to the named repository, and symbols are from inspected source.

`pb2025_nav_bringup/launch/rm_navigation_simulation_launch.py::generate_launch_description` sets namespace `red_standard_robot1`, use_sim_time=True, world `rmuc_2025`, computed occupancy YAML and prior PCD paths. It starts the point-cloud converter, navigation bringup, joystick and optional RViz. Its included `bringup_launch.py` selects SLAM versus localization and includes navigation; neither launch starts the companion simulator. Launch the simulator separately. Reality entry starts Livox and optionally a description publisher, with real-time defaults. Thus the two entry points are not interchangeable sensor setups.

`launch/localization_launch.py` starts Point-LIO and map_server plus small_gicp_relocalization, in composed or separate-node variants. `slam_launch.py` starts Point-LIO with saving enabled, SLAM Toolbox, an identity map→odom static publisher and scan conversion, disabling GICP. The parameter graph, not just the root README, determines TF ownership.

`config/simulation/nav2_params.yaml` uses gimbal_yaw_fake as navigation base, `odometry` feedback, NavFn global planning and the omni PID pursuit controller. Local/global costmaps use `pb_nav2_plugins::IntensityVoxelLayer` on terrain_map/terrain_map_ext, filtering height encoded as intensity. `behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml` replans at 3 Hz with clear-costmap recovery and BackUp; its 1 m/s, 1 m backup is a reference default, not a Purdue-approved behavior. `map/simulation/rmuc_2025.yaml` specifies 0.05 m cells, origin `[-3.58,-9.44,0]` and `rmuc_2025.pgm`. This map belongs to the upstream arena, not the new world. The tree includes occupancy images; the matching prior PCD is not in Git.

`terrain_analysis/src/terrainAnalysis.cpp` consumes lidar_odometry and registered_scan, publishes terrain_map in odom, and sets final point intensity to relative terrain height (`disZ`; no-data obstacle points use vehicleHeight). `terrain_analysis_ext/src/terrainAnalysisExt.cpp` consumes the local terrain/cloud path, builds extended terrain_map_ext and publishes in odom. The simulation YAML sets localTerrainMapRadius=4 m for the extended stage. Intensity is an obstacle metric here, not LiDAR reflectivity.

The pinned `pb_nav2_plugins/src/layers/intensity_voxel_layer.cpp` reads float x/y/z/intensity and rejects points outside configured intensity bounds. The pinned `pointcloud_to_laserscan/src/pointcloud_to_laserscan_node.cpp::cloudCallback` similarly reads intensity and filters min/max intensity as well as height/range. It creates its cloud subscription when scan consumers exist. SLAM launch remaps cloud_in to terrain_map_ext and scan to obstacle_scan; navigation costmaps can consume clouds directly. Importing both this fork and a binary/source package with the same name would cause a duplicate package conflict. The Purdue slice instead publishes a native LaserScan and needs neither package.

## Controller, odometry and frames

`pb_omni_pid_pursuit_controller/src/omni_pid_pursuit_controller.cpp::computeVelocityCommands` implements nav2_core Controller's TwistStamped method, transforms the plan into `costmap_ros_->getBaseFrameID()`, computes a lookahead direction, then outputs `linear.x=lin_vel*cos(theta_dist)`, `linear.y=lin_vel*sin(theta_dist)` and yaw rate. This is holonomic pursuit, not differential-drive steering. Humble controller-server command output is unstamped Twist (also explicitly noted by fake_vel_transform source); do not confuse the plugin method return type with the public command topic type. The controller's returned header is copied from the input pose despite body-frame velocity calculations, another reason to verify the actual topic frame contract before reuse. We did not import it into the differential baseline.

`loam_interface/src/loam_interface.cpp::odometryCallback` obtains base_frame→lidar_frame once and composes it with incoming LIO pose; `pointCloudCallback` transforms registered clouds into odom. `sensor_scan_generation/src/sensor_scan_generation.cpp::laserCloudAndOdometryHandler` synchronizes cloud/odometry, composes LiDAR-to-base extrinsics, publishes odom→base_frame and a separate robot_base_frame odometry, and inverse-transforms registered cloud into the LiDAR frame. At the inspected simulation YAML, base_frame is **base_footprint**, robot_base_frame is **gimbal_yaw**, and lidar_frame is **front_mid360**. This is more precise than the README's shorthand odom→chassis. Its velocity finite differences use steady wall time; playback/simulation-speed behavior needs validation before reusing those twists.

`fake_vel_transform/src/fake_vel_transform.cpp::transformVelocity` rotates planar velocity by the tracked yaw and adds spin_speed; `publishTransform` publishes a counter-yaw fake base frame. It synchronizes odometry with local_plan because Humble cmd_vel is unstamped. It does not include a displaced-reference-point omega×r term. These observations do not establish a broken upstream TF tree: correctness depends on actual configured origins and consumers. The Purdue slice chooses the same base_link origin for all commands, omits scanning gimbal behavior and has no need for these adapters. Future hardware/gimbal integration must explicitly handle displacement.

## Point-LIO compatibility limits

Pinned Point-LIO README requires synchronized IMU/LiDAR and per-point timing. `src/preprocess.h` defines Velodyne x/y/z/intensity/time(float)/ring(uint16), Ouster t and other device-specific layouts; Livox uses CustomMsg with offset_time/line/tag. `src/preprocess.cpp::process` scales configured SEC/MS/US/NS time units to milliseconds; `velodyne_handler` consumes time, or estimates it from scan yaw when absent. `laserMapping.cpp::publish_odometry` actually emits parent **camera_init**, child **body**; optional TF child is aft_mapped. Registered world clouds are labeled camera_init. The README's lidar_odom term describes its conceptual initialization frame, not the emitted literal frame ID at this revision. Do not silently substitute one string for the other.

`ign_sim_pointcloud_tool/src/point_cloud_converter.cpp::lidarHandle` reads XYZ, generates intensity=0 and ring from elevation, and sets `time=(point_id % horizon_scan)*0.1/horizon_scan`. It preserves the original header. This is synthetic timing over 0.1 s, not evidence of simulated LiDAR acquisition motion. The companion `mid360/model.sdf.xmacro` requests 20 Hz (0.05 s) while the converter assumes 0.1 s; navigation YAML sets timestamp_unit=2 (microseconds), while the formula numerically resembles seconds and is then scaled by 1e-3 into milliseconds in this Point-LIO parser. These are concrete configuration inconsistencies to investigate in a reference demo, not a claim that a demo was observed failing. No arbitrary time field is used in the Purdue baseline.

`small_gicp_relocalization/src/small_gicp_relocalization.cpp::loadGlobalMap` loads a PCD and uses base→LiDAR TF to adjust its origin. `registeredPcdCallback` accumulates registered clouds; `performRegistration` aligns them to the prior at a nominal 2 Hz; `publishTransform` sends map→odom at nominal 20 Hz using last_scan_time+0.1 s. It needs an appropriate prior cloud and initialized frame alignment. Its output is a global correction, not an additional odom→base transform. The 2D Purdue sensor baseline selects later AMCL instead.

## Companion simulator and dependency decisions

`rmu_gazebo_simulator/launch/gazebo.launch.py` chooses `gz_version=6`, and bridges clock. `bringup_sim.launch.py` reads config/gz_world.yaml, starts Gazebo, robot spawning and a referee subsystem. `spawn_robots.launch.py` expands `pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro` using **xmacro** (distinct from ROS Xacro), converts SDF to URDF using sdformat_tools, spawns through ros_gz_sim/create, starts rmoss_gz_base, one robot_state_publisher and per-robot bridge. `config/ros_gz_bridge.yaml` bridges chassis_odometry_gt, joints, camera, RPLidar scan, MID360 cloud and IMU using ignition message types. `resource/worlds/empty_world.sdf` explicitly loads Physics/UserCommands/SceneBroadcaster/Sensors(Ogre2)/Imu and a local ground plane. Our world uses this system composition pattern with new geometry.

Companion `dependencies.repos` pins:

| Dependency | Revision | Purdue baseline decision |
|---|---|---|
| sdformat_tools | `47c2d1a37372281e5627d444f7537efc0bba11df` | no import; simple fixed sensor URDF generated locally |
| rmoss_interfaces | `424f50c831b3e74fa72446969362cdabb2e22cd1` | no competition custom messages needed |
| rmoss_core | `8209ec517dfbb7ecac613cf0c9534d67ff918b7d` | no import |
| rmoss_gazebo | `7443ff06c345752d0e23172c479d99b27207e2c7` | chassis/plugin source inspected, not imported |
| rmoss_gz_resources | `b5c759f08844dfda19c79aa870866ace8d4c7b3a` | large robot/arena resources unnecessary |
| pb2025_robot_description | `a0541dddcbfe376f369a6345b532a10923ad9149` | sensor/model source inspected, not imported |

At the pinned description, simulation_robot explicitly loads **MecanumDrive2** with four named wheel joints. Its implementation exists in `rmoss_gz_plugins/plugins/mecanum_drive2/MecanumDrive2.cc`: Configure resolves chassis/joints and subscribes model-name/cmd_vel; PreUpdate runs velocity PIDs and applies a world wrench to the chassis, and UpdateOdometry uses simulator chassis pose. This is not simply missing-plugin evidence, nor a detailed roller-contact simulation. `rmoss_gz_base/src/chassis_controller.cpp::update` rotates gimbal-referenced XY commands using cur_yaw, while `gz_module/gz_chassis_actuator.cpp::set` forwards Twist into Ignition. The Purdue baseline does not assume these gimbal velocity semantics.

The pinned `resource/xmacro/simulation_robot.sdf.xmacro` has chassis-fixed RPLidar and tilted MID360 plus gimbal-mounted camera. `resource/models/mid360/model.sdf.xmacro` defines an IMU at 200 Hz and 32×1875 gpu_lidar rays; its calling mount is `[0.16,0,0.18,pi/6,0,pi/2]`. Both IMU and lidar use front_mid360 frame, with the lidar sensor additionally offset Z=0.03 m inside that link. These are PolarBear assumptions, not copied Purdue mounts. Raw simulated cloud field availability must still be inspected at runtime. We do not claim a particular live field layout was measured.

The root READMEs target Ubuntu 22.04/Humble/Fortress and may offer NVIDIA container commands; those commands are not proof that this host has a GPU. No renderer or upstream demo ran. Attempted `ros2 launch rmu_gazebo_simulator gazebo.launch.py` and navigation simulation entry both reported package-not-found because clones/dependencies are unavailable. Missing upstream prior PCDs and uninstalled small_gicp are additional known setup requirements, not observed algorithm failures.

## Purdue integration findings

At `c1c8...`, **src/prm_autobot_2023 exists** and package.xml names the package prm_autobot_2023. Its README describes AMCL/map navigation, SLAM mapping, match_start gating and scripted goals. `launch/autobot_launch.py` selects maps/Klondike.yaml; params/nav2_params.yaml configures AMCL on scan with base_footprint, DWB and NavFn, navigation base_link and laser sensor frame. `launch/lidar_control_launch.py` starts control_communicator, Livox msg_MID360_launch.py and pointcloud_to_laserscan.py; that conversion launch remaps /livox/lidar and filters height/range. This gives a concrete historical scan/AMCL integration baseline, not confirmation of the physical current sensor.

`urdf/robot_rm.urdf` includes **libgazebo_ros_planar_move.so** and **libgazebo_ros_ray_sensor.so**, which are Classic plugins. They cannot be inserted into Fortress. The included lidar joint is commented out in that file, while the hardware node separately publishes sensor TF; this observation is not a claim about the combined live tree. Its body mass/inertia and dimensions were not treated as confirmed CAD.

`src/prm_control/control_communicator/src/ControlCommunicatorNode.cpp` subscribes Twist on cmd_vel, sends existing PackageOut NAV fields in nav_handler, publishes odom, and produces base_footprint→base_link, base_link→laser, base_link→yaw_link and dynamic yaw_link→pitch_link transforms. `ControlCommunicator.cpp::start_uart_connection` opens/configures UART; its presence is evidence of an existing hardware interface, not authority to change firmware or assume its current contract. The simulation does not link or launch this code. Gimbal/camera/laser transforms must have exactly one authoritative publisher if later integrated.

## What was actually reused

Reference implementation informed component boundaries, bridge direction/config structure, explicit sensor frames, global correction versus local odometry, and the decision to use a native 2D baseline. No robot mesh, map, custom controller, hardware protocol or runtime source was copied into Purdue packages. New SDF geometry, model expander, launch and command gate were authored for this repository. The Apache license text is standard license boilerplate, not a renamed upstream project. See [upstream_sources.md](upstream_sources.md) for file-level provenance and dependency-specific license constraints.

October 20 addition: the no-map-copy statement above describes the October 19 PolarBear/Purdue reference slice. The new environment explicitly adapts the official TurtleBot4 maze, not a PolarBear map: turtlebot/turtlebot4_simulator revision 0ea4a60c51e49ed4a9e25b4f9971ff0f0c9a08fe, turtlebot4_ignition_bringup/worlds/maze.sdf. Its collision layout is preserved and a matching occupancy grid is generated locally. Adaptation details, source digest and retained Apache notices are listed in upstream_sources.md and reference_revisions.json. No TurtleBot4 robot or navigation runtime is imported.
