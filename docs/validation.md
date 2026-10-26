# Validation evidence — October 20, 2026

## Environment

Ubuntu 22.04.5 x86_64; Humble rclcpp 16.0.21; Fortress Gazebo 6.18.0; SDFormat 12.9.0; Transport 11.4.2; Sensors 6.9.0; ROS–Gazebo bridge/sim 0.244.26. Source references remain separate from src. The user photo was not modified.

## Commands executed and their meaning

| Check | Result | Scope |
|---|---|---|
| colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo | PASS, 4 packages | C++ gate/plugin/correction, Python/config and generated-map installation |
| colcon test --return-code-on-test-failure; colcon test-result --verbose | PASS after AMCL implementation: 56 reported tests, 0 errors/failures/skips | Includes CTest wrappers; model/SDF, command policy, planar math, GT transforms/interpolation, maze raster, footprint, goal-tolerance consistency, mode isolation, explicit pose seed and evaluation metrics |
| python3 tools/check_assets.py | PASS | Both profiles expand; frames/bridge directions/resources/package names/Python syntax |
| ign sdf -k src/prm_sentry_sim/worlds/training.sdf | PASS | Actual installed SDFormat validation, not just XML parsing |
| Generated differential and omni SDF through ign sdf -k | PASS in pytest | Schema and frame graphs |
| ign plugin -i -p install/prm_sentry_sim/lib/libprm_guarded_omni_drive.so | PASS | Plugin found with Configure/PreUpdate/System interfaces; does not execute physics |
| rosdep check --from-paths src --ignore-src --rosdistro humble | PASS | Installed declared dependencies |
| ros2 launch prm_sentry_sim sim.launch.py --show-args | PASS | Installed launch/default omni profile and diagnostic arguments |
| Baseline differential launch and new default omni launch | BLOCKED in execution | ROS/Gazebo sockets denied; server exits before world/sensor validation |
| Official maze through ign sdf -k | PASS | Adapted Fortress world is schema valid |
| Comparison with pinned official maze source | PASS | All 41 collision geometries and model/link/collision poses preserved |
| ros2 launch prm_sentry_bringup navigation.launch.py --show-args | PASS | Installed launch exposes ground_truth/amcl modes, recording directory, profile, headless and RViz |
| Maze/Nav2 launch, headless:=true rviz:=false | BLOCKED | Gazebo/create sockets denied, exits 255 before physics; Nav2 plugins/map partially configured, not goal validation |
| Live inspection, motion checks, backend-watchdog test | USER-REPORTED PASS | See exact host output below; agent did not independently run live physics |
| Initial host autonomous goal (2,0,0), before correction | USER-REPORTED FAIL, status 6 / aborted | Near-goal stall; retained as failure evidence below |
| Host open/detour goals, after correction | USER-PROVIDED PASS, status 4 for both | One trial each, not a reliability estimate |
| Host cancellation / occupied-goal rejection | Expected status 5 / 6 | User observed stop after cancellation; collision counts still unmeasured |
| AMCL sensor-localization mode | INITIAL HOST SMOKE RUN PASS | Three goals succeeded in one host run; saved CSV/JSON inspected locally; agent live execution remains blocked |
| Quantitative collision measurement | IMPLEMENTED; HOST POSITIVE CONTROL PENDING | Physics-step contact monitor, native files and goal windows; do not infer validated counts from older successful goals |

The new schema tests exposed non-unique visual/collision names in the original robot and training world. Those names were corrected, then both generated profiles and the world passed SDFormat validation.

Launch-assembly tests evaluate generated parameters without starting processes: both costmaps must follow a changed overhang, profile speed/diagonal-acceleration bounds must be honored, installed map/BT resources must exist, and unsupported localization/differential navigation modes must be rejected. AMCL is now supported and tested separately. The map-threshold assertion caught unknown-gray 205 being incorrectly classified free with free_thresh=0.25; the generator now uses 0.196 and rebuilding regenerates the map. The GT invalid-pose test also corrected its zero-quaternion fixture: ROS defaults to an identity quaternion, so the test must explicitly set w=0.

Runtime attempts logged getifaddrs: Operation not permitted and Error creating socket: Operation not permitted. Gazebo exited 255. The sandbox also prevented writes to its default ~/.ignition log location; /dev/dri was not exposed. robot_state_publisher reported the generated structure/mount segments, but DDS/TF transport delivery was not verified. Failure handling requested shutdown of the coupled child processes. Do not label the physical simulation functional based on those startup messages or the launcher returning zero.

The new Nav2 attempt redirected ROS_LOG_DIR to log/nav2_runtime_attempt. It loaded map/controller/costmap/NavFn components before required spawn/server failure triggered shutdown. The lifecycle manager then needed SIGKILL after SIGINT/SIGTERM timeouts while a lifecycle service peer disappeared. A normal, active-stack shutdown has not been verified. This is a real limitation of the failed-start test, not evidence of clean shutdown.

## User-provided Ubuntu-host results

The user supplied these outputs in this conversation on October 20; no bag or raw result file was supplied. They apply to the existing training-world omni baseline, not the newly added maze/Nav2 path.

tools/inspect_sim.py --duration 10: PASS. Clock 9989 samples at 1000.0 Hz simulation time; odom 499 at 50.0 Hz; scan 100 at 10.0 Hz; IMU 998 at 100.0 Hz; ground truth 499 at 50.0 Hz.

tools/smoke_sim.py --drive: PASS. Physical body-frame displacements in meters: forward (0.205,-0.000), backward (-0.206,0.000), left (-0.000,0.206), right (-0.000,-0.206), diagonal (0.164,0.165). Counterclockwise yaw 0.521 rad. Forward at rotated heading (0.204,0.000); sideways at rotated heading (-0.000,0.205). Script also reported source isolation and stale-command stop passing. It explicitly did not check gate-crash/backend timeout, collisions, perception fidelity or navigation.

tools/check_backend_timeout.py --drive: PASS, moving backend stopped after command stream vanished, reported drift 0.000 m. Diagnostic thresholds are proposed, not hardware stopping guarantees.

The user subsequently said the checks were good. This does not supply measured collision counts, TF uniqueness, physical fidelity or localization accuracy; those remain distinct acceptance evidence.

## First maze goal failure and tolerance correction

The host run of tools/nav_goal.py --x 2 --y 0 --yaw 0 returned status 6 (aborted), success=false, 54.1413 wall seconds / 52.952 simulation seconds, final XY error 0.212395 m and yaw error 0.009290 rad. The result is retained locally under ignored results/goal_20261020T154435888990Z.json, not committed as a reproducible dataset. The user's subsequent physical-pose observation was x=1.7877803, y=0.0069611, z=0.1800000 m, confirming the robot stopped short; the user confirmed it was stopped.

Read-only host controller logs reported Failed to make progress three times, with two clear-costmap/Wait recoveries before the navigator aborted. They do not establish a collision or a localization fault. The configured SimpleGoalChecker accepts 0.15 m, but FollowPath.xy_goal_tolerance was omitted. In installed Nav2 1.1.20, RotateToGoalCritic::onInit defaults that separate DWB parameter to 0.25 m; prepare/scoreTrajectory latch a rotation-only state after entering that window and slowing. Source inspected: https://github.com/ros-navigation/navigation2/blob/1.1.20/nav2_dwb_controller/dwb_critics/src/rotate_to_goal.cpp and installed include/dwb_critics/rotate_to_goal.hpp. This mismatch explains a translation deadlock between the two thresholds and is consistent with the observed 0.212 m stall.

Correction: explicitly set FollowPath.xy_goal_tolerance=0.15 to match the existing checker. The acceptance tolerance, progress timeout, speed limits and recovery count are NOT loosened. The new source-config regression failed on the old YAML (missing parameter); launch assembly also verifies the two installed/generated tolerances match. Subsequent user-provided host trials are recorded below; static tests alone do not establish navigation success. Restart the full launch after configuration changes so it regenerates its temporary parameter file.

After this correction: all four packages rebuilt successfully; colcon test/test-result reported 41 tests with zero errors/failures/skips. The source regression plus launch-assembly tests also passed in a targeted pytest invocation (4 cases). The installed YAML was read back and both tolerances are 0.15 m. Asset checks and git diff --check passed. Agent live simulation remains blocked by the previously recorded socket restrictions; host evidence follows separately.

## Post-correction host navigation smoke trials

These are actual user-provided outputs, also read from local result JSON files, not agent-executed live trials. The user was instructed to restart the full launch between independent scenarios. Raw results remain local/ignored and are not uploaded with the source; filenames below identify the retained local evidence.

| Scenario / local result filename | Status | Wall / simulation seconds | Final XY error / yaw error |
|---|---|---|---|
| Open (2,0,0), goal_20261020T155441923192Z.json | 4, succeeded | 6.96048 / 6.870 | 0.126840 m / 0.079255 rad |
| Detour (-2,2,0), goal_20261020T155804876063Z.json | 4, succeeded | 13.57052 / 13.369 | 0.110181 m / 0.119587 rad |
| Cancel detour after 3 wall seconds, goal_20261020T160011119937Z.json | 5, canceled as requested | 3.02186 / 2.982 | 2.125817 m / 0.222689 rad (goal not completed) |
| Occupied (0,5), goal_20261020T160335106129Z.json | 6, aborted as expected | 2.33032 / 2.263 | 5.000000 m / approximately 0 rad (goal deliberately rejected) |

Both completed routes were within the configured 0.15 m / 0.15 rad tolerances. The user observed no collision on the detour and confirmed physical stopping after cancellation. These are manual observations without an instrumented collision count or stopping-time bound. All result records have collisions=null, not zero. The occupied-goal outcome is a rejection smoke test, not a demonstration that a free but disconnected goal was detected unreachable. No video, repeated statistical dataset, constrained-passage result, measured tracking error or sensor-localization result is claimed. The initial pre-correction failure remains above; do not report these selected trials as an overall achieved navigation success rate.

## AMCL and independent pose-error recording implementation

Installed nav2_amcl is 1.1.20. All four packages rebuilt successfully after the AMCL additions. The final colcon test/test-result run reported 56 tests with zero errors/failures/skips; asset checks, rosdep check and git diff --check passed. CLI help for both goal and initial-pose tools and installed navigation launch arguments were also checked. An unredirected launch-argument check failed because ~/.ros/log is read-only in the sandbox; retrying with ROS_LOG_DIR="$PWD/log/argument_check" passed. These checks do not demonstrate live localization.

New tests cover mutually exclusive correction owners and Nav2 odometry sources in both launch modes, AMCL's OmniMotionModel and explicit initialization policy, nominal-height preservation through base_footprint without physical-link changes, invalid/overflowing pose covariance inputs, goal-mode detection, wrapped-yaw/XY error statistics, missing-data behavior and exact-time TF interpolation instead of latest-transform substitution. The planar omni SDF is checked with installed SDFormat alongside the existing model variants.

The bounded installed launch attempt used localization:=amcl headless:=true rviz:=false and a temporary results directory. It failed before usable simulation: getifaddrs/socket operations were denied and Gazebo/bridge exited 255. RSP parsed the additional base_footprint segment. AMCL began configuration but teardown invalidated its ROS context; its lifecycle transition did not complete. The spawn process also exited -11 during the failed-start teardown. Neither AMCL activation nor normal active-stack shutdown is claimed. The launcher returning zero does not make this attempt a pass. Local ignored log: log/amcl_runtime_attempt.txt.

The recorder created a CSV and a normal-teardown JSON in /tmp/prm_amcl_runtime_evaluation. The JSON correctly contained zero requested/matched samples and null error statistics. This checks only empty-run file handling, not live timestamp matching, localization accuracy or valid TF delivery. No localization RMS, convergence time or navigation success is reported for AMCL. Follow docs/amcl.md on the unrestricted Ubuntu host; initialize explicitly before waiting for navigator activation, and preserve the continuous localization CSV plus individual goal JSON files.

## Subsequent host AMCL run — October 20, reviewed October 26

The user ran AMCL on the unrestricted host; the following retained local files were read by the agent. These are not agent-executed live trials. Earlier blocked-launch observations above remain valid for the sandbox, but do not describe this later host run.

| Goal / local result filename | Status | Simulation seconds | Independent final XY / yaw error |
|---|---|---|---|
| (2,0,0), goal_20261020T165146456708Z.json | 4, succeeded | 6.842 | 0.129482 m / 0.039032 rad |
| (-2,2,0), goal_20261020T165308298953Z.json | 4, succeeded | 20.088 | 0.112698 m / 0.025772 rad |
| (0,0,0), goal_20261020T165340970928Z.json | 4, succeeded | 11.774 | 0.117208 m / 0.136035 rad |

All three records identify localization=amcl and navigation_velocity_topic=/sim/odom. Collision counts remain null. These selected goals are one run, not an estimated navigation reliability or proof of collision-free operation.

localization_amcl_1792515043102608222.csv and its same-stem JSON contain 1,755 matched samples from simulation seconds 21.0 through 196.4 at 10 Hz, with finite values and no interior timestamp gaps. Summary: 1,964 requested, 209 dropped, zero pending/invalid messages and one clock epoch. Missing startup coverage is consistent with initialization; do not treat it as zero error. Position RMS is 0.027657699 m, maximum 0.105494082 m; yaw RMS is 0.044583736 rad and maximum 0.206665918 rad. CSV recomputation agrees with the summary. Whole-run statistics include substantial stationary time: selecting consecutive samples with physical XY speed greater than 0.02 m/s gives 354 samples and position RMS 0.039224916 m. This speed threshold is an analysis selection, not an acceptance requirement.

The recording supports a first sensor-localized software integration result with independent truth evaluation. It does not validate physical wheel odometry, Livox fidelity, offset-seed recovery, repeated success, constrained passages or instrumented collisions. Raw results remain ignored/local; no CSV/JSON evidence assets are included in the source commit.

## Run on the unrestricted Ubuntu host

1. Build/source as in README. Start default sim with headless:=false; confirm the robot settles upright and remains stable for 30 simulation seconds.
2. Run tools/inspect_sim.py --duration 10. Inspect the low scanner against walls/obstacles, distinguish self-returns, check IMU frame/rate/timestamps, and verify /clock advances.
3. Inspect odom-to-base_link and fixed sensor TF. Confirm only one producer per edge and no world-to-base_link TF bridge.
4. Restart fresh world and run tools/smoke_sim.py --drive. It uses physical ground truth for forward/backward/left/right/diagonal/yaw and rotated-axis checks, verifies inactive-source rejection and waits for ROS timeout braking. It returns nonzero on failed diagnostics and sends final zero commands.
5. Restart with start_gate:=false and run tools/check_backend_timeout.py --drive. It rejects competing chassis publishers, establishes actual motion, then sends NO zero before measuring stopping. This isolates the simulator guard. A live gate would continuously send zeros and invalidate this test.
6. Restore start_gate:=true. Check manual zero, Ctrl-C command publisher, paused/resumed command age, and terminating the gate/bridge. Distinguish backend braking from the launch intentionally stopping Gazebo.
7. Ctrl-C launch and inspect remaining process IDs using pgrep; confirm no owned child remains. Do not kill unrelated processes.

Both motion scripts have finite waits and proposed diagnostic bounds: directional displacement >0.05 m, limited cross-track drift, yaw response >0.15 rad, residual movement <0.02 m during a final 0.5 s stopping window. These are provisional test sensitivities, not agreed robot performance requirements. On a slow renderer, record real-time factor; do not silently loosen checks to manufacture a pass. Start each motion test from a fresh world at origin with no competing publishers.

The proxy's /sim/odom is guarded-command integration and will differ from physical truth under force limits/contact. Do not use agreement between commands and that odom as evidence of actual movement. Collision-induced displacement and elevated structure clearance need independent physical checks.

## Collision instrumentation — October 26, 2026

All four packages built after adding the contact monitor. The latest automated report contains 93 tests, zero errors/failures/skips, including collision classification/debounce, real Gazebo entity ancestry and feedback requests, installed Param-to-ParamVec conversion, schema/freshness/reset/window checks, both profile/world instrumentation variants and launch assembly. Instrumented SDFs pass installed SDFormat validation. Installed plugin inspection finds CollisionMonitor with Configure, PreUpdate and PostUpdate interfaces. Both installed launch argument lists and both diagnostic/goal CLI help commands pass. Asset/dependency/diff checks pass. These do not establish live contact detection.

A bounded training/manual/headless launch attempt failed before usable physics: getifaddrs/socket operations were denied, Gazebo and bridge exited 255, and create exited -11 during failed-start teardown. Gate and state publisher exited cleanly. The launcher returning zero is not a simulation pass. Local ignored log: log/collision_runtime_attempt.txt. No intentional obstacle-contact PASS, native live collision counts or normal active-stack teardown is claimed. Run docs/collisions.md on the unrestricted Ubuntu host before interpreting zero as validated collision-free operation. Old goal/localization files remain unchanged with collisions=null.

The official maze and supplied robot photo retain their previously recorded SHA256 digests; no physical geometry, image or reference checkout was changed. New source/configuration/docs only are intended for version control; native recordings remain under ignored results/.

## Remaining acceptance evidence

The implemented slice is source/build/schema verified with host chassis, ground-truth navigation and initial AMCL navigation smoke evidence. Live physics remains blocked for the agent. Repeatability, offset initialization, a constrained passage, instrumented collision/tracking metrics and full normal active-stack shutdown evidence remain to be collected. Hardware dimensions, wheel arrangement, COM, sensor identity/extrinsics and controls limits remain pending. AMCL has one recorded run, not broad validation; realistic LiDAR timing, camera perception, ramps and a validated navigation success-rate dataset remain unfinished. Ground-truth correction is not estimated localization.
