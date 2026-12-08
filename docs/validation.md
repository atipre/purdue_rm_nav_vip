# Validation

The [README](../README.md) covers the reviewer demo. The [maintainer checks](maintainer_checks.md) cover repeatable build and simulator diagnostics. The measurements below describe specific trials and software revisions.

## Clean-source handoff checks, December 7, 2026

The source snapshot was built in a new directory without the workspace’s existing build, install, logs, recordings, CAD, or reference checkouts. Installed environment: Ubuntu 22.04.5 x86-64, ROS 2 Humble (`rclcpp` 16.0.21), Gazebo Fortress 6.18.0, SDFormat 12.9.0, Ignition Transport 11.4.2, Sensors 6.9.0, ROS–Gazebo bridge/sim 0.244.26, Nav2 1.1.20.

| Check | Result |
|---|---|
| `rosdep check --from-paths src --ignore-src --rosdistro humble` | All declared dependencies satisfied on the installed system |
| `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo` | Five packages built from the source-only snapshot |
| `colcon test --return-code-on-test-failure` and `colcon test-result --verbose` | 118 reported tests, zero errors, failures, or skips, including CTest wrappers |
| Asset, SDF schema and plugin checks | Both model profiles expand, both worlds validate, and the installed omni system advertises its Fortress interfaces |
| Installed launch arguments and CLI options | Manual and navigation launch arguments were inspected. Inspection, initialization, preflight, goal, and motion-check CLI help loaded from the clean installation |
| Live manual, ground-truth and AMCL launches in the restricted session | Blocked before usable physics by `getifaddrs` and socket permission errors |

The original maze collision geometry and poses are preserved from the pinned upstream source. The repository generates its map during the build. Tests cover model validation, frame and correction isolation, goal-checker tolerance consistency, command limits and watchdog behavior, contact classification, evaluation metrics, stress pipelines, and launch assembly. These checks exercise software and configuration rather than the full desktop demo. A clean native-host run still needs to exercise graphics, manual motion, both Nav2 modes, and CSV/JSON output together.

## Native-host manual and ground-truth smoke tests, October 20

The training world reported an advancing simulation clock (1,000 Hz), odometry and physical pose (50 Hz), scan (10 Hz), and IMU (100 Hz), measured in simulation time. Physical-pose motion checks passed for forward, backward, lateral, diagonal and rotated-frame motion, yaw sign, command-source isolation, and stale-command stopping. The isolated simulator watchdog check observed motion before its command stream stopped and reported 0.000 m drift in its final observation window.

An initial ground-truth goal aborted with 0.212 m XY error. The DWB `FollowPath.xy_goal_tolerance` and the goal checker had different stopping thresholds. Both were set to 0.15 m and tested for consistency. Follow-up trials used ground-truth correction:

| Scenario from fresh spawn | Nav2 outcome | Simulation seconds | Final XY error | Final yaw error |
|---|---|---:|---:|---:|
| Open (2, 0, 0) | Succeeded | 6.870 | 0.12684 m | 0.07926 rad |
| Detour (−2, 2, 0) | Succeeded | 13.369 | 0.11018 m | 0.11959 rad |
| Detour canceled after 3 wall seconds | Canceled, stop observed | 2.982 | 2.12582 m | 0.22269 rad |
| Occupied target (0, 5, 0) | Accepted, then aborted | 2.263 | 5.00000 m | Approximately 0 rad |

No contact count was instrumented for those trials. Ground-truth correction is a navigation debugging mode and cannot quantify scan-based localization accuracy.

## Native-host AMCL results

On October 20, AMCL completed one open, detour, and return sequence. Nav2 used command-integrated `/sim/odom` for velocity. The independent recorder compared map-frame TF pose with Gazebo’s physical pose at matching simulation timestamps.

| Goal | Simulation seconds | Final XY error | Final yaw error |
|---|---:|---:|---:|
| (2, 0, 0) | 6.842 | 0.12948 m | 0.03903 rad |
| (−2, 2, 0) | 20.088 | 0.11270 m | 0.02577 rad |
| (0, 0, 0) | 11.774 | 0.11721 m | 0.13604 rad |

The October recording matched 1,755 of 1,964 requested samples. Whole-run XY RMS was 0.02766 m and yaw RMS was 0.04458 rad. Whole-run XY maximum was 0.10549 m. The moving subset, selected using physical XY speed above 0.02 m/s, had 354 samples and 0.03922 m XY RMS. The XY error at each goal measures distance to the requested destination. Localization error measures how closely the estimate matches physical pose during the run.

In one December 7 AMCL demo recording, 6,193 of 6,247 pose samples matched and whole-run XY RMS was 0.05919 m. Its contact monitor reported ready with zero detected episodes. This contact result describes that recording. An intentional-contact positive control remains pending. Other demo starts had missing odometry, zero matched samples, or RViz startup failures. The [troubleshooting steps](../README.md#troubleshooting) describe how to identify those conditions before sending a goal. Generated recordings stay local under `results/`.

## Remaining evidence

Repeat the default demo from a fresh clone on a normal Ubuntu desktop. Record successful and attempted goals, final XY/yaw errors, timing, and AMCL sample coverage. Confirm contact instrumentation with the [positive control](collisions.md#host-positive-control-deliberate-simulated-contact) before interpreting a count of zero as evidence of clearance. The [evaluation workflow](evaluation.md) covers process-isolated trials, path tracking, and experimental controller comparisons. Repeated trials, offset-seed recovery, the proposed constrained passage, and MPPI improvement remain unverified. Physical wheel feedback, Livox fidelity, and ramp navigation are outside this flat-world baseline.
