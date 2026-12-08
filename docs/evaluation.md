# Reproducible navigation experiments

This guide covers repeatable simulation experiments and the experimental MPPI comparison. Start with the [default DWB demo](../README.md#autonomous-maze-demo). See the [validation record](validation.md) for measured results and [hardware assumptions](hardware_assumptions.md) for the provisional model’s limits.

## Confirm the default baseline

The default DWB launch is the reference for comparisons. See the [validation record](validation.md) for successful host trials and startup failures. Preflight helps distinguish startup failures from goal outcomes by checking the simulator and navigation graph before sending motion.

Build and prepare both terminals as in the [README](../README.md). Stop previous launches and manual publishers. In terminal A:

```bash
ros2 launch prm_sentry_bringup navigation.launch.py localization:=amcl controller:=dwb
```

Terminal B, same directory and setup scripts:

```bash
python3 tools/set_initial_pose.py --x 0 --y 0 --yaw 0
python3 tools/nav_preflight.py --localization amcl --timeout 45
python3 tools/nav_goal.py --localization amcl --x 2 --y 0 --yaw 0 --require-collision-monitor
```

Initialize AMCL before waiting for all navigation nodes to become active. Preflight is read-only. It checks an advancing simulation clock, map data, fresh scans and scan-time TF, fresh evaluation truth, current `map → base_link` TF, observed TF edges and conflicting parents, active lifecycle states, simulation-time parameters, and mode/velocity input agreement. It queries the configured costmap scan input, including stress topics. Humble’s probe checks frame-parent consistency at runtime. Launch assembly tests check mode exclusivity and transform ownership. A received `/amcl_pose` indicates initialization, while localization accuracy is evaluated separately.

The goal runner embeds preflight evidence and waits up to --ready-timeout (default 45 wall seconds), separate from the action timeout. Setup failures have attempted=0; action rejection has attempted=1 and separate diagnostics; navigation abort/cancel retain their action status. Physical stop confirmation uses ground-truth pose differences: <=0.02 m/s and <=0.03 rad/s held for 0.3 simulation seconds, observed within 3 wall seconds after the result. Missing/stale/large-gap samples cannot confirm stopping. These bounds are proposed diagnostics, not hardware braking guarantees. Collision evaluation remains separate from Nav2 success. Its monitor window now includes stop confirmation, so inspect recorded start/end stamps rather than assuming exact action boundaries.

## Collision validation first

Manual instructions and the detector's exact definitions are in collisions.md. The automated positive control creates its own fresh default training world and requires explicit simulated-motion authorization:

```bash
python3 tools/run_benchmark.py --positive-control-only
python3 tools/run_benchmark.py --run --positive-control-only
```

The first command previews the run. The `--run` variant executes `check_collisions.py --drive`, saves its result and log, shuts down its own launch, and requires a native summary with verified measurement and at least one detected episode. Failure stops the benchmark before navigation. Run on a native Ubuntu host with working sensor rendering and local networking.

## A small benchmark, then repeated comparisons

Review four proposed jobs (two cases, one repetition, two controllers) without any launches:

```bash
python3 tools/run_benchmark.py --scenarios open detour --repetitions 1
```

Execute only on an unrestricted native Linux host, with adequate sensor rendering:

```bash
python3 tools/run_benchmark.py --run --scenarios open detour --repetitions 1
python3 tools/run_benchmark.py --run --repetitions 3
```

Default full batch: 7 scenarios x 2 controller configurations x 3 repetitions = 42 maze trials PLUS one initial contact positive control. Each trial launches a fresh simulator/navigation/trajectory recorder, submits a user-defined uncertain initial guess (AMCL only), checks readiness and actual controller/scan identities, sends one goal and shuts down. Startup failure stops the batch for diagnosis; navigation failures are retained, not silently retried until successful. World resets are not used. Domain defaults to isolated ROS_DOMAIN_ID=43 (override --domain-id 1..100); it refuses an occupied/unavailable domain. Each launch also gets a unique IGN_PARTITION. No ROS daemon is used. Only process groups created by this runner receive signals; cleanup escalation/remaining groups are recorded. --gui enables simulator GUI; headless still needs working EGL/rendering for scans and is not a socket-permission workaround.

Trials: open (2,0), detour (-2,2), proposed passage (4.8,-3), cancellation after 3 wall seconds, occupied goal (0,5), outside-map goal (11,0), and open route initialized with offset (0.15,-0.10,0.10 rad). Actual spawn stays (0,0,0); the initial guess is scenario input, never read from truth. Occupied/outside-map are explicit rejection cases, NOT proof of recognizing an otherwise-free disconnected goal. The passage crosses x=3.5 between obstacle boundaries y=-4 and -2; source geometry and current footprint width are checked. Diagnostic passage success additionally requires a physical centerline crossing in that interval, interpolated from 10 Hz samples plus independently measured zero contact. This is not a proof of continuous swept clearance or current hardware fit. Review on the host before treating it as an accepted scenario.

## What is measured and saved

Each new ignored results/benchmark_TIMESTAMP/ contains:

* manifest.json: exact source commit/dirty flag, source/config/world/profile hashes, installed versions, platform, selected scenarios, seeds and launch options. Existing files/directories are never overwritten.
* positive_control/: check result, native contact files, logs and shutdown evidence.
* trial_*/: launch/seed/preflight/goal logs, readiness/goal/trial JSON, native collision files, same-time localization CSV/summary and C++ trajectory CSV/summary.
* report.json and trials.csv: grouped counts and descriptive timing/physical final-error/path/localization statistics, with sample counts and unknown coverage retained.

The new C++ trajectory_recorder is a passive subscriber to /plan and /sim/ground_truth. It records physical position/yaw and pose-difference speed at up to 10 Hz simulation time. At each sample it selects the newest received map-frame path with stamp <= truth stamp and age <=5 simulation seconds, then computes distance to the nearest point on its full XY polyline, including segment projection (not just nearest vertex). Missing/invalid/too-old/future paths yield blank CSV fields, not zero error. Path history is bounded. Map/world XY alignment is a deliberate property of this maze, not a general map-localization assumption. No truth/path error is fed to Nav2.

Per-trial analysis restricts path and localization samples to the action start/end simulation stamps. Path RMS/max uses moving samples >0.02 m/s, reports path coverage and physical travel length; it is a nearest-polyline distance, not signed progress-aware cross-track error, and replanning changes the reference. Localization errors use the existing matched-time estimated-vs-physical recorder; stationary samples remain included and sample counts/gaps accompany its statistics. Empty recordings give null errors. Whole-run C++ summaries include startup/idle time, so prefer the interval metrics for comparisons. CSV alone does not establish runtime success.

Action success rate is successful actions / attempted goals; setup failures are counted separately, not discarded. Cancellation/rejection scenarios intentionally do not produce successful navigation actions, so inspect expected_outcomes separately. Proposed diagnostic_pass additionally requires expected action outcome, verified collision-free window, observed stop (unless action rejected), relevant nonempty metrics, passage crossing when applicable, and no forced/leftover shutdown. This is a software diagnostic, not agreed performance acceptance. Low sample counts are not statistical reliability estimates.

Read-only recomputation:

```bash
python3 tools/summarize_benchmark.py results/benchmark_TIMESTAMP
```

## Robustness experiments, not calibrated sensor fidelity

```bash
python3 tools/run_benchmark.py --scenarios open detour --repetitions 3 --stresses nominal scan_noise scan_dropout odom_bias
# Add --run only after reviewing its printed job count and validating nominal operation.
```

nominal preserves the existing topics/model. scan_noise inserts an original C++ processing node between raw /sim/scan and derived /sim/scan_nav: 0.03 m Gaussian perturbations on finite in-range returns, clamped to the sensor bounds; NaN/Inf nonreturns and original stamps/frames are preserved. scan_dropout drops whole scans with proposed probability 0.15. Only selected scan stress changes both AMCL and costmap inputs to the derived topic. Raw diagnostics retain /sim/scan. odom_bias instead scales command dead-reckoning XY by 1.1 and yaw by 0.9 in the existing sole odometry/TF producer; physical wrench commands, limits, clock and truth remain untouched. The generic IMU is not fused or stressed by these tests. No invented per-point Livox timing or fake LIO is introduced.

Injection seed is explicit and paired across controllers/repetitions; identical input streams/seeds reproduce injection decisions in the tested toolchain. Different trajectories/start timing and upstream AMCL/MPPI/Gazebo nondeterminism mean runs are NOT promised bit-identical or identical sensor samples. No stress setting is a measured MID-360/encoder noise model. Do not use truth to generate disturbances or correct the localization under test. Ground-truth mode masks some odometry drift by design; AMCL is the meaningful localization comparison.

## DWB versus MPPI: candidate, not a claimed improvement

controller:=dwb remains default and preserves the host-tested component velocity bounds. controller:=dwb_matched constrains X/Y each to v/sqrt(2). controller:=mppi reuses installed upstream nav2_mppi_controller 1.1.20 with Omni motion, full-footprint cost checking, the same map/planner/goal tolerances and the SAME matched X/Y/yaw velocity envelope. This prevents comparing MPPI diagonal speed sqrt(2)*v against a slower DWB norm limit. Default benchmark compares dwb_matched with mppi, not the different original DWB envelope. Profile limits can lower both further.

MPPI has no preferred-forward/path-heading critic for this holonomic experiment, uses 40 x 0.05 s steps and 1000 sampled trajectories, and disables visualization. These are proposed original Purdue tuning choices, not measured optimum settings. Humble 1.1.20 does not expose the newer acceleration parameters; none are invented. The two algorithms have different internal prediction/sampling dynamics while the physical proxy and its force/acceleration limits remain the same. Compare errors, contacts, stopping, time and wall/simulation ratio; CPU load affects wall watchdogs. Only repeated host evidence can justify adopting MPPI or claiming improvement. No PolarBear controller is copied and no controller/SLAM algorithm is reimplemented.

## Hardware integration preparation

```bash
python3 tools/audit_hardware.py --cad-root /path/to/team/cad
python3 tools/check_hardware_import.py docs/hardware_import.example.yaml
```

The first inventories current local CAD, records hashes/STEP metadata and tests archive CRC without modifying/extracting/uploading it. It does NOT open the native SolidWorks assembly. The second intentionally exits 2 with pending fields until actual export/mesh/properties are supplied. It checks explicit millimeter/meter conversion, neutral-file/mesh SHA provenance, finite rigid transforms, STL bounds, positive mass and physically admissible inertia including principal-moment triangle conditions; missing values cannot silently become an accurate hardware model. This is preparation/asset validation, not STEP B-rep reconstruction or automatic URDF/SDF generation. See hardware_import.md. Existing provisional profile is unchanged. Controls yaw/frame/timeout semantics and the selected IMU still require confirmation before real integration.
