# Physics contact measurement

Implemented for Fortress; live positive-control validation is still required. This measures contact in the provisional physical model, not real robot safety or severity. It does not change Nav2, command ownership, forces or TF. Old results with collisions=null are not retroactively assigned counts.

## Definition

The model-level C++ CollisionMonitor requests ContactSensorData on EVERY robot collision shape. Fortress Physics fills these in Update; the monitor reads them in PostUpdate every unpaused positive-dt physics step (nominal 1 ms). Contact is not inferred from commands, stalled progress, footprint overlap or LiDAR.

Entity IDs and exact reviewed paths classify pairs. Exclude robot–robot/self pairs, non-robot pairs and ONLY normal wheel/support-to-configured-ground pairs. Omni has four sliding_contact supports; diagnostic differential has two wheels/two casters. Body/tower/launcher contact with the floor COUNTS, as does support contact with a wall. Ground is training::floor::solid::solid or maze::ground_plane::link::collision. Obstacles containing "floor" in their name are not excluded. Geometry and maze layout are unchanged.

An episode starts on counted contact after at least 0.1 simulation seconds since the previous counted contact step. Simultaneous links, repeated manifold points, reversed pairs and short chatter do not become thousands of collisions. This is a robot-wide episode definition, not separate impacts/obstacles. The 0.1 s separation is a diagnostic choice, not a hardware threshold. active includes this trailing interval; contact_seconds sums only actual contact-step durations. raw_obstacle_pairs is a snapshot at publication, not an interval maximum.

Ready requires complete expected robot-shape coverage, exact ground identity, valid pair IDs and observed normal support-ground contact exercising physics feedback. Silence/unloaded physics cannot establish zero collisions. Invalid pairs, lost coverage, skipped observation steps or counter overflow invalidate readiness. Reset invalidates spanning goal windows; restart independent trials. Backend health does not replace an intentional-contact positive control.

## Files and ROS interface

Recording defaults on in both launch files. Files: results/collisions_RUNID.csv and matching collisions_RUNID.json on normal Gazebo teardown. The CSV path is printed. ROS message loss does not remove native physics observations. CSV is flushed at 20 Hz simulation time plus episode onsets, so onset rows may be closer than 50 ms. Columns contain readiness, cumulative episodes, instantaneous pair count, active state, observation/exclusion counts, contact duration and last representative pair paths (not every simultaneous pair).

JSON reports measurement_ready, collisions, observed_episodes, observed_steps, normal_ground_steps, self_contact_steps, invalid_contacts, clock_epochs and contact_seconds. Unverified or multi-epoch whole-run measurement gives collisions=null; CSV retains each epoch. Files are exclusively created, never overwritten. SIGKILL may prevent JSON; an incomplete CSV is not a pass. No force/impulse/damage thresholds are claimed.

record_collisions:=false disables files, not monitoring. results_dir:=/absolute/path changes collision output and, for navigation, localization output. No extra ROS processing node/custom messages are added. ignition.msgs.Param bridges one-way to ros_gz_interfaces/msg/ParamVec on /sim/collision/status at 20 Hz plus onsets; header stamp is simulation time. Parameters:

* Integers: schema_version=1, epoch, episodes, observed_steps, expected_collisions, monitored_collisions, normal_ground_steps, self_contact_steps, invalid_contacts.
* Booleans: ready, active, ground_contact_seen.
* Strings: run_id, world, profile, last_robot_collision, last_other_collision.
* Doubles (seconds): contact_seconds, episode_separation_seconds.

Native Any INT32 overflow invalidates readiness, not a valid wrapped zero. Aggregate metrics have no TF frame; collision names are simulation entity paths. Producer: CollisionMonitor (Person 1). Consumers: evaluation/goal tools (Person 3), never localization/planning/control. Parser rejects duplicate, missing, malformed or contradictory fields. Freshness bounds: 1 wall second and 0.25 simulation seconds, allowing 0.1 s future stamp for bridge ordering; these are diagnostics, not stopping guarantees.

## Host positive control: deliberate simulated contact

Stop old simulation/Nav2 launches and all manual publishers. From the repository:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
ros2 launch prm_sentry_sim sim.launch.py world:=training command_source:=manual headless:=false
```

Terminal B, same directory and both setup scripts:

```bash
python3 tools/check_collisions.py
python3 tools/check_collisions.py --drive
```

The first command checks health/advancing feedback without driving or asserting collision-free navigation. --drive requires a fresh default omni training world at origin/zero yaw, zero earlier episodes and manual command gate without competing publishers. It checks advancing floor contact with zero obstacle episodes, drives +X at 0.2 m/s for at most 12 simulation seconds until detour contact is counted, reverses, checks contact clears and checks stopping. Phases have finite wall-time limits; final zeros are sent on errors/interruption after acquiring ownership. Only /sim/cmd_vel_manual is driven. Keep real hardware disconnected. Pose/stopping bounds are proposed diagnostics, not hardware guarantees.

Expected: PASS lines for idle exclusion, intentional obstacle contact and clearance/stop, plus collision_check_TIMESTAMP.json and native CSV/summary. Unsupported contact feedback must fail, not pass on silence. Inspect actual pair names/counts; Ctrl-C launch to flush JSON. Restart before navigation: deliberate contact is not a navigation trial.

## Navigation

Start fresh navigation and initialize AMCL if applicable:

```bash
python3 tools/nav_goal.py --localization amcl --x 2 --y 0 --yaw 0 --require-collision-monitor
```

Optional flag refuses goal submission if measurement is unavailable/unready. Invalid telemetry during navigation makes metrics unknown; the monitor does not drive/stop the robot. Goal success is separate from collision-free operation. collisions is the cumulative episode delta across the monitor window; contact already active at window start makes collision_free=false even with zero delta. Window timestamps and start/end active states are recorded. Window begins before action submission and ends after independent pose-based stopping observation (up to 3 wall seconds after action completion), not exactly at action boundaries. Missing/stale endpoints, reset, decreasing counters, readiness loss or malformed data give collisions=null/collision_free=null with a reason. The new automated positive-control/benchmark procedure is in evaluation.md.

The localization recorder reports no contact measurement. Use the native collision files or the verified goal window for the same run and epoch. The [evaluation workflow](evaluation.md) covers batch scenarios, path tracking and controller comparisons.
