# Maintainer checks

Start with the setup in the [README](../README.md). Run commands from the repository root with Humble and the workspace sourced. The build and regression checks do not run a Gazebo navigation trial.

```bash
rosdep check --from-paths src --ignore-src --rosdistro humble
colcon test --return-code-on-test-failure
colcon test-result --verbose
python3 tools/check_assets.py
ign sdf -k src/prm_sentry_sim/worlds/training.sdf
ign sdf -k src/prm_sentry_sim/worlds/turtlebot4_maze.sdf
ign plugin -i -p install/prm_sentry_sim/lib/libprm_guarded_omni_drive.so
```

## Manual motion regression

Start a fresh default training world as in the [README](../README.md#manual-training-world). In the other sourced and isolated terminal, run:

```bash
python3 tools/smoke_sim.py --drive
```

The check takes roughly 45 seconds and uses Gazebo physical pose to measure omni axes, yaw, rotated-frame motion, command ownership, and stale-command stopping. Keep other command publishers stopped.

## Simulator watchdog regression

Restart the training world with the ROS command gate disabled for this check. In terminal A:

```bash
ros2 launch prm_sentry_sim sim.launch.py world:=training headless:=false start_gate:=false
```

Terminal B:

```bash
python3 tools/check_backend_timeout.py --drive
```

This check establishes actual motion, then stops publishing and measures residual motion while Gazebo remains active. Restart with the default `start_gate:=true` for regular use. See [contact instrumentation](collisions.md) for the separate intentional-contact check and [evaluation](evaluation.md) for benchmark procedures.
