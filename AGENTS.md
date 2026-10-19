# Project rules

Target Ubuntu 22.04, ROS 2 Humble, Ignition Fortress (Gazebo 6).
Keep sibling references read-only and outside src. Never launch real UART nodes here.
Treat provisional_diff_drive as a placeholder, not Purdue hardware fidelity.
Use C++ for runtime policy, Python for launch/model generation, YAML/SDF for assets.
Run colcon build --symlink-install and colcon test; report unavailable runtime checks.
Maintain one producer per TF edge. Never enable ground-truth TF and estimated TF together.
Preserve provenance and license notices for any future imported source.
Do not invent achieved milestone dates, simulation evidence, hardware values or protocols.
