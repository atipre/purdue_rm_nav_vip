# Project rules

Target Ubuntu 22.04, ROS 2 Humble, Ignition Fortress (Gazebo 6).
Keep sibling references read-only and outside src. Never launch real UART nodes here.
Default provisional_omni reflects user-confirmed omni capability; all geometry is provisional.
Keep provisional_diff_drive only as a diagnostic profile. Neither represents measured Purdue hardware.
Preserve the user's robot photo unchanged; do not infer dimensions or exact sensor models from it.
Use C++ for runtime policy, Python for launch/model generation, YAML/SDF for assets.
Run colcon build --symlink-install and colcon test; report unavailable runtime checks.
Maintain one producer per TF edge. Never enable ground-truth TF and estimated TF together.
Preserve provenance and license notices for any future imported source.
Preserve official TurtleBot4 maze collision layout; keep its pinned revision and Apache notices.
Nav2 ground_truth mode is debugging only; never call it sensor-localization validation.
AMCL mode must never launch ground_truth_correction or use /sim/ground_truth as navigation velocity input.
AMCL alone owns map->odom; proxy owns odom->base_footprint; RSP owns base_footprint->base_link.
Ground truth may enter only the evaluation/goal tools in AMCL mode, never initialization or localization feedback.
Collision metrics are evaluation only. Exclude only exact configured support-ground/self pairs, never blanket-ignore body-floor contact.
Missing contact backend proof, coverage, freshness or a stable run/epoch means unknown, not zero collisions.
Evaluation truth must not guide controllers, localization, initialization or stress generation.
Benchmark may signal only process groups it creates; use isolated ROS_DOMAIN_ID and IGN_PARTITION, never pkill.
MPPI and synthetic stress are experimental; preserve default DWB/nominal behavior and never invent improvement results.
Current CAD is user-confirmed authoritative design; do not ask for that confirmation again. Neutral assembly export/mass/IMU/controls remain unresolved.
Do not invent achieved milestone dates, simulation evidence, hardware values or protocols.
