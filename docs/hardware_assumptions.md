# Hardware evidence and open questions — October 20, 2026

The developer is implementing this project alone. Mechanical and controls are information providers, not assigned software owners. All numeric model values remain provisional.

## Evidence categories

Confirmed by user: omnidirectional chassis; camera above the barrel; LiDAR on an elevated tower; flat-ground navigation first, avoiding ramps. User tentatively identified a Livox sensor and a possible control-board IMU; exact models and locations remain unconfirmed.

Local-only photograph: src/prm_sentry_description/IMG_20261020_094649204_HDR.jpg, SHA256 d7b18c26b35932a78d6dd82d79503d01ffc10c07a345dddc280599b0c3795a46. The image remains unchanged but is deliberately excluded from Git; a fresh clone does not contain it or require it to run. Visible rollers support an omni-wheel interpretation; a tall frame, upper overhang and articulated-looking launcher are visible. The photo does not establish scale, full wheel layout, sensor part numbers, IMU location, center of mass or which upper structures rotate together. No dimensions were measured from it.

Reversible simulation assumptions: rigid tower fixed to chassis; fixed neutral yaw/pitch launcher; low diagnostic scanner separate from elevated lidar_mount_link; generic IMU at the base origin. These are not physical-robot assertions.

## Provisional defaults and required inputs

| Item | Current implementation | Information provider / impact |
|---|---|---|
| Drive | Omni body-wrench proxy; no wheel kinematics | Mechanical: all wheel positions/axle directions, diameters and roller arrangement |
| Body | 0.70 x 0.50 x 0.16 m, base center nominal Z=0.18 m | Mechanical: full collision envelope, including armor and protrusions |
| Upper structure | Two uprights, 1 m top beam with overhang; neutral launcher boxes | Mechanical: measured sizes/poses and moving relationships |
| Mass | 20 kg base plus explicit per-link placeholder masses; analytic inertias | Mechanical: operating mass, component positions, CAD-derived inertia/COM |
| Supports | Four frictionless spherical contact proxies; visual wheel rows only | Mechanical: real contact geometry and traction; replace proxy after confirmation |
| LiDAR | Elevated mounting FRAME only, no Livox emulation | Exact label/model, orientation, scan obstruction, whether tower moves with gimbal |
| Debug scan | 10 Hz horizontal scan at base-relative [0.39,0,0.10] | Software diagnostic only; not a hardware mount |
| IMU | Ideal generic 100 Hz sensor in base-aligned imu_link | Controls: model, true location, axes, rate, timestamps, bias/noise |
| Camera | Mount frame above neutral launcher; no camera images/intrinsics | Controls/mechanical: model, intrinsics, actual yaw/pitch chain if later used |
| Motion limits | 0.5 m/s XY norm, 1 rad/s yaw; proxy acceleration bound 1 m/s² | Controls: actual translational/angular limits and stopping data |
| Freshness | ROS gate 0.3 s, simulator backend 0.5 s, bounded braking | Controls: actual firmware timeout/manual override; no hardware guarantees here |
| Command interface | Simulation-only body Twist at base_link origin | Controls: existing commands, units, signs, reference axes AND point, frequency |
| Feedback | Command-integrated odom plus separate simulator world pose | Controls: authoritative available feedback, timestamp source, covariances, rates |
| Terrain | Flat training world; ramps excluded | Define mapped keepout regions when navigation is added |

Profile source: src/prm_sentry_description/config/provisional_omni.yaml. Gate limits and backend limits derive from this same profile at launch/generation. Base/structure/support/mount masses are individually included in total_mass; empty sensor-mount links have explicit 1 g placeholder masses. The low scan can intersect self-geometry; later perception needs deliberate self-filtering.

Existing Purdue source is integration context, not measurement: the audited ControlCommunicatorNode has base_link-to-laser and gimbal transforms and a Twist/UART path. Its current firmware contract, signs and yaw-field meaning still need confirmation. Do not launch it alongside this simulation: it would introduce hardware access and overlapping TF ownership.

The follow-up organization audit is in purdue_hardware_contract.md. Embedded-Control main f9045990046a85d03fd4e7c3eb301c33ba250c91 defines candidate 0.15 m wheel diameter, 0.225 m center-to-wheel distance, four M3508_PLANETARY channels, and a BMI088 processing path. auto-aiming explicitly launches MID360. These narrow the questions but do not establish current installation, wheel-scale convention, measured limits, mass, mounts or deployed firmware. Independent NAV yaw is not used by the inspected active sentry path; translation is gimbal-related. No simulator dimensions or speed limits were changed to these candidate values.
