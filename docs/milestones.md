# Milestones and owner backlog — October 20, 2026

These are targets, not completion dates. Person 1 owns model/simulation, Person 2 owns sensor/TF/localization, Person 3 owns Nav2/evaluation; integration is shared. No hardware-access prerequisite for simulator work.

| Stage / target | Actual status | Recovery or acceptance evidence |
|---|---|---|
| 1: reference demo + Purdue adaptation plan, Oct 16 | Target passed; source audit and independent adaptation exist, full reference demo NOT reproduced | Gap: unavailable reference Git acquisition/demo assets and agent sockets. Retain audit; run connected-host reference reproduction separately, without delaying independent baseline |
| 2: manual Purdue sim + sensors, Oct 30 | Provisional omni driving/sensor/watchdog checks user-reported passing; geometry not measured | Person 1 records stable contact/collision/sensor response and normal shutdown, obtains mechanical measurements; no claim of matched fidelity |
| 3: ground-truth autonomous navigation, Nov 13 | Implemented; user-provided open/detour successes, cancellation/observed stop and occupied-goal rejection | Person 3 establishes repeatability, validates a narrow-passage case, and instruments collisions/tracking; initial trials do not complete all validation |
| 4: sensor-based localization, Nov 23 | AMCL implemented; one host open/detour/return sequence succeeded with recorded error | Repeat runs; validate offset initialization, scan alignment, cancellation/rejection and TF ownership; command-derived odometry and collision measurement remain limitations |
| 5: validated sim/demo/results/docs, Dec 4 | In progress, final target unchanged | Shared reproducible dataset, demo, failure cases, provenance and hardware limitations; core static flat navigation before extensions |

## Immediate parallel work

| Task | Owner | Depends on | Observable completion criterion |
|---|---|---|---|
| Run official maze visually and check footprint/scan overlay | Person 1 | Build + working host | Stable settled robot, 10 Hz changing obstacle returns, no unexplained collision geometry; capture configuration/version and normal shutdown evidence |
| Replace placeholder dimensions, supports and mounts | Person 1 | Mechanical CAD/measurements | Source-tagged dimensions, masses/COM and collision checks; photo is not a measurement |
| Review TF timing and scanner self-returns in GT mode | Person 2 | Live maze | One producer per edge, map/base matches world truth, valid scan transforms; document self-filter requirement or establish footprint clearing suffices for baseline |
| Validate flat-world estimated localization baseline | Person 2 | New AMCL launch + native host | Explicit uncertain initialization, no GT feedback, successful smoke/longer-route trials, recorded pose error/coverage; command odometry remains provisional |
| Validate first Nav2 goal and repair integration failures | Person 3 | Host physics, map/scan/TF | Initial host PASS after tolerance correction: (2,0,0), status 4, 0.12684 m final error; repeatability pending |
| Detour, narrow passage, unreachable/cancel trials | Person 3 | First goal | Recorded attempted/success counts, timing/error; validated narrow coordinates and documented stop behavior |
| Instrument collision and tracking metrics | Person 1 + Person 3 | Baseline contacts/path/truth | Contact method excludes ground/self contacts, intentional contact triggers metric; synchronized path error and result provenance |
| Compare navigation algorithms fairly | Person 3, review Person 2 | Repeatable DWB baseline + metrics | Same profiles/map/trials; justify pursuit/controller/planner changes with measured tradeoffs, not copied reference settings |

Controls inputs still needed: physical command/feedback semantics, limits, deadman/stop behavior, IMU location and data contract. Mechanical inputs: full swept envelope (including launcher/tower), mass/inertia, wheel arrangement/roller geometry, traction and mount transforms. Sensor inputs: exact Livox model and internal/external IMU, scan timing/fields and camera geometry. See hardware_assumptions.md. No serial protocol or firmware changes are invented while waiting.

Acceptance thresholds need measured robot dimensions and observed baseline distributions. Configured goal tolerances (0.15 m / 0.15 rad), speed limits and script diagnostic bounds are proposed software settings, NOT agreed senior-design performance requirements. Keep Dec 4 focused on static-obstacle flat-ground navigation with sensor localization; ramps, moving obstacles and finer traction/sensor fidelity follow only after that works.
