# Milestones and owner backlog — updated December 7, 2026

These are targets, not completion dates. Person 1 owns model/simulation, Person 2 owns sensor/TF/localization, Person 3 owns Nav2/evaluation; integration is shared. No hardware-access prerequisite for simulator work.

Mechanical and controls provide hardware inputs. See [validation](validation.md) for the host smoke tests, December demo recordings, and clean-source build results. The next integration check is the full reviewer workflow from a fresh clone on an Ubuntu desktop.

| Stage / target | Actual status | Recovery or acceptance evidence |
|---|---|---|
| 1: reference demo + Purdue adaptation plan, Oct 16 | Target passed; source audit and independent adaptation exist, full reference demo NOT reproduced | Gap: unavailable reference Git acquisition/demo assets and agent sockets. Retain audit; run connected-host reference reproduction separately, without delaying independent baseline |
| 2: manual Purdue sim + sensors, Oct 30 | Target passed; provisional motion/sensor/watchdog evidence exists, physical fidelity not completed | Current CAD is confirmed but native assembly import/mass data remain missing. Keep working proxy; obtain assembled STEP/properties and validate contact detector rather than backdate matched fidelity |
| 3: ground-truth autonomous navigation, Nov 13 | Initial host goals exist; new collision/path/stop and repeatability tools implemented, not live validated | Recovery sequence: native contact positive control, original DWB open/detour with preflight, then repeated matched comparisons. Proposed passage must actually be traversed and measured |
| 4: sensor-based localization, Nov 23 | Initial AMCL run succeeded; later failures retained; new preflight/offset/stress suite implemented | Diagnose newer failed run with live preflight, restore baseline, then repeat uncertain initialization/nominal/stress tests. Do not substitute GT feedback or call synthetic noise calibrated LiDAR fidelity |
| 5: validated sim/demo/results/docs, Dec 4 | Target passed. Host demo evidence and handoff instructions exist. Fresh-clone desktop acceptance and a repeatability dataset remain open. | Run the manual, ground-truth and AMCL demos from a clean clone. Preserve goal JSON and matched-pose CSV/JSON. Repeat selected routes and perform the contact positive control. |

## Immediate parallel work

| Task | Owner | Depends on | Observable completion criterion |
|---|---|---|---|
| Run official maze visually and check footprint/scan overlay | Person 1 | Build + working host | Stable settled robot, 10 Hz changing obstacle returns, no unexplained collision geometry; capture configuration/version and normal shutdown evidence |
| Replace placeholder dimensions, supports and mounts | Person 1 | Mechanical CAD/measurements | Source-tagged dimensions, masses/COM and collision checks; photo is not a measurement |
| Review TF timing and scanner self-returns in GT mode | Person 2 | Live maze | One producer per edge, map/base matches world truth, valid scan transforms; document self-filter requirement or establish footprint clearing suffices for baseline |
| Validate flat-world estimated localization baseline | Person 2 | New AMCL launch + native host | Explicit uncertain initialization, no GT feedback, successful smoke/longer-route trials, recorded pose error/coverage; command odometry remains provisional |
| Validate first Nav2 goal and repair integration failures | Person 3 | Host physics, map/scan/TF | Initial host PASS after tolerance correction: (2,0,0), status 4, 0.12684 m final error; repeatability pending |
| Detour, narrow passage, unreachable/cancel trials | Person 3 | First goal | Recorded attempted/success counts, timing/error; validated narrow coordinates and documented stop behavior |
| Validate collision instrumentation | Person 1 + Person 3 | New native contact monitor and fresh manual training world | Intentional-contact host test proves idle support-ground exclusion, obstacle detection and clearance/stop; inspect native CSV and goal windows. Implementation exists; live PASS still pending |
| Validate path tracking metrics | Person 3 | Baseline path + independent truth | Save a host trajectory recording and confirm time-aligned path coverage and point-to-polyline error for a successful goal |
| Compare navigation algorithms fairly | Person 3, review Person 2 | Repeatable DWB baseline + metrics | Same profiles/map/trials; justify pursuit/controller/planner changes with measured tradeoffs, not copied reference settings |

The [evaluation workflow](evaluation.md) covers isolated scenario runs, path metrics, and a matched comparison between DWB and upstream Omni MPPI. MPPI is experimental. The [CAD handoff](hardware_import.md) documents the exports, mass properties and sensor inputs still needed for the hardware profile.

Controls inputs still needed: physical command/feedback semantics, limits, deadman/stop behavior, IMU location and data contract. Mechanical inputs: full swept envelope (including launcher/tower), mass/inertia, wheel arrangement/roller geometry, traction and mount transforms. Sensor inputs: exact Livox model and internal/external IMU, scan timing/fields and camera geometry. See hardware_assumptions.md. No serial protocol or firmware changes are invented while waiting.

Acceptance thresholds need measured robot dimensions and observed baseline distributions. The current 0.15 m / 0.15 rad goal tolerances, speed limits, and diagnostic bounds are simulator settings. Ramps, moving obstacles, and traction/sensor fidelity remain outside the baseline.
