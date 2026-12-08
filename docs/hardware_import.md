# Current CAD integration status

The team confirmed the CAD supplied by the team lead as the current design on November 2. The native files and archive are stored separately from the versioned source. The archive passed its CRC check on November 9 and has SHA-256 `811a506f593a2a2fa38eecda6881ce4780e23c5726c944f5e4282c1ed6ea81c8`. The inventory excludes SolidWorks lock and temporary files and records 253 substantive files, including 14 assemblies, 148 parts, 33 STEP/STP files, 51 DXF files, six ZIP files, and one interference workbook. The archive has 259 members, including temporary files. The inventory records file provenance.

The available files include a MID-360 part assembly and a wheel labeled 152 mm. A complete neutral export of the assembled robot is still needed. The simulator uses provisional geometry, masses, frictionless supports, and a generic IMU. Controls still needs to reconcile the nominal 152 mm CAD diameter with the 150 mm value found in firmware and verify the effective rolling diameter.

## CAD verification tools

tools/audit_hardware.py reads the existing supplied directories, tests archive CRC and writes an ignored inventory/provenance JSON. It does not modify/extract CAD, resolve mates, read assembly mass properties or redistribute assets.

tools/check_hardware_import.py validates docs/hardware_import.example.yaml against an explicitly selected --cad-root (default sibling workspace). All source paths must remain under that root. Missing export, meshes, mass or sensor transforms are reported separately as geometry_ready, dynamics_ready and sensor_mounts_ready; ready_for_hardware_profile requires all. Pending example intentionally exits 2. Neutral STEP validation is header/provenance only, NOT geometric-kernel/B-rep validation. STL meshes are parsed as finite triangle data; millimeter/meter scale and mesh-to-base translation/roll-pitch-yaw are explicit and produce inspectable base-frame bounds. Mass inertia must be symmetric positive definite AND satisfy physical principal-moment triangle conditions (tested beyond positive diagonals). Reference is COM in base axes, units kg m^2. These checks prepare future integration, not a claim of as-built accuracy or a runtime importer.

## Mechanical handoff (no need to remeasure every part)

1. Open the resolved top-level Sentry Assem.SLDASM in SolidWorks. Identify intended contact fits and outstanding errors separately; the existing spreadsheet's 36 interference records are not automatically 36 defects.
2. Export the COMPLETE assembled robot to a neutral STEP preserving component placements, neutral gimbal pose and the chosen chassis-forward/up axes. Keep the native source unchanged. Record coordinate system and export units. Do not supply another pile of unplaced individual parts.
3. Use a CAD tool to export simplified collision and visual meshes by rigid group. Preserve or document their coordinate transforms. Record the contact assumptions used to simplify fasteners and rollers.
4. Supply operating mass including battery/normal payload, COM and inertia report with units, reference point/axes and configuration. For future articulation, provide moving-group mass/axis/limits separately; neutral STEP alone does not encode operating joint behavior.
5. Fill a copy of the import manifest with actual file SHA256, explicit mesh-to-base transforms, mass properties, selected IMU and LiDAR parent frames/poses. Run the checker and inspect the resulting bounds before touching the active profile.

Controls still owns deployed firmware, command/feedback axes/reference points, independent-yaw behavior, limits, stopping/manual override and timeout confirmation. Sensor owner must identify which IMU navigation will consume and its ROS timing/frame contract. Keep software stress parameters and conservative simulation limits separate from measured hardware data. CAD preparation, benchmark/stress implementation and source validation can proceed without waiting for this handoff; final physical fidelity cannot.
