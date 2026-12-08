---
name: wheeled-motion-retarget
description: Adapt sourced human skating motion to a wheeled leg robot using robot-specific joint tasks, contact constraints, shared Blender/MuJoCo/web trajectories, and separate torque-driven physics validation. Use for extending this robot workflow or adapting a new articulated robot; not for direct human bone-angle transfer.
---

Produce traceable robot motion from measured reference data. Preserve the user's chosen robot and delivery app. The reusable implementation is in the project repository's `toolkit/` folder; inspect its README and manifest for actual paths and versions. Do not assume a machine-specific drive or an installed application version.

## Choose the validation level

- For an animation preview, perform robot-specific constrained kinematic fitting and geometry checks. Label it as a kinematic preview.
- For a balance, jump, single-wheel or landing claim, additionally run a torque-driven floating-base physical rollout. A visually plausible pose or prescribed root trajectory does not establish balance.
- Unity can display the recorded physical rollout or run its own articulation simulation. Importing a trajectory into Unity does not establish an independently validated Unity controller.

## Essential workflow

1. Establish source identity, file hashes, units, sample rate, source time range and license. Prefer actual inline-skating references over skateboarding. ASF defines skeleton/axes; AMC contains channels; BVH combines hierarchy and animation; C3D contains marker positions. An estimated or human motion file is not a robot motor measurement.
2. Read the concrete robot hierarchy, link transforms, local joint axes, limits, wheel radii and contact types. Keep a per-robot configuration. Factory axes, inertias and motor ratings must not be inferred as verified from appearance. Distinguish floating-body coordinates from motor DOFs.
3. Normalize source coordinates and retain source timing. Extract root/hip/knee/ankle tasks, support intent, knee bend, skating direction and optional phase events. Foot height gives a support hypothesis, not a measured force-plate contact.
4. Fit the whole clip in robot coordinates. Prefer continuous joint curves with bounds and smoothness to independent per-frame pose shrinkage. Constrain support gaps, non-support clearance, wheel-axis lateral velocity and non-neighbour collisions. Permit flight explicitly for jump references; do not force every wheel onto the floor. Use source timing and contact phases as tasks rather than copying human joint angles.
5. Audit interpolation as actually played. Check more densely than the displayed frames and repeat after smoothing or retiming. MuJoCo visual meshes with collision disabled do not count as collision validation. Mesh convex hulls and intentionally excluded assembly regions need explicit scope in the report.
6. Share named joint positions and their time derivatives across applications, including coordinate conversion, source time, contact state, curve coefficients and metrics. Blender cubic Bezier spans can exactly represent each cubic B-spline span. Compare actual world-space wheel positions in Blender and Three.js against MuJoCo, including fractional frames.
7. For physical rollouts, use gravity, friction, contact forces, torque limits and a free floating body. Remove base orientation springs, base angle limits and base drives that could conceal falling. After initialization, advance with the engine; never overwrite simulated base poses to manufacture success. Log falls, saturation, tracking errors, contact/flight duration, force balance and joint excursions. Keep reference and physical trajectory separate. Failed trials remain diagnostics and must not be marked balanced.
8. Update the existing website with clip selection and clear validation labels. Keep imports as unvalidated previews until that robot's dedicated checks run. Publishing follows the user's authorization for the repository; this skill grants no blanket external-write permission.

## Reuse and extension

Read [references/robot-contract.md](references/robot-contract.md) before adapting another robot or extending the data schema. Use the packaged scripts for the existing Roadrunner reconstruction and modify configuration/builders for a different mechanism. Matching names is insufficient to validate a new robot.

Before delivery, verify source-to-trajectory provenance, joint/coordinate consistency, physical-vs-kinematic labeling and the files actually served by the site. Do not claim a learned stabilizer has been trained or a factory model has been reproduced unless there is specific evidence.

## Interactive composition

For player control, action sequences, transitions or terrain adaptation, read [references/interaction-controller.md](references/interaction-controller.md). The implemented flat-ground kinematic library is the repository's `controller/`, with source extraction, fitting and reproducible audits in `toolkit/13-Interactive-Controller/`. The earlier `12-Interactive-Motion-Plan/` remains research material, not the current implementation. First expand and fit missing source tasks and phase metadata, then validate constrained transitions, and only then connect inputs when the user requests this sequence.

For stairs, slopes or imported scene geometry, also read [references/terrain-adaptation.md](references/terrain-adaptation.md). The tested terrain references and Unity scene builder are documented in `toolkit/15-Terrain-Adaptation/`; preserve the coordinate conversions, rolling contact tasks and reference-vs-dynamics labels described there.
