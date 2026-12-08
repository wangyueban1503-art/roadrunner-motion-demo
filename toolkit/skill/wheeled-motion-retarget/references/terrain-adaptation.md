# Sourced terrain adaptation

Use this reference when extending this wheel-leg robot to scene geometry, stairs, ramps or uneven ground. The concrete implementation is `toolkit/15-Terrain-Adaptation/`; `controller/terrain.mjs` owns displayed terrain poses. This is a kinematic preview and checked traversal routes, not a force-driven stabilizer or general stair planner.

## Scene and source contracts

Read the actual scene source and pin its commit/hash. Separate walkable surfaces, steppable objects, non-traversable obstacles and visual decoration. Preserve the scene designer's dimensions. A demonstration of three 28 mm risers does not prove capability on domestic stairs. The teammate scene code has no explicit public license: retain attribution and team-authorized use; do not relabel it MIT/CC0.

Export a shared surface contract: meters, source coordinates, exact walkable mesh vertices/indices, conservative obstacle envelopes, height samples and analytic sampler identity. Use identical geometry for browser display, Unity MeshColliders and the native geometric audit. Height grids interpolate terrain but do not replace vertical stair faces; preserve each riser as an obstacle box. Explicitly record conservative AABB approximations for rotated/irregular objects.

The baseline native model is Z-up. Three.js uses `[native x, native z, -native y]`. The installed MuJoCo Unity plugin uses `[native x, native z, native y]`. Mirror source scene Z and reverse triangle winding when importing the same Three.js scene into Unity. Check world wheel positions against the original native model; agreement with an engine's own transforms alone is insufficient.

Use sourced stair tasks, not a walking clip renamed stairs. The current Darmstadt CC BY 4.0 source is processed population-mean stair gait, with measured segment angles, CoM proxy and stance/stride durations. The two-link ankle reconstruction, alternating half-cycle legs and per-frame contact intent are derived/inferred. Do not describe them as raw markers, measured left/right foot contact or robot motor recordings. Preserve the input hashes, extraction script and attribution; distribute the small extracted tasks and download manifest instead of duplicating the 38 MB source archive.

## Fitting and runtime

Extract forward foot-minus-hip motion, lift envelope, stance fraction and CoM rhythm. Normalize shape/timing, then set robot task amplitudes and terrain-specific clearance. Forward/backward wheel targets are essential: changing only wheel height produces tiny, limping-looking strides. Periodic tasks should have symmetric excursion and periodic q/v/a closure. Preserve rolling freedom along the support-wheel tangent and accumulate wheel spin.

For each stair: rolling approach → swing first wheel across riser → support transfer → swing second wheel → rolling advance. Land at least a wheel radius plus clearance away from the edge. Construct a continuous **world-height** swing between takeoff and landing heights; computing `current terrain height + lift` jumps at a vertical edge. Retiming a measured descending swing may be necessary because its foot-height task returns to zero before the robot has cleared the edge. Align the clearance peak with edge crossing and record the source phase warp.

Solve native root height/pitch/bank and bounded hip/knee coordinates against both wheel position/normal-gap tasks. Floating body rotation is not an additional motor DOF. Keep actuator ranges fixed, retain margin for interpolation, and check final cubic spans at higher frequency. Slope-related body pitch and an assumed COM shift are posture tasks; they do not prove physical balance.

Validate the actual runtime entry as well as the loop. Additive transition offsets can overshoot joint limits even when both clips pass separately. A C2 amplitude fade-in (including product-rule velocity/acceleration terms) prevented the larger stride from hitting the old entry filter. Do not solve this by widening mechanical limits or disabling rejection.

## Audit and delivery

Use native contact manifolds for heightfields. `mj_geomDistance` signed distances for heightfields are not reliable for this audit; combine real contacts, native wheel-axis tangent-plane gaps and transformed hull-vertex surface checks. Preserve the limits of those tests. Check non-neighbour hull pairs, scene/riser penetration, support gap, side slip, derivative peaks and both ascent/descent. Audit the same cubic Hermite q/v curve played in the browser and Unity, including fractional frames.

Unity preview scripts must disable automatic physics stepping when overwriting q for reference playback. Label it as reference playback plus PhysX surface queries, not independent dynamic execution. A torque-driven claim requires a separate unassisted dynamics rollout with force, friction, contact and fall logging. Keep failed physical tests out of live character abilities.

For the installed Unity project, terrain, terrainphysics and imageconversion built-in modules are required by the MuJoCo plugin. On a Windows Unicode profile, the plugin's native temporary XML save failed; use `ImportString` with explicit source asset path. Rebuild only the exact generated import subfolder, verified inside `Assets/Local/MjImports/`, to avoid stale mesh-name collisions. Do not delete unrelated user assets.

Package source/solver, extracted tasks, manifests, compact audits and Unity builder/player scripts. Exclude Unity Library/Temp/Logs, browser profiles and intermediate duplicates. Ship checked routes with start/reset semantics visible, and mark arbitrary-route planning and dynamic balance as unverified until separately implemented and tested.

## Reactive free control (v0.6)

`controller/traversal.mjs` extends the checked routes with a bounded local stepper: sample both wheel corridors along the current input, detect a height discontinuity, then generate wheel targets from current world wheel positions using the sourced ascent/descent task envelope. Preserve the navigation destination and user intent. A different 20 mm step and both directions of the teammate's three 28 mm steps distinguish this from resetting to a prerecorded route. This is a local heightfield/box traversal mechanism, not an arbitrary terrain planner.

At joint boundaries use an active set, damping and descent line search. Repeatedly solving an unconstrained update and clipping it can stall at a bound even when another feasible pose exists. Keep forward rolling freedom, independent contact clearance, exact joint limits and scene checks. A kinematically legal reference may still have high joint speeds; retain derivative metrics and do not claim motor or balance feasibility.

Obstacle thickness is the intersection length of the travel line with the obstacle, not its full support-function projection onto travel. Check landing height/walkability and reject oversized obstacles. Request jumps before the wheel rim reaches the face. Keep a sourced jump posture but adapt its horizontal launch task and clearance corridor; hold clearance until **both** wheels pass the far edge, then release it smoothly. Never keep a temporary auto-launch velocity as permanent user intent: otherwise click navigation continues moving after arrival.

For moving jumps, measure XY displacement during actual airborne frames and test directional-key release midair. Grounded travel, airborne travel and the camera's following transform are separate; a few centimeters of motion can look stationary with a following camera. A visible trajectory trace helps inspection. In the current kinematic controller manual flight lasts 0.72 s; automatic short-obstacle tasks may use 1.2 s with a clearance corridor. These are preview task settings, not measured robot performance.

Terrain projection should first add the mean support-surface height and then solve differential wheel heights. Starting every tick from a flat reference with a finite per-iteration root correction can otherwise prevent the robot from standing on a platform it just climbed. Hand off the current pose, tracking state and facing after a step; stop/queued actions wait for supported recovery. Validate the runtime output, not only source splines or route clips.

Check uninterrupted ascent → reverse → descent, not only reset test cases. Rotating a body on a short raised platform may sweep the wheels over its far edge. The current local policy preserves body facing while reversing down a narrow raised surface and resumes ordinary following on flat ground. Wheel travel yaw is modulo pi: reversing roll need not command an impossible 180-degree hip rotation. Keep current root coordinates in the UI and place click markers on the actual selected surface height.
