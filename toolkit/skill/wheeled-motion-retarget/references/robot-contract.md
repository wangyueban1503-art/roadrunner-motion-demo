# Reusable robot motion contract

The tested baseline is a reconstructed Roadrunner visual model, not factory CAD. The baseline sequence is 6 floating-body Euler/translation coordinates plus two groups of 5 motor coordinates: hip yaw, hip roll, hip pitch, knee pitch and wheel spin. MuJoCo Z-up positions map to Three.js `[x,z,-y]`. Axial joint signs must be converted by an actual frame transform, not by renaming axes.

Baseline mechanical ranges are provisional: hip yaw ±120°, roll ±12°, hip pitch ±48°, knee ±52°. Floating-body pitch/bank must not be mechanically bounded during a physics test. Speed, torque, mass and friction values in this reconstruction are assumptions rather than manufacturer ratings. A new action may need different experimental actuator budgets, which must be recorded separately from mechanical geometry changes.

The portable package follows a lab directory layout: `02-Blender/`, `03-MuJoCo/`, `04-Web-Demo/dist/`, `07-Retarget-Pipeline/`, `08-Physics-Motions/`. Python scripts resolve their root from their location; Node scripts resolve from `import.meta.url`. Avoid reintroducing absolute D-drive dependencies.

Required data per clip: schema, source name/URL/hash/license, source time mapping, seconds/radians/meters, sample times, named joint order, q/qdot/qddot, intended contact, actual contact if simulated, source-vs-output time scaling, robot config identity, collision exclusions, validation class, reproducible metrics. Continuous curve coefficients are preferable to baked mesh animation.

Baseline geometric audit uses 9 CAD convex envelopes and 24 non-neighbour pairs. Assembly-neighbour pairs and the proximal 35 mm hip-bearing region are excluded. A zero count means no threshold-exceeding penetration in the sampled scope, not a full mesh or continuous-time collision certificate.

Suggested validation classes:
- `kinematic-geometry-only`: prescribed reference; no claim of stable execution.
- `torque-physics-experimental`: actual engine-integrated state, including failed tracking.
- `short-horizon-stable`: narrowly defined test duration/tolerances with recorded evidence; not hardware validated.

A reusable new-robot adapter needs: link hierarchy and transforms, joint frame/axis/limits, signed wheel radius/rotation convention, collision geometry/exclusions, inertials, motor limits, friction/contact settings, and an explicit source-task mapping. The baseline solver has a robot-specific 16-coordinate layout and is not a universal arbitrary-URDF importer.
