# Player control and action composition

Use the retargeted kinematic assets as the animation library. Keep recorded physics experiments in a separate inspection mode; do not schedule failed physical recordings as live character abilities.

## Runtime ownership

- A single CharacterMotor owns persistent world position and facing. Existing clip playback writes absolute root poses, so refactor root ownership before adding free input. Strip or extract animation root XY/yaw; do not add controller displacement and authored displacement twice.
- Locomotion should accept desired world velocity, independent facing, stance mode and body-height intent. Discrete actions go through a scheduler, not direct clip replacement.
- Use an action graph/state machine first. Add motion matching after motion coverage, phase/contact tags and fallback behavior exist. A tiny clip database cannot supply missing starts, stops, recovery or climbing behaviors.
- Keep source tasks reusable across robots, but regenerate fitted clips and transitions for each robot geometry/axis/limit/contact profile.

## Transitions

Select compatible phase/contact windows, rebase the destination root onto the current entity, and match q/qdot and preferably qddot. Wheel spin is accumulated state; its absolute clip angle must not reset at a transition.

Position/velocity inertia blending or finite C2 interpolation is not enough by itself. Check support gap, wheel-axis slip, limit overshoot and self/scene collision along the final blended trajectory. Generate contact-constrained transition clips offline when possible. Preserve rolling freedom along the wheel tangent; a wheel support is not a world-locked humanoid foot.

Queue new full-body actions during takeoff/flight; allow interruption only in explicitly safe windows. Low-posture locomotion changes shared leg/height tasks and must be resolved through the robot adapter rather than blindly adding two leg angle tracks. Motion loops need seam and velocity validation even when the source name says Loop.

## Input and terrain

Keyboard, click-to-move, gamepad and touchpad all map to the same intent contract. Manual input should interrupt navigation; blur/hidden-document must clear held controls. WheelEvent does not identify finger count, so a two-finger scheme needs an opt-in interpretation mode and fallback controls.

NavMesh plans routes; BVH/shape sweeps and wheel-local ground samples check geometry. Use separate traversal profiles for different stances. Fit local posture to terrain within mechanical limits, sweep the body volume, and leave wheels unconstrained to the ground during airborne phases. Off-mesh jump links require a checked takeoff/landing corridor, not teleportation. Kinematic terrain following does not establish physical traction or balance.

Ability tags must match the model: a wheel-leg robot without arms has no automatically supported sword/pistol action, and crawling needs its own contact design. New terrain capability limits remain unset until tested; test-scene dimensions are not manufacturer specs.

## Materials and status

The project study kit includes MIT motion-matching code, browser geometry/navigation package archives, and a Quaternius human GLB identified as CC0 by its upstream NOTICE. Seven selected source animations have been task-retargeted into eight Roadrunner clips; the rest of the GLB remains reference material. LAFAN1 data is CC BY-NC-ND; keep it as a research/benchmark reference rather than silently republishing adapted motions. Preserve source licenses and pinned hashes.

The v0.3 repository implements a flat-ground kinematic controller, scheduler and a small feature-search motion matcher. The original plan folder and its 42 naive transition candidates are historical baseline analysis, not current validation. Use `controller/validation.json` and `toolkit/13-Interactive-Controller/` for the actual implementation and tests.

Source GLB extraction preserves original node animation but samples world-space tasks. Quaternius Jump_Start also contains flight; the grounded preparation fit uses only its initial 0–0.1833 s. Human Crouch_Idle ankle-origin height asymmetry is not reliable robot single-wheel contact. Walking/jogging features can inform rolling weight shifts, but must not be labelled robot walking/running.

Do not splice too near the end of a finite clip: a clamped pose with nonzero authored derivatives produces a velocity discontinuity. Retain a safe remaining-time horizon in matching and track the final pose with bounded jerk/acceleration. Check actual output derivatives after constraint projection; a C2 reference alone is not a C2 guarantee for arbitrary guarded output. Use regularized rolling projection for near-parallel wheel axes; an over-stiff ill-conditioned solve can manufacture unintended root movement.

Keep authoritative runtime files in `controller/`; package source/fitting tools as an increment to the existing toolkit. Exclude browser profiles, caches, expanded test recordings and duplicate exports from Git. Preserve attributed source tasks, compact reproducible evidence, and intentionally retained A/B experiments.

The v0.3.1 default is wheel/leg steering and movement followed by body facing; do not gate translation on completing a body turn. Grounded auto yaw is limited by travel speed to avoid reversing the inside wheel and stalling the controller. F toggles a deliberate facing lock for backwards/sideways demonstrations. Check movement before alignment as well as final heading.

For responsive jump input, interrupt only grounded locomotion/start/stop/crouch preparation, keeping flight and landing exclusive. The fast kinematic variant retimes the existing source phases and changes the wheel-clearance task amplitude; its height is not measured robot performance. Verify first-air latency, clearance, contact/limit/collision checks and return-to-control, including top speed and facing-lock cases. Long offline preparation and landing clips should not impose their full duration on a game-style jump request.


## Sustained skating and ground contact (v0.4)

Use toolkit/14-Skating-Actions for the five sourced curves and runtime checks. A repeating skating cycle must contain measured left and right support phases and close q, velocity and acceleration. Do not loop a one-shot leg lift and call it alternating skating. Keep a distinct held folded-leg mode, switch support through both-wheel support, and accumulate wheel rotation/world position independently.

Raw source lift clocks can stall the robot safety filter. Fit a monotone C2 phase clock with bounded speed/acceleration, then rerun runtime/native checks. Never widen actuator limits to match human knees. Current ground adaptation lowers the body shell onto the floor with wheels supported; it is not literal human knee contact. Floating-body bank/pitch is not an extra actuator. Single-wheel geometry and assumed-COM tasks are kinematic previews, not verified dynamic balance. R/T/Y/G are inputs to the same phase-safe action scheduler.
