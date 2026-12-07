# Experiment 1: nominal transport pilot

This milestone establishes repeatable transport, placement, and evaluation. The
scripted baseline and kinematic NMPC share these criteria; see `NMPC_SPEC.md`.
It is not evidence for stochastic control claims.

## Conditions

The fixed scene uses two stationary known obstacles and the nominal Panda model.
There is no observation noise, injected disturbance, or layout randomization.
Episodes are deterministic; repeating them checks reproducibility, not statistical
performance. The robot begins with the object held 14 cm above the table.

An ideal weld represents a rigid initial grasp. Object pose is aligned to the grasp
site at reset, and the weld is disabled at release. This does not establish grasp
stability, frictional grasp performance, or a successful approach/pick operation.

The initial engineering policy uses geometric IK and smooth joint interpolation
through lift, transfer, lower, release, retreat, and settle waypoints. It commands
the existing position servos at 50 Hz; MuJoCo integrates at 500 Hz. IK does not
perform collision avoidance. Collisions are evaluated during execution.

## Success criteria

An episode succeeds only if all conditions hold after the 14-second trajectory:

- The full object footprint lies inside the target region.
- Object center is within 4 cm of target XY and 8 mm of its resting target height.
- Object linear speed is at most 3 cm/s and angular speed at most 0.15 rad/s.
- No disallowed environment collision was recorded during the episode.
- The episode completed without timeout, viewer interruption, or numerical failure.

A disallowed collision is a robot/object contact with an obstacle or an articulated
robot contact with the tabletop whose penetration exceeds 0.5 mm. Fixed base/table,
object/table, and gripper/object contacts are permitted. Robot self-collisions are
not included in this first task metric. The penetration tolerance suppresses tiny
numerical contacts; this metric must not be presented as a formal collision-free
guarantee or a chance-constraint verification.

## Information boundary

The policy receives encoder positions and velocities, elapsed time, and offline
joint waypoints. Those waypoints use the known task layout and robot kinematics.
The initial placement uses simulator truth. Evaluation uses object truth and
contact data. Neither object truth nor contact data is passed into the policy.
There is no perception estimator in this milestone.

## Recorded results

Each output directory contains the task and scene configurations, robot source
commit, MuJoCo version, joint waypoints, a 50 Hz trajectory CSV, and result JSON.
Metrics include completion, placement, disallowed collision, XY/Z error, final
speed, traveled object distance, and command-generation time. The latter excludes
offline IK, physics integration, and rendering; it is not an NMPC solve time.

The current CLI overwrites its selected output directory. Use separate `--output`
directories to preserve runs. Numerical failure raises an error rather than saving
a successful result. Initial setup and policy are deterministic, so no seed is used.

The deterministic receding-horizon pilot is implemented under the same physical
criteria. Its result additionally records optimizer failures and deadline misses.
Next, improve tracking and solve time before adding randomized trials, perception,
and uncertainty comparisons.
