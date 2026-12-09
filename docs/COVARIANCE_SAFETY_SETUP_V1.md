# Safety-sensitive manipulation setup validation v1

This is a small engineering validation after the completed covariance study.
It does not replace its 240 episodes or estimator results, and it admits no
new performance batch. The completed study's hand contacts preceded its sensing
faults, obstacle constraints were inactive, and outages followed passage exit.

## Finite scope and public changes

Use the same Franka, object, actuators, MPC horizon, costs, Gaussian risk
allocation, motion model, estimator settings, observation-loss policy and
400-iteration/five-CPU-second solver settings. Change only the declared public
task geometry, gripper representation and evaluator fault times:

- Enable the existing convex envelope of hand/finger collision geometry over
  full bounded finger travel. Keep actual full-arm mesh clearance as an
  independent evaluator; this envelope is not a full-arm safety guarantee.
- Put the object start at (0.375, −0.18) m and both passage waypoints at
  x = 0.375 m. This removes the old diagonal approach from x = 0.18 m.
- Set passage width to 0.15 m, keeping center x = 0.40 m, wall sizes/heights,
  target and reference times unchanged. Raise transport height from 0.310 to
  0.345 m above the table and set the object-center ceiling to 0.365 m above
  the table. The object, including its 30 mm vertical half-size, must remain
  below the 0.400 m wall tops; valid traversal and no bypass are still required.
  This gives the palm more vertical clearance while keeping the object in the
  passage. The desired
  route is deliberately 25 mm left of center: tracking competes with obstacle
  margins, allowing covariance to affect motion rather than merely a log field.
- Apply noise standard deviation ×4 during [1.5, 7.0) s in S1/S2. Apply both-
  camera absence during [4.4, 5.2) s only in S2. The controller receives neither
  schedule. These are simulation-time intervals; actual overlap is checked.

Use retired grasp/sensor seeds 770000002/770000102, formerly pair 3 of the
completed evaluation and now permanently development-only. That pair exposed
the old hand-wall collision. Reusing it tests the repair; it supplies no new
independent statistical evidence. No new seed or noise trajectory is selected.

## Budget and gates, declared before execution

At most six closed-loop episodes: S0 G-F/G-A, then S1 G-F/G-A, then S2 G-F/G-A.
Full recordings, camera draws, posterior P, candidate acceptance, constraint
slacks, margins and physical clearances are retained for every attempted case.
No retry, automatic parameter search or solver change is permitted in this
version. A failed version is retained with its diagnosis.

1. Before episodes, sample the public reference kinematically at 20 ms through
   transfer. Check forbidden collision geometry and whether the planned object
   overlaps the passage at the declared outage start. This is zero controller
   calls and zero closed-loop plant episodes; it does not validate dynamics.
2. Both nominal controllers must complete placement and valid passage with
   zero optimizer rejections and at least 3 mm minimum sampled forbidden
   clearance over the complete task. Stop at the first failed nominal gate.
3. Before fault episodes, select the earliest accepted nominal G-F update whose
   predicted object/obstacle slack is at most 1 mm. Replay exactly two motion
   optimizations from that same recorded state/mean/reference/warm start.
   Change only the supplied frozen object-position forecast covariance scale,
   1 then 4; hold the objective covariance, future feedback, input covariance,
   sensor-information forecast and all other parameters fixed. Independently
   check identical objective values at shared candidate vectors. Both solves
   must converge and satisfy the same backend constraints. Require at least
   1 mm change in predicted object x at one horizon node. This is a synthetic
   margin-only intervention, not an estimator comparison or a new plant trial.
4. Fault cases must log that noisy observations precede and overlap actual
   passage occupancy. S2 outage onset must occur while the actual object
   footprint overlaps the passage, before exit. The shared pause policy may
   stop traversal; this setup does not require blind motion.
5. Final setup readiness requires both nominal passes, the margin-only gate,
   all six complete auditable recordings, actual fault/passage overlap and at
   least three accepted updates with active object/obstacle constraints in
   every case. Report fault-case contacts, failures, holds, uncertainty and
   placement without requiring an adaptive winner. No performance ranking,
   confidence interval or large-batch authorization follows from one pair.

Numerical and logging failures stop this version. Scientific fault-case failures
remain outcomes; later scheduled cases can continue if data integrity holds.
Rendering is after controller collection. The original calibration study,
its raw data, receipts, archives and production source files remain unchanged;
new preparation/execution/analysis lives in a separate module and directory.
