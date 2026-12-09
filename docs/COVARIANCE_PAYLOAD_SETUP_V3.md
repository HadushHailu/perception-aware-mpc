# Wider-passage payload setup: bounded validation v3

This is a new fixture check, following the two retained failed nominal episodes
in `COVARIANCE_SAFETY_SETUP_RESULTS.md`. Neither earlier fixture was admitted.
There is no new statistical evaluation or automatic solver/geometry search.

Choose one public design before closed-loop execution: a 220 mm passage and a
140 x 50 x 60 mm rectangular payload (previously 150 mm and 50 x 50 x 60 mm).
The long payload axis is the hand x axis, approximately world x during transport;
the 50 mm narrow axis remains along the jaw closing direction. Keep mass 0.15 kg,
the existing ideal weld, the retired grasp/sensor seeds 770000002/770000102,
reference path/timing, height, controller, estimator, solver, and 10 mm obstacle
margin. Enlarge only the visible placement marker to 200 x 140 mm. Placement
scoring remains the existing center/settling criterion. No physical pickup or
bilateral frictional-grasp validation is claimed by this ideal-weld transport.

The planning object remains its circumscribed sphere, now about 80 mm radius;
actual collision evaluation uses the rectangular payload and robot collision
meshes. The larger radius also changes the existing object cost's geometric
constraints; it is not an exact box chance constraint. The design aims to make
the object margin affect motion while keeping the full gripper away from walls.
Use the v2 consistent-frozen-plane acceptance adapter, explicitly scoped to this
runner. Its previous saved-candidate regressions remain applicable; full-task
controller completion remains to be established here.

Before any optimizer or robot episode, inspect the complete kinematic reference
at 20 ms spacing, with the retained hidden grasp displacement applied only to
evaluation. Require all forbidden distances at least 3 mm, gripper/wall distance
at least 25 mm, and the planned outage onset at 4.4 s to overlap the actual box
footprint before passage exit and below wall tops. Record payload protrusion
relative to the complete gripper envelope and its 50 mm grasp dimension. This
does not establish dynamic safety or a feasible physical grasp.

Attempt **one nominal G-F episode first**. Require completed placement, valid
passage, strict physical success, at least 3 mm minimum forbidden mesh clearance,
zero optimizer rejections, complete independently replayed state/sensor logs,
and at least three accepted active object/obstacle planning updates (slack at
most 1 mm). Gripper obstacle constraints must remain above 1 mm slack during
held accepted plans; otherwise the intended payload-limited fixture is unproven.
Stop the version immediately on failure; retain all evidence without another
automatic repair, changed seed, or additional episode.

Only if that gate passes, perform two saved-state optimizer probes at the first
active nominal object constraint. Change only frozen object-covariance parameters
by factors 1 and 4. Keep mean, state, objective, all other forecasts and warm start
identical. Require converged feasible solutions, unchanged objective at shared
vectors and at least 1 mm change in predicted object x. These are synthetic
mechanism checks, not an estimator comparison or independent robot episodes.

Only if both earlier gates pass, attempt S2 G-F and S2 G-A with noise standard
deviation x4 during [1.5, 7.0) s and both cameras absent during [4.4, 5.2) s.
Require noisy observations before entry and during footprint occupancy, and
actual occupancy before exit at outage onset. The observation-loss/reacquisition
guard remains enabled. Retain fault-case physical outcomes whether adaptation
wins or loses; stop after any optimizer rejection, logging/integrity failure or
invalid fault exposure. No stand-alone S1 or nominal G-A episode is authorized
by this protocol. Maximum: three robot episodes and two saved-state solves.

Readiness means this finite sequence passed its geometry, nominal, mechanism
and exposure checks; it does not mean improved safety, exact covariance
calibration, population superiority, or calibrated collision probability. A
future fresh paired evaluation needs a separately frozen design and analysis.
