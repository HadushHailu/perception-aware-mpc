# Saved-state covariance intervention and bounded fault checks v4

This prospective amendment preserves the failed whole-transport isolation gate
of payload setup v3. It uses its first accepted payload-active state, simulation
4.4 s, where every planned gripper/obstacle slack exceeds 1 mm. The nominal run
already completed with zero rejected plans and 11.871 mm minimum forbidden
clearance. No nominal episode is repeated and no geometry, estimator, controller,
solver, seed or sensing schedule is changed.

Perform exactly two optimizer probes using the existing saved-state replay:
object forecast covariance factors 1 and 4. All other parameters, mean, objective
and starting vector are identical. Require convergence, finite feasible solutions
and unchanged objective at shared vectors. The selected limiting payload plane
is the minimum-slack stage/obstacle in the recorded plan. Require the larger
covariance to move the predicted payload at that same stage at least 1 mm in
that plane's outward normal direction, and gripper obstacle slacks above 1 mm
in both probe plans. An unsigned displacement is insufficient. Stop on failure;
do not choose a later state or tune the factors after inspecting results.

If the probe gate passes, run exactly S2 G-F then S2 G-A using the v3 frozen
configuration and retired seed pair. Noise standard deviation is multiplied by
4 during [1.5,7) s; both cameras are absent during [4.4,5.2) s. Retain both
physical outcomes without requiring adaptation to win. Stop on any rejected
plan, integrity failure or invalid actual fault exposure. Require noisy received
observations before entry and during footprint occupancy, and outage onset
occupancy before exit below the wall tops. The existing loss/reacquisition guard
remains active. No automatic retries, changed seeds or further batch.

These are a local mechanism check and one paired engineering comparison. They
cannot establish population benefit, collision probability calibration or
estimator novelty. Record new fault-window diagnostics using the actual new
schedule, rather than the earlier study's [4,7) noise window.
