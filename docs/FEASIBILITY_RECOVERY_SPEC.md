# Feasibility and recovery pilot

This is the first implementation increment after the literature comparison:
resolve optimizer rejections and unmodeled arm contacts before uncertainty
recalibration or another external benchmark. No previous evidence is overwritten.

## Diagnosis and development

Frozen 140 mm logs contain 88 spectral and seven directional rejections. Of these,
75 and seven respectively had recorded violation within the unchanged 1e-5
feasibility tolerance. All seven directional rejections reached 40 iterations.
The logs do not save failed candidate plans, so these are recorded node-feasibility
observations, not a retrospective safety certification. Three spectral episodes
contacted link6, absent from the old hand/object proxies. The diagnostic is in
results/passage_failure_diagnostic_v1.

Development reserves retired seeds 901..903 and sensor seeds 1001..1003;
this increment was exercised on grasp 901 with nominal sensing, with separate
short delayed-camera integration checks. Development
runs are explicitly not held-out performance evidence. The first attempts found
intersample failures: a node-feasible trajectory need not clear a wall between
nodes. Subsequent development adds intermediate constraints. Detailed development
logs, including aborted runs, remain under outputs/runs/feasibility_development*.
Several conservative development variants terminated before completing the
passage. Those are failures, not improvements; the held-out pilot assesses the
final implementation without assuming it is better. These fixes use those diagnostics; the final held-out seeds below are not used
for choosing settings.

## Controller changes

The original directional controller stays available unchanged by default.
New opt-in controllers share its grasp estimator, frozen tool-error model, risk
parameter, reference/task, original objective and SLSQP objective/feasibility
tolerances. They select a finite initialization by node feasibility then task
objective from shifted/recentered previous positions, legacy, reference and hold
seeds. Main SLSQP remains capped at 40 iterations. A failed main solve may have
12 bounded L-BFGS-B restoration iterations, followed by at most 40 retry SLSQP
iterations. All stage statuses, iterations and timing are retained. A status-9
candidate is not relabeled as converged just because it is feasible.

Both new controllers constrain object/hand clearances at 25 ms intermediate
samples and check candidate trajectories, including the measured current state,
at those samples. The full-arm controller replaces the coarse hand sphere with
conservative support envelopes for all 23 robot collision geometries, including
hand, fingers and camera mounting. It constrains these against both walls and
the table, except the mounted base/table pair, at prediction and intermediate
samples. Deterministic arm clearance is 10 mm, matching the existing geometric
margin. Collision mesh support uses all vertices transformed with nominal encoder FK,
with log-sum-exp smoothing of 1e-5 m. It bounds the mesh convex hull from outside,
without filling its empty bounding-box corners. Primitive shapes use enclosing
boxes with smooth absolute support sqrt(s²+1e-8). Local bounding boxes provide
candidate SAT separating axes, frozen during each solve. Support derivatives
include geometry rotation and translation. The preview guard retains both current SAT candidates and the frozen planes
used by the optimization: maximum SAT projection gap is not exact Euclidean
clearance, and a previously valid separating direction must not be discarded.
No MuJoCo geometry-distance
oracle or plant contact/object truth enters the controller.

These envelopes and sampled paths are conservative geometric surrogates, not a
continuous-time, servo-dynamics or probabilistic full-arm safety proof. The
uncertain grasp remains position-only, and current empirical covariance is still
under-validated. Improved geometry does not fix calibration.

After an unaccepted command, task progress freezes and release is deferred.
Shifted backup, stationary hold and bounded retreat toward recent validated
encoder configurations are tested against current model constraints. Recovery covariance is forecast
for each proposed recovery motion rather than retaining the previous fast
trajectory’s displacement bins; the same frozen empirical model is used and
remains under-validated. The chosen recovery forecast is explicitly logged. Selected
recovery modes are logged; rejected optimizations still count as failures under
the original strict criterion. If no preview-valid recovery exists, terminate
unsuccessfully, without simulating an unvalidated command. Such early termination
is not proof of safe real-world braking and is never counted as completion.
Consecutive recovery is limited to two seconds. Release additionally requires
estimated XY/Z position and measured joint speed within declared thresholds;
its wait is bounded. Once the lower reference is in its final 0.5 seconds,
the same interlock may release early when estimated XY is within 10 mm, the
estimated vertical drop to the placement surface is no more than 40 mm, measured
joint speeds are <=0.2 rad/s, and the converged plan/current-state guard passes.
This avoids forcing the uncertain held object onto the table to meet the final
settled-height tolerance before release. Final placement tolerances remain
unchanged. Grasp estimation stays in held mode until actual release.

Observation holds use measured joint configuration and refresh covariance
forecasts after each estimate update. These are nominal position holds, not
certified dynamic stops. Public thresholds are in configs/feasibility_config.json.

## Fresh evaluation fixed before held-out outcomes

Three methods: existing directional baseline, improved solve/recovery with old
hand proxy, and full-arm solve/recovery. Use the same 140 mm public passage,
original task timeout/precision criteria, frozen covariance and nominal risk
parameter 0.05. Three fresh paired grasp/sensor seeds: 1201/1301, 1202/1302,
1203/1303. Nominal sensing and the unchanged combined noise/delay/dropout schedule:
18 episodes, six per method. These are only three independent grasp draws,
shared across two conditions; they do not establish population reliability.
No further controller or task tuning after held-out evaluation begins.

Before running, snapshot all code/configs, this protocol, tests and frozen motion
model. Check reset clearance for all actual seeded resets. Sequential execution
avoids concurrent scene writes and competing benchmark timings. Keep every
exception, abort and timeout in denominators.

Report original strict success (completed/placed, collision-free, zero unaccepted
final solves), physical task success separately, collision/penetration, final
placement error, raw stage nonconvergence, final rejections, retries, selected
recoveries, early termination reasons, release blocks, path length, computation
and missed 100 ms deadlines. Recovery success must not be manufactured by changing
strict-success definitions. Show per-seed paired outcomes and distinguish unknown
full-run collision outcomes after early termination from completed collision-free
runs. Lower error or fewer observed contacts without completion is not success.

## Commands

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 .venv/bin/python -m unittest discover -s tests -t .
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 .venv/bin/python -m perception_mpc.experiments.compare_feasibility
```

New output: outputs/runs/feasibility_recovery_v1. Changed manifests reject resume.
