# Unknown-grasp closed-loop MPC pilot, v1

Question: do motion-informed object estimates improve placement and reduce
observed collisions under camera delay and combined sensing failures? Does the
previously fitted motion covariance help relative to a fixed motion allowance?
This is an empirical controller pilot, not validation of a safety guarantee.

## Predeclared design

Use three new grasp/sensor pairs (501/601, 502/602, 503/603), 100 ms command period,
18 s timeout, and 10 mm XY placement tolerance. This is a tighter precision task
than the historical 40 mm tolerance. The threshold matches the earlier position
diagnostic but now requires actual placement, full footprint inclusion, settling,
completion and no recorded collisions. All other physical task criteria remain
unchanged. Draw unknown grasp translations from the existing zero-mean prior
with standard deviations [12,12,3] mm, once per plant reset. No seed selection or
performance-dependent trial exclusions are allowed. No external process force
is applied, isolating the unknown grasp and sensing conditions.

Compare encoder-only NMPC, existing adaptive belief MPC with dropout pause,
motion-informed grasp MPC with a fixed 3 mm future motion allowance, and the
same grasp MPC with the previously frozen calibrated covariance table. The two
new variants share filter states, process/measurement assumptions, candidate
geometry, pause policy, optimizer settings and release timing. Their different
closed-loop actions naturally produce different observations; the simulator
generative settings and random seeds are paired, not the realized observations.
The existing belief comparator uses its original adaptive 12-state pose filter;
the new variants use the position-only fixed-geometric-R grasp filter. Only the
fixed-versus-calibrated new-method comparison isolates covariance changes.

Vision methods run nominal sensing, 300 ms camera delay, and combined 300 ms
delay + 4x noise during [4,7) s + full camera dropout during [5,6.2) s. Nominal
camera FoV still applies. Conditions use the existing grasp-prediction config.
Encoder-only control has no camera dependence or external force, so execute it
once per grasp and reference those three runs in each condition comparison.
Total: 3 encoder runs + 3 seeds x 3 conditions x 3 vision methods = 30 episodes.

## Information boundary and controller integration

The hidden displacement changes plant object pose and weld target together.
Joint references and public scene configuration do not reveal it. Private MPC
model copies reset the grasp equality to its nominal transform and disable it.
Policies receive joint positions/velocities and, for vision methods, synthetic
camera observations. True object poses, reset offsets, future observations and
hidden regime schedules are confined to reset, sensing and evaluation.

Estimate the local displacement r from camera positions transformed using tool
FK at capture time. Fixed-lag replay accounts for actual delivery delay. Predict
candidate object centers as p_tool(q) + R_tool(q) r_hat and include the rotation
term in the object-center Jacobian. Nominal target centers remain independent
of the estimated offset, so MPC can compensate a displaced grasp. After physical
release, disable the attached-object model and use a separate world-CV filter
for evaluation; retreat remains encoder tracking. Use the existing camera-loss
pause, three-frame reacquisition, and explicit solver-failure hold.

Object-prediction covariance is propagated without assuming future camera
updates. Freeze its margins along the previous candidate trajectory during each
SLSQP solve. The fixed variant uses the original 3 mm floor. The calibrated
variant adds the archived tool-error second moment in the current tool frame,
plus the existing encoder floor. The empirical model supports 0.1, 0.3 and 0.6 s;
intermediate MPC nodes use the next supported horizon (0.2 -> 0.3, 0.4/0.5 -> 0.6).
This lookup is a heuristic, not a proven upper bound. Reject horizons past 0.6 s.

Gaussian quantiles and maximum covariance eigenvalues produce clearance buffers
for inherited object-sphere/obstacle/table constraints. These are object-prediction
proxies, not a validated tracking-error or joint state/control covariance model.
No online covariance differentiation, noise adaptation, certified stopping,
terminal-set feasibility, or new recovery/release guard is introduced. Release
remains scheduled at reference time 9 s; dropout pauses that clock. A nominal
hold is not necessarily safe. Log failures and contacts rather than masking them.

The archived model failed the 95% coverage target on faster scripted motion and
has never been fitted to MPC actions. Applying it here is deliberate out-of-model
testing. Do not retune its matrices, margins or controller weights after seeing
pilot results. No result here establishes a 95% collision bound or real-time control.

## Outcomes and artifacts

Report every episode, with numerical failures counted in the denominator:
precision placement, collision-free physical task success, strict success (also
zero optimizer rejections), collision events and penetration, final XY error,
solver failures, pauses, completion time, mean/p95 optimizer runtime and missed
100 ms deadlines. Report initial hidden offsets and estimator error only in
evaluator files. Keep per-seed results, including failures, rather than presenting
only pooled means. Collision checking retains the original scope: obstacle and
articulated-robot/table penetrations over 0.5 mm; it is not full safety validation.

Snapshot the protocol, runtime sources, tests, configuration and the exact
archived model/hash before running. Keep prior experiments untouched. Full raw
episodes go to outputs/runs/unknown_grasp_mpc_v1; compact reports/manifests/source
snapshots are preserved in results. Resume only when manifest and sources match.

```bash
OPENBLAS_NUM_THREADS=1 python -m perception_mpc.experiments.compare_grasp_mpc
```
