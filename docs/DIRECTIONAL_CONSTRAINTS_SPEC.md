# Directional Gaussian clearance versus spectral buffers, v1

Compare covariance projection rules while keeping the estimator, frozen motion
covariance table, nominal trajectory, task, optimizer, risk allocation, camera
model, dropout pause and scheduled release policy identical.

## Frozen design

Three new paired grasp/sensor seeds (701/801, 702/802, 703/803), three camera
conditions (nominal, 300 ms delay, and delay + 4x noise during [4,7) s + full
dropout during [5,6.2) s), and two projection methods: 18 episodes total. Hidden
grasp standard deviations remain [12,12,3] mm. Physics is 2 ms, MPC command
period 100 ms, horizon six 100 ms nodes, timeout 18 s, placement tolerance 10 mm.
There is no external force. Other scene/task settings remain unchanged.

The baseline is the current motion-informed MPC with the archived calibrated
covariance table and maximum-eigenvalue buffers. The new controller uses exactly
the same covariance forecast and mean-estimation algorithms, changing only its
projection into object/obstacle and object/table constraints. Both methods use
the same generative settings and random seeds. Their realized observations and
posterior states may diverge because their actions differ.

The existing 0.05 horizon risk parameter is allocated equally over the 18
object/obstacle or object/table surrogate constraints (six nodes, two obstacles
and a table). This does not cover every robot link, the deterministic hand
constraints, or an entire receding-horizon episode. Do not interpret it as a
validated 5% whole-robot collision probability.

## Compared constraints and derivatives

Let d(p) be signed center-to-box distance, r the inherited object bounding-sphere
radius, s the geometric clearance, C the frozen position covariance, n the unit
distance gradient, and z the normal quantile for the allocated risk.

Baseline: d(p) - r - s - z sqrt(lambda_max(C)) >= 0.

Directional: d(p) - r - s - z sqrt(n^T C n) >= 0.

For the table, use n=[0,0,1], the original vertical half-height and zero extra
geometric clearance. Hand/obstacle constraints remain the original deterministic
55 mm sphere constraints. After physical release, object uncertainty tightening
is disabled in both methods, as in the current controller.

C is fixed along the previous candidate path during each nonlinear solve, as
before. The normal is evaluated at each candidate object center. Differentiate
the projected margin through that normal: its point derivative is
z H_d C n / sqrt(n^T C n), where H_d is the piecewise distance Hessian. Include
this term and the rotated grasp-offset Jacobian in the constraint derivative.
Box feature switches remain nonsmooth; the existing signed-distance formulation
already has those switches. Check derivatives away from switches.

These are local Gaussian chance-constraint approximations. The covariance table
previously failed faster-motion calibration and was fitted to scripted motion,
not MPC. Directional projection does not repair that misspecification. No new
release/landing chance constraint, noise adaptation, joint covariance optimization,
recovery policy or certified stop is added. Gaussian risk semantics remain
unverified. Known obstacles are treated as deterministic.

## Measurements and interpretation

Keep all trials, including collisions and numerical failures. Primary outcomes:
strict success, collision-free physical task success, precision placement,
collision runs/penetration, and final XY error. Secondary: object path length,
solver rejections, mean/p95 solve time, 100 ms deadline misses, task duration,
and per-object-constraint tightening at the accepted plan (hold plan on rejection).
Contacts are checked each physics step under the existing 0.5 mm criterion.

Log both actual margins and the spectral envelope for the same frozen C at every
node. Report mean/max margins and the directional/spectral ratio, including a
counterfactual ratio computed on each directional run's own covariance. Report
obstacle versus table projections separately, and paired outcomes for every seed.
Unit normals imply directional margins cannot exceed spectral ones; smaller
buffers alone are a construction property, not evidence of safer/better control.
Do not infer collision probability from three independent grasp draws.

The current geometric task may leave some obstacle constraints inactive. Test
the task as specified; do not change clearance, seeds, weights or risk parameters
after seeing which method wins. Do not tune covariance using this comparison.
Risk-budget sweeps and new obstacle geometries require separate study versions.

Before simulation, snapshot runtime sources/configurations, declared tests, this
protocol, and the exact archived covariance model/hash. Preserve previous studies.
Save all raw episode logs, compact per-run and paired reports, and frozen sources.
Resume only with matching source/configuration manifests.

```bash
OPENBLAS_NUM_THREADS=1 python -m perception_mpc.experiments.compare_directional_constraints
```
