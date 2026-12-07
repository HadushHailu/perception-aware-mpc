# Integration of uncertainty into MPC trajectories

## Implemented loop

1. The simulator generates noisy pose observations from wrist and external views.
2. The pose filter updates a mean/covariance from those observations and predicts
   during missing measurements. The controller receives encoders and observations,
   not simulator object truth, true noise covariance, or hidden regime schedules.
3. The estimated object-center displacement from the nominal grasp site corrects
   the object's predicted mean in both trajectory tracking and object constraints.
4. Each tick, a warm-start joint trajectory predicts future camera geometry and
   future measurement covariances. Fixed/adaptive modes freeze geometric shapes;
   predictive mode evaluates geometry along that candidate and uses learned scales.
5. An augmented position-output-feedback surrogate propagates tracking,
   estimation, and cross covariances separately. Initial tracking and estimation
   share the current belief error because the nominal starts at the estimated
   mean; an additional configured servo variance affects tracking only.
6. The largest tracking-covariance eigenvalue supplies an isotropic Gaussian
   clearance tightening for each object/obstacle and object/table constraint.
7. NMPC solves with those margins frozen, applies its first command, and repeats.

Thus measurements and covariance now change the generated trajectory. Covariance
is no longer only an offline diagnostic. A test verifies that increasing belief
covariance changes the actual NMPC inequalities, and that a shifted pose estimate
changes its tracking objective. Another executes the complete sensor/filter/MPC
loop and verifies persisted belief and optimizer logs.

## Approximations and limits

This is a sequential approximation: covariance follows the warm-start candidate
and is not differentiated through the optimizer's final candidate. It is not full
joint action/belief optimization. There is no separate perception objective yet.

The covariance forecast uses a 3D position integrator with configured feedback gain,
not the exact closed-loop sensitivity of the joint-space NMPC and MuJoCo servos.
Its process variance is an explicit assumption, not inferred from true forces.
That model must be calibrated and validated before probabilistic claims.

A 5% horizon budget is divided over predicted object/obstacle and table scalar
constraints. One-sided Gaussian quantiles and spectral covariance bounds produce
a conservative local tightening heuristic. Nonlinear geometry, Gaussian/model
approximations, between-node motion, and uncovered robot links prevent interpreting
that parameter as a proven 5% physical collision rate. Hand proxies retain the
existing deterministic margins. Collision evaluation remains independent.

The object-center offset is held in world coordinates over each short horizon,
assuming approximately constant tool orientation. After scheduled release, mean
correction and object clearance tightening are disabled for tool retreat, because
the object is no longer attached. Filtering and logging continue.

The task still assumes an ideal known rigid grasp. This integration is a functional
pilot; it does not establish why camera information should improve that task over
encoder-only control. Unknown grasp transforms or independently moving targets
are needed for a genuinely partially observed manipulation comparison.

No mode implements PAS-MPC's published formulation. The sensor remains a synthetic
pose detector; it is not RGB-D image inference. No real-time guarantee is claimed.

## Run

```bash
# Deterministic baseline exposed to the same force scenario:
OPENBLAS_NUM_THREADS=1 .venv/bin/python experiment.py --controller nmpc --uncertain
# Integrated belief variants (uncertain scenario enabled automatically):
OPENBLAS_NUM_THREADS=1 .venv/bin/python experiment.py --controller belief-fixed
OPENBLAS_NUM_THREADS=1 .venv/bin/python experiment.py --controller belief-adaptive
OPENBLAS_NUM_THREADS=1 .venv/bin/python experiment.py --controller belief-predictive
# Add --viewer to watch, or --sensor-seed N and --output PATH for more trials.
```

Both force seeds and standard measurement-noise draws are paired across methods.
Actual measurements differ with the generated trajectories and camera geometry;
they are not identical observations as in the passive estimation benchmark.

Each integrated run saves `trajectory.csv`, `optimizer.json`, `belief.json`,
`belief_evaluation.json`, configurations, and task metrics. Belief logs include
estimated position, estimated covariance, predicted tracking/estimation blocks,
and per-node clearance margins. Evaluation truth is recorded separately.
The report counts optimizer failures and deadline misses, even when placement
succeeds. The command timing includes synthetic sensing; solver timing includes
filtering and covariance preparation as well as the nonlinear optimization.

After running the deterministic, adaptive, and predictive variants, generate the
trajectory comparison with matplotlib (available in this host's system Python):

```bash
python3 plot_mpc_comparison.py
```

The plot script requires matplotlib and numpy. It is optional and separate from
the simulation's locked environment.
