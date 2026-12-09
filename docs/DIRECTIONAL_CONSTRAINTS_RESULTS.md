# Directional Gaussian constraints versus current buffers

Directional projection reduced covariance clearance margins by **17.5%**, with
essentially unchanged placement, path length and observed collision outcomes.
It increased mean solve time by about **16.2%** in this run. This pilot does not
show a practical task-performance advantage over the current spectral buffers.

The [predeclared protocol](DIRECTIONAL_CONSTRAINTS_SPEC.md) used three fresh
grasp/sensor seed pairs (701/801, 702/802, 703/803), three camera conditions, and
two methods: 18 episodes. Both used the same local grasp estimator, empirical
covariance table, nominal risk parameter 0.05, optimizer settings, geometry,
10 mm placement requirement, pause and release policies. Only covariance
projection changed. No parameters were tuned after seeing results.

## Primary comparison

| Metric, nine trials per method | Current spectral buffers | Directional Gaussian projection |
|---|---:|---:|
| Strict successful placements within 10 mm | 9/9 | 9/9 |
| Recorded collision runs | 0/9 | 0/9 |
| Rejected optimizer solves | 0/1260 | 0/1260 |
| Mean final XY error | 3.579 mm | 3.569 mm |
| Mean object path length | 0.884965 m | 0.884986 m |
| Mean covariance clearance margin | 16.038 mm | 13.229 mm |
| Mean optimizer wall time | 50.31 ms | 58.46 ms |
| Missed 100 ms optimizer deadlines | 0 | 1 |

Physical and strict success counts match. All trials completed and settled, with
the full object footprint inside the target. Contacts were checked every 2 ms
using the existing 0.5 mm penetration threshold. The underlying model remains an
ideal welded grasp with synthetic camera pose measurements.

The mean placement difference is only **0.0097 mm**. Individual paired differences
range from -0.0301 to +0.0301 mm (directional minus spectral). Directional had
slightly lower error in seven pairs and slightly higher error in two; these
differences do not establish a meaningful placement improvement. Mean path
length differs by only 0.021 mm. Nine paired conditions reuse three independent
grasp draws; they are not nine independent grasp experiments.

## By camera condition

Each entry summarizes three trials, all successful and without recorded collisions.

| Condition | Spectral XY error | Directional XY error | Spectral mean margin | Directional mean margin |
|---|---:|---:|---:|---:|
| Nominal | 3.730 mm | 3.720 mm | 15.985 mm | 13.183 mm |
| 300 ms delay | 3.911 mm | 3.909 mm | 16.054 mm | 13.249 mm |
| Delay + 4x noise + 1.2 s dropout | 3.096 mm | 3.078 mm | 16.075 mm | 13.255 mm |

Realized observations differ once the controllers choose different actions.
The random seeds, generative settings, initial priors and algorithms are paired.
The initial mean/covariance forecasts are checked against each other in the
artifact audit; covariance projection is the sole method-setting difference.

## Where margins changed

The spectral rule uses z sqrt(lambda_max(C)) in every object clearance direction.
The directional rule uses z sqrt(n^T C n), with the same C and z.

| Mean projected covariance margin | Spectral | Directional | Reduction |
|---|---:|---:|---:|
| Object/obstacle constraints | 16.038 mm | 12.121 mm | 24.4% |
| Object/table constraints | 16.038 mm | 15.444 mm | 3.7% |
| All object constraints | 16.038 mm | 13.229 mm | 17.5% |

These are uncertainty margins, excluding the physical bounding-sphere radius and
geometric clearance. Margins are sampled at accepted candidate plans (hold plans
on rejection) during held-object control updates, across all six horizon nodes.
Camera-loss hold updates do not run optimization and are not included.

Within each directional run, the actual/spectral counterfactual margin ratio is
about 0.826–0.828. That counterfactual uses exactly the same frozen covariance
and candidate geometry. Cross-method mean covariance envelopes can differ
slightly after trajectories diverge. Every logged directional margin was checked
not to exceed its spectral envelope.

Smaller margins follow mathematically from unit-normal projection; they are not
an independent empirical safety result. The larger reduction at obstacle
constraints and small change at the table help explain why the final placement
changed very little. Constraint activity was not instrumented, so attributing the
effect to particular active obstacles would require additional measurements.

## Runtime, implementation and limits

Directional margin derivatives include the changing box normal through the
piecewise signed-distance Hessian, plus the existing rotated grasp-offset
Jacobian. The covariance itself remains frozen during each nonlinear solve.
The directional version adds geometry/derivative work. Its observed mean runtime
rose by 8.16 ms; per-trial p95 timings are retained in the report. This is one
sequential desktop run, with spectral first in each pair, not a controlled CPU
benchmark. Simulation time does not advance during computation; one missed
deadline remains and a guaranteed 10 Hz deployment rate is not established.

The nominal risk parameter is allocated over object/obstacle and object/table
surrogates. Deterministic hand constraints remain unchanged; other robot links,
an episode-wide risk bound, and a release/landing chance constraint are not
covered. The empirical matrix includes uncentered motion-error second moments;
its Gaussian interpretation remains approximate. The earlier faster-motion
calibration failure is not repaired by directional projection or by observing
zero collisions in this pilot.

All **72 tests pass**, including eight new tests for isotropic equivalence,
anisotropic bounds, Gaussian one-sided projection, changing-normal derivatives,
full joint constraint derivatives, shared posterior/covariance, table projection,
closed-loop logging and failure-log handling. All 18 trials and failure counters
are retained; there were no numerical failures.

For the current task, keep spectral buffers as the default. A separate study
should test tighter passages, covariance anisotropy and risk-budget sweeps,
while measuring constraint activity, feasibility and observed safety. Such tests
could establish whether smaller directional margins provide a useful advantage.

Frozen [evidence](../results/directional_constraints_v1/README.md) includes the
report, paired differences, individual results, manifest/model hash and source
snapshot. Full belief/margin, optimizer, sensor-delivery and trajectory logs
remain at `outputs/runs/directional_constraints_v1/`.
