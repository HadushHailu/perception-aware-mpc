# Saved-failure audit: local visibility models and step acceptance

**8 December 2026 — a concrete mechanism is identified in our numerical
reconstruction.** The model accurately predicts sufficiently small movements,
but larger proposed steps cross nearby shadow boundaries whose nearest-feature
sets are absent from the local samples. Predicted improvement then becomes an
actual cost increase. Backtracking accepts tiny fractions, while the next trust
radius stays unchanged. This explains the small-step progress observed before
the [v3 iteration-limit stops](PATIL_CLOSED_LOOP_V3_RESULTS.md).

The covariance calculations and their distance sensitivities agree with
independently expressed calculations in these checks. This narrows the numerical
investigation toward sampling and step globalization in our added solver. It
does not prove that every derivative or geometry case is correct, or that one
particular repair will make the full controller converge. **No controller
source, parameter or acceptance threshold was changed. No optimizer, new robot
episode, command or sensor acquisition was run.**

## Source-fidelity check

The primary [ICRA paper](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf)
and [appendix](https://rll.berkeley.edu/beliefopt/ICRA2014_appendix.pdf) were checked
again. The implementation follows their maximum-likelihood belief forecast,
covariance/effort objective, signed-distance sigmoid and MPC/homotopy structure.
The paper delegates numerical optimization to SQP; it does not establish
equivalence of our particular optimizer.

| Component | Implementation status in this reconstruction |
| --- | --- |
| Belief propagation and masked gain, Eq. (3) | Equations mapped; information-form value checks agree for the declared noise |
| Objective and constraint classes, Eq. (4) | Same structure; weights, limits and target box are declared choices |
| Sensing relaxation, Eq. (5) | Same sigmoid; our geometric realization is separately declared |
| Algorithm 1 | Reset slope, multiply by three, reintegrate, replan remaining intervals and apply first action |
| Optimization variables | Our controls-only elimination differs from explicit belief/control transcription |
| Numerical solver | Our deterministic branch samples, epigraph QPs, BFGS guards, backtracking and certificates are extensions |
| Experiment settings | Exact author arm parameters and numerical tolerances remain unrecovered |

The linked [project page](https://rll.berkeley.edu/beliefopt/) and
[repository README](https://github.com/gkahn13/bsp) identify a WAFR submission.
The repository also lists a `planar` directory, so its relevance to the ICRA
experiment cannot be dismissed from the README alone. Directory and API reads
were unavailable in this audit. Exact matching code, revision, settings and
license remain unverified; no code was retrieved or author contacted. This is
a bounded artifact-access limitation, not proof that relevant code is absent.

The controller remains an **independent reconstruction with numerical
extensions**, unadmitted as a published comparison baseline.

## Frozen value-only diagnostic

The [protocol](../configs/patil_directional_audit_v1.json) freezes the last five
saved iterations (35–39, zero-based) at slope 27 for each camera case. It probes
the already recorded QP directions at fixed fractions, including all original
backtracking fractions, smaller fractions and three negative probes. There is
no search for a new optimal trajectory.

Exactly **290 production objective rollouts**, **290 independent information-
form rollouts** and **144 covariance-only distance-sensitivity rollouts** were
evaluated in 4.958 s, within the frozen bounds. These are forecast evaluations,
not executed simulator steps or additional episodes. The independent calculation
reconstructs cumulative joint motion, constraints and covariance cost, while
sharing the declared visibility geometry. It is not an independent geometry
implementation or an independently solved nonlinear plan.

| Check | Largest observed difference across both cases |
| --- | --- |
| Independent total forecast cost | 1.78e-15 |
| Replayed saved actual merit reductions | 0, exact |
| Reconstructed saved model reductions | 6.94e-15 |
| Covariance-cost sensitivity to future distances | 7.11e-9 |
| Small-step directional slope relative error at the last row | 1.05e-5 |

For covariance sensitivity, distance perturbations of 1e-5, 1e-6 and 1e-7 m
were evaluated in an independent information-form recursion. The best errors
are below 7e-10; the table reports the worst across these scales. Polygon
membership agrees with the separate camera-to-point ray test at all **3,360
probed future poses**. That checks membership at the sampled points, not the
accuracy or continuity of every signed distance.

To compare saved model and actual merit, the audit reconstructs the linear
slopes and terminal penalty using stored branch gradients and independently
recomputed constraints. The scalar curvature along each saved direction is
inferred from its recorded full-step prediction, because the full BFGS matrix
was not stored. Agreement across the logged fractions checks line-search
algebra; it does not independently certify that curvature matrix. Post-
processing consistency tolerances are diagnostic checks, not new controller
thresholds or a predeclared success criterion for a robot experiment.

## The observed boundary crossing

At iteration 39, both cases have almost identical behavior:

| Trial fraction of the saved QP direction | Model forecast | Actual outcome |
| --- | --- | --- |
| 1/65536 | Improvement about 3.8901e-10 | Matching improvement; local slope agrees |
| 1/32768 | Improvement about 7.7802e-10 | Improvement about 7.7801e-10; recorded accepted trial |
| 1/16384 | Improvement about 1.5560e-9 | **Cost increases about 4.1e-10** |
| Full direction | Improvement about 1.2747e-5 | **Cost increases about 4.2965e-4** |

At 1/16384, the first newly observed nearest-feature set is at future pose 5:
`shadow(0,4)` changes to `shadow(0,12)`. That alternative was absent from this
pose's recorded sample set. Its joint displacement is **4.22e-7 rad** in max
norm, beyond the **1e-7 rad** sampling neighborhood. More future poses encounter
unrepresented feature sets at larger fractions. The grid brackets the first
observed change; it does not locate the exact boundary.

![Model prediction versus actual merit along the saved directions](../results/patil_directional_audit_v1/directional_model_audit.png)

The top panels show agreement at very small fractions and opposite predictions
after nearby visibility-feature changes. The bottom panels count future poses
with feature sets absent from the recorded model. Positive merit reduction
means improvement. These are value probes around saved plans, not robot motion
or comparative controller performance.

## Why the same difficulty persists

The current code rebuilds its sampled model from a fixed tiny neighborhood.
It does not retain new branch gradients encountered at rejected trial points.
It shrinks the trust radius when every backtracking trial fails; after an
accepted short trial, that radius stays unchanged. In both traces the last
four radii remain **0.03125 rad/s**, despite accepted fractions between
1/65536 and 1/4096. The next QP can therefore propose another large extrapolation
from a narrow local sample.

The recorded curvature updates are skipped across sampled/changed branches,
as designed. Directional curvature in these rows is consistent with the initial
0.05 value; this is a directional observation, not reconstruction of the entire
matrix. Sampling exclusions, curvature policy and acceptance logic were all
engineering choices in our extension. Together, the saved traces provide a
specific explanation for slow progress under the 40-iteration budget. They do
not establish that the published method has the same failure or that the
physical reaching task is infeasible.

## Decision and next bounded work

Do not add closed-loop experiments to diagnose this mechanism. The next
candidate correction should make the local model and allowed trial displacement
consistent: for example, retain feature-consistent gradients from rejected
trials and update the trust radius after heavy backtracking. Any such change
must be explicitly labelled as another numerical extension, tested against
known corner cases and this saved stage before a new frozen robot run. It is
not implemented or claimed sufficient here. Increasing the iteration limit is
not supported as a demonstrated repair by this audit.

For the comparative paper, source/artifact qualification remains a separate
requirement. This audit is neither an independent nonlinear optimizer comparison
nor exact author-code validation. The published Gaussian CC-MPC reference role
also remains unresolved.

The [archive](../results/patil_directional_audit_v1/summary.json) contains frozen
inputs/sources, all probes, independent calculations, derived findings, the
figure and checksums. The existing 67-test evidence remains applicable to the
unchanged numerical controller; it was not rerun or expanded for this value-only
audit. Cumulative counts remain eight attempted episodes, one completed episode,
13 applied steps, seven later diagnostic planner replays, three saved-stage validations
and two captured-QP solver validations. This adds zero optimizer calls.

Reproduction uses a fresh output directory:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.analysis.audit_patil_directional \
  --protocol configs/patil_directional_audit_v1.json \
  --output outputs/runs/patil_directional_audit_v1
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.analysis.plot_patil_directional \
  --run outputs/runs/patil_directional_audit_v1 --derive-only
MPLCONFIGDIR=/tmp/patil-directional-audit-mpl python3 \
  -m perception_mpc.analysis.plot_patil_directional \
  --run outputs/runs/patil_directional_audit_v1
```
