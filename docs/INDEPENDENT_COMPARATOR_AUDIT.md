# Independent published comparisons: selection and fidelity audit

**Audit date:** 8 December 2026. **Status:** source screening and implementation
admission plan; no new simulation episodes or comparative results.

**Paper question:** A Comparative Evaluation of Gaussian Chance-Constrained and
Belief-Space Model Predictive Control for Robotic Manipulation under Sensing
Uncertainty.

The next work is an independent literature comparison, with the internal
Gaussian/joint variants retained as mechanism ablations. The earlier
[800-case version-1 design](FIXED_BASE_STUDY_V1.md) is an archived design candidate,
not the approved execution matrix: it lacks an independently validated published
fixed-arm belief-space controller. Preserve its configuration, case list and
hashes. Select/admit references before issuing a replacement execution protocol.
The [admission registry](../configs/independent_comparator_admission.json) records
the open roles. No baseline is admitted by this document.

## What independent means

A published method must be identifiable independently of our project's variants.
Prefer a verified author implementation pinned to a revision and license. If an
independent implementation from equations is necessary, identify it explicitly
and validate it against the source algorithm and original task. Our authorship
of the reimplementation does not make the underlying published method an
internal ablation, but it introduces implementation-validity uncertainty that
must be evaluated. A third-party repository is not automatically author code.

Use four distinct labels throughout code, tables and paper:

| Label | Evidence required |
| --- | --- |
| Author-code reproduction | Verified author provenance, source revision/license, original model/task/settings, measured deviations |
| Independent paper implementation | Equation/algorithm mapping, validation checks, original-task reconstruction, unresolved parameters listed |
| Common-task adaptation | Native validation plus an explicit list of changes to robot, sensing, cost, constraints, timing and estimator |
| Internal ablation | A controlled change within our implementation; never presented as another published method |

Do not let our joint extension stand in for all published belief-space MPC.
Likewise, Gaussian belief models, Gaussian chance constraints and belief-space
optimization are overlapping attributes, not mutually exclusive families.
Record which forecasts depend on candidate actions and future observations for
each actual algorithm. A Gaussian method can propagate covariance along the
horizon without jointly optimizing every belief or feedback parameter.

## Primary-source candidate findings

This is a focused audit, not an exhaustive systematic review or a 2026 SOTA
ranking. Detailed relevant sections were checked for the first four candidates;
remaining sources were screened for method/task compatibility. Unrecovered
parameters are not asserted to be absent from every available source.

### B1: Patil et al., ICRA 2014 — first belief-space admission candidate

[Paper](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf),
[mathematical appendix](https://rll.berkeley.edu/beliefopt/ICRA2014_appendix.pdf).
Sections IV--V and Algorithm 1 explicitly use repeated optimization/execution in
an MPC loop. Section VI-B has a stationary three-link arm locating an uncertain
object under arm-induced occlusion, with fixed and rotating-camera variants.
The method uses Gaussian beliefs, an EKF, progressive smoothing of visibility
boundaries and belief updates from informative non-detections. Native arm
examples compare behavior with state-space planning; the timing table uses
12 intervals and reports initial/total computation of 3.9/9.5 s for the fixed
camera and 15.3/30.9 s for the rotating camera, on a 3.2 GHz PC. These are not
modern runtime targets. The paper does not evaluate probabilistic obstacle
avoidance. Role: directly relevant historical belief-space MPC, not current-SOTA
superiority evidence.

**Admission work:** recover numerical geometry, priors/noise, horizon timing,
objective/limits, initialization and smoothing/stopping settings; document all
reconstruction assumptions. Match the original model before Franka adaptation.
Validate implementation features separately from task outcomes. An arbitrary
smooth visibility penalty is not the complete reference method.

**Artifact finding:** exact licensed author code is not verified. The nearby
[beliefopt page](https://rll.berkeley.edu/beliefopt/) describes a different
covariance-free WAFR work; do not treat it as proof of code for this ICRA method.
The linked ICRA appendix is relevant mathematical material, not an executable
artifact. Contacting authors is a separate action, not performed by this audit.

### G1: Dai et al., ICRA 2019, p-Chekov — Gaussian arm-planning candidate

[Author-hosted paper](https://sylviadai.github.io/personal_webpage/libs/ICRA19_0156_MS.pdf).
Uses LQG-based Gaussian state uncertainty, quadrature collision-risk estimates,
roadmap/trajectory optimization and risk reallocation for a seven-joint Baxter
arm. Section V compares against deterministic Chekov in pole/container tabletop
scenes: 500 start/goal pairs per scene, 100 noisy executions per retained case,
and a 10% risk setting. High-risk start/goal cases are filtered before evaluation;
that selection must be disclosed in a reproduction. Metrics include planning
success, collision risk and computation. Its native algorithm generates a plan
before execution; this is not a verified receding-horizon MPC baseline. A Franka
MPC wrapper changes the method and needs separate validation. Exact usable
author code/license remains unverified.

**Decision:** useful independent Gaussian-risk planning reference, conditional
on scope and reproducibility. Do not silently use it to fill a slot requiring
an original published fixed-arm Gaussian CC-MPC system.

### S1: CC-VPSTO — independent sampling-based chance-constrained MPC

[Inspected revision](https://arxiv.org/html/2402.01370v4),
[Oxford publication listing](https://ori.ox.ac.uk/groups/goals/publications-goals)
(IJRR 2026). The arm experiment is Franka conveyor crossing with a stochastic
box and a waiting option. Current box position is treated as exact; its future
motion is uncertain. Hardware planning uses 3 Hz, 100 samples, a 3 s prediction
window and 50 ms rollouts. Hardware evaluation uses 70 runs per risk threshold,
including zero threshold, with crossing duration, collisions and clearance.
Simulation comparisons hold the optimizer fixed and compare its confidence
adjustment with ordinary sampling/VaR and CVaR approximations. It is neither
restricted to Gaussian uncertainty nor a substitute for a future-information
belief-space baseline. Complete licensed CC-VPSTO author code is unverified;
the public underlying VP-STO optimizer is not the full method.

**Decision:** valid recent external risk-planning candidate, secondary to the
missing belief-space comparison. Preserve native prediction window and trajectory
duration as distinct quantities; changing either is a declared adaptation.

### M1: Filter-Aware MPC, L4DC 2023 — independent information-aware middle ground

[Official proceedings](https://proceedings.mlr.press/v211/kayalibay23a.html),
[paper, Section 5.4](https://proceedings.mlr.press/v211/kayalibay23a/kayalibay23a.pdf).
The fixed-arm task is a two-link Brax reacher with observations suppressed in a
region and noisy actuation. It uses a bootstrap particle filter and a learned
trackability model trained with 5,000 rollouts of 50 steps. Arm comparisons are
ordinary MPC, the learned filter-aware controller, an RNN policy and an easier
fully observed MPC condition; the main plotted arm outcome is final goal
distance. The RNN has an advantage in this example. The 100-by-200 rollout
description in the preceding navigation section must not automatically be
assigned to the arm experiment. Author code/training assets and dependency
versions remain unverified. Its learned error predictor is not full belief-space
trajectory optimization.

**Decision:** conditional comparator for the information-versus-computation
tradeoff. Match training effort and preserve its particle filter/critic; substituting
our EKF and a hand-written visibility cost would define another method.

## Additional sources and scope decisions

| Work and primary source | Verified relevance | Decision for the first fixed-base study |
| --- | --- | --- |
| [Platt et al., RSS 2010](https://www.roboticsproceedings.org/rss06/p37.html) | Maximum-likelihood belief dynamics and replanning for a planar locate-and-grasp problem | Foundational reserve, not automatically a seven-joint-arm reproduction; exact artifact and parameter audit still needed |
| [Jankowski et al., robust pushing](https://arxiv.org/html/2404.02795v2), [IJRR 2025 record](https://journals.sagepub.com/doi/10.1177/02783649251318046) | Contact-driven belief dynamics; receding-horizon bimanual pushing with camera feedback is demonstrated | Recent belief-control reference, but requires uncertain pushing/contact dynamics; a welded-grasp transfer would remove its central mechanism |
| [Enwerem et al., v2](https://arxiv.org/html/2604.03868v2) | Accepted CDC 2026 manuscript; latent-parameter particle belief and CVaR/MPPI for MuJoCo stowing | Current-state availability and static latent-parameter assumptions differ from hidden-state camera tracking. Algorithm 1 samples the current posterior for rollouts; it does not by itself establish candidate-dependent future measurement updates. Artifact audit pending; not an interchangeable active-sensing baseline |
| [Messerer et al., 2023](https://arxiv.org/html/2209.07973v3) | Output-feedback MPC with coupled prediction/estimation covariance and optimized feedback; pinned author code already used | Original example is mobile; keep its native reproduction for Phase II and the existing Franka adaptation supplementary under the user's fixed-source-first preference |
| [van den Berg et al., IJRR 2012](https://rll.berkeley.edu/~sachin/papers/Berg-IJRR2012.pdf) | Gaussian belief-space iLQG; native demonstrations are holonomic/nonholonomic robots | Mathematical prior art/reserve; not verified fixed-arm-origin evidence. An available third-party implementation is not author code |
| [Wirnshofer et al., RSS 2020](https://www.roboticsproceedings.org/rss16/p023.pdf) | Partial-observability manipulation with particle/GMM estimation and learned selection among motion controllers | Relevant manipulation reference, but not an MPC comparator merely because it uses belief states |
| [Tremblay et al., tactile belief control](https://arxiv.org/abs/2312.00215) | Learned generative model, information-seeking MPC and physical arm property estimation | Different sensing/training/contact task. Do not remove its learned model and call a camera-only adaptation a faithful reproduction |
| [Zhang and Ohtsuka, 2023](https://ietresearch.onlinelibrary.wiley.com/doi/10.1049/cth2.12456) | Gaussian output-feedback chance-constrained MPC and dynamic programming | Section 5 evaluates a stirred-tank reactor, not an arm. Relevant algorithmic prior art, not a fixed-arm-origin comparator |
| PAS-MPC | User-excluded work | Excluded from comparator selection; no implementation or comparison scheduled |

## Recommendation and the remaining selection gap

1. Prioritize **B1** for the independent belief-space MPC comparison. It has
   the verified method, sensing mechanism and arm example needed for this question.
2. Keep **S1** as the recent independent chance-constrained control candidate.
   It cannot be called a Gaussian method or fill the belief-space role.
3. Audit **G1** as a Gaussian arm-planning reference, with its non-MPC status
   visible. The stricter role of an independently reproduced, original fixed-arm
   Gaussian CC-MPC system remains **unfilled**. This audit does not claim that
   such a paper does not exist.
4. Treat **M1** as a conditional additional method or replacement based on
   reproducibility, not an automatic extra batch. Defer unrelated contact,
   tactile, mobile and hardware extensions.

Two independent external methods can support a focused comparison of our
Gaussian controller with published belief-space and sampling-based approaches.
A stronger claim about published Gaussian-versus-belief-space MPC families needs
the Gaussian role resolved as well. Do not select a weak match simply to fill a
table or infer that the newest title is the strongest comparator.

## Fidelity and fair-comparison requirements

### First validate the native reference

Create a per-reference manifest before implementation: paper/version/venue,
artifact origin/revision/license, native state/control/measurement dimensions,
dynamics, uncertainty and noise model, estimator, objective, constraints,
observation logic, horizon/grid, solver/initialization, fallback, task geometry,
reported metrics and unresolved values. Attach source equation/section locations
to each item. Mark every number as source-derived, recovered from code or chosen
for reconstruction. Freeze unresolved reconstruction choices before collecting
performance data.

Build numerical checks for the actual algorithm, not tests that just repeat our
code. Check belief propagation against analytic special cases, matrix symmetry
and positive semidefiniteness, derivatives, risk calculations and fault timing.
Use declared native examples for behavioral validation. Recover original metrics;
do not invent aggregate success rates from an illustrative paper figure.

Native reconstruction and common-task adaptation are different evidence. A
source method with exact current observations first receives those observations
in its native reconstruction. Its later noisy-camera results are an extension.
Do not interpret degradation outside original assumptions as a failed native
reproduction or a refutation of its original guarantees.

### Then compare on a common manipulation task

Share the physical robot, task/goals, action limits, sensor streams, priors and
public model access. Pair initial conditions and exogenous random streams; actual
observations can differ with the robot trajectory. Keep evaluator truth private.
Report native settings separately from a common resource-budget comparison.
Different horizon lengths, costs, risk definitions, model approximations and
training resources must be recorded, not erased by identical controller names.

**Preserve estimation mechanisms.** In a complete-system comparison a published
method keeps the estimator required by its algorithm. A separate common-estimator
planner comparison is an adaptation/ablation, not automatically a reproduction
of that full system. In particular, replacing a reference posterior update with
our shared filter can remove part of the method being evaluated.

**Distinguish absent data from informative non-detection.** A missing packet or
camera outage does not establish that an object lies outside a visible region.
Supply common frame/timestamp/detection-status metadata; model uncertainty about
the cause if it is unknown. Never apply a geometric negative-observation update
to every random dropout. Test this distinction before a sensing-fault comparison.

**Separate method and implementation effects.** Preserve the native objective,
filter and risk formulation in the reproduction. In common-task comparisons,
declare all changes, including numerical variance floors and regularization.
Match tuning opportunity; include build/training and steady-state costs. Physical
failures, numerical failures, budget termination and unattempted cases stay
separate. A hold command is a fallback behavior, not a safety proof.

Keep native scores and common task success/collision/accuracy/clearance,
uncertainty calibration, observation age, recovery and runtime scores. Use paired
episode-level intervals and report unresolved comparisons. Neither a short
runtime trace nor a tiny set of successful runs establishes family-wide
equivalence, collision guarantees or SOTA superiority.

## Bounded next work

- Finish the B1 artifact/parameter manifest and mathematical validation first.
- Resolve the G1/MPC qualification and select the second external reference;
  document inclusion/exclusion reasons independent of performance.
- Produce source-faithful reference adapters and native-task reconstructions.
- Revise the shared task and case matrix only after these methods are admitted.
  Preserve the old v1 artifact; do not silently add references to its 800 cases.
- Freeze one finite replacement protocol, including native validation allowance,
  development limits, evaluation size, compute limits and stopping rules.
- Execute that protocol once, then analyze outcomes and render recorded evidence.

The current work is source audit and admission preparation. No new controller
has been completed or admitted, and no simulation experiment was started here.

**Implementation follow-up, 8 December 2026:** the
[B1 record](PATIL_REFERENCE_IMPLEMENTATION.md) and
[manifest](../configs/patil_2014_admission.json) now map the source equations and
unrecovered parameters. An independent numerical core passes 14 component tests.
The complete SQP/homotopy controller, native geometry and behavior validation are
still pending; the candidate remains unadmitted. No simulation episodes were run.

**Geometry/MPC follow-up:** the
[bounded reconstruction record](PATIL_RECONSTRUCTION_RESULTS.md) now documents
implemented visibility geometry, SQP/homotopy and the shrinking-horizon runner.
The two original cases stopped before actuation on QP failures. A checked repair
passes both initial planner-only replays; no additional full cases were run.
Closed-loop behavior after repair is still unvalidated and B1 remains unadmitted.

**Closed-loop follow-up:** [two post-repair cases](PATIL_CLOSED_LOOP_VALIDATION.md)
were run with unchanged settings. The fixed-camera case passed reaching, while
the rotating-camera case stopped after one action on a later SQP iteration limit.
Trace audits passed, but informative non-detection was not exercised. B1 remains
unadmitted; these reused engineering cases are not literature-comparison results.

**Numerical follow-up:** [sampled-branch SQP](PATIL_NONSMOOTH_RESOLUTION.md)
resolves the captured rotating-camera replan under unchanged outer limits.
57 targeted tests and the saved-plan audit pass. This is an independent
numerical extension with explicit finite-sampling limitations. New closed-loop
validation and source-fidelity/departure review are pending; B1 is unadmitted.

**Closed-loop revalidation follow-up:** the [frozen replacement-solver cases](PATIL_CLOSED_LOOP_REVALIDATION.md)
both fail on initial QP fallbacks at slope 27. No command or sensing update is
applied. Six intermediate stage certificates and rejected candidate forecasts
pass independent checks, but full-plan acceptance fails. 58 targeted tests pass.
QP fallback acceptance and complete failed-QP capture are the next bounded
diagnostic; source-fidelity review and published comparator admission remain open.

**QP follow-up:** [complete captured QPs](PATIL_QP_ACCEPTANCE_REPAIR.md) reproduce
both legacy failures and pass independent convexity/primal/dual checks. The
fallback now admits the certified polished result without requiring the earlier
SLSQP success flag. Both captured-QP validations and 67 tests pass. No new
closed-loop episodes were run; the next two-case protocol is prepared, while
source-fidelity review and comparator admission remain pending.

**Post-QP-repair closed-loop follow-up:** the [v3 two-case run](PATIL_CLOSED_LOOP_V3_RESULTS.md)
passes the former QP rejection points, then both initial plans reach the
40-iteration limit at slope 27 with sampled stationarity residuals about
4.8e-4 versus 1e-5 required. Zero commands are applied. Offline candidate and
stopping audits agree with the failures; sources retain their 67-test evidence.
Saved visibility-model/backtracking diagnosis is next. B1 remains unadmitted.

**Source/directional follow-up:** the [value-only audit](PATIL_DIRECTIONAL_AUDIT.md)
reproduces saved line searches, verifies covariance sensitivities independently
and identifies optimistic extrapolation across unrepresented nearby visibility
features. Accepted tiny fractions leave the trust radius unchanged. This is a
mechanism in our reconstruction's numerical extension; it adds no optimizer
calls, controller repair or robot episodes. The source algorithm was rechecked,
but exact matching author code/settings remain unverified. B1 remains unadmitted.

**Sampling/trust correction follow-up:** the [bounded saved-stage validation](PATIL_GLOBALIZATION_VALIDATION.md)
implements rejected-branch memory and short-step trust contraction. Both saved
alpha-27 stages fail with invalid cut weights and non-descent directions despite
terminal QRQP success. Candidate forecasts, physical feasibility, sample locality
and 78 tests pass; those checks do not validate convergence. Exactly two saved-
stage solves, zero new episodes. Complete terminal QP capture/certification is
needed before another full plan. B1 remains unadmitted.
