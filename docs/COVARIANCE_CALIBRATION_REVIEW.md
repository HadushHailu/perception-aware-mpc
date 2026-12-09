# Covariance calibration: focused review and study decisions

Reviewed 8 December 2026. This is a bounded, primary-source review supporting the
[calibration study](COVARIANCE_CALIBRATION_STUDY_PLAN.md), not an exhaustive
systematic review or a result of new experiments. The
[evidence matrix](COVARIANCE_CALIBRATION_EVIDENCE.json) records 16 screened works:
13 retained references and three contextual/excluded records. Twelve retained
papers received selected full-text inspection; Piché remains abstract/metadata
only because the manuscript could not be retrieved. Six close methods received
equation, assumption and experiment inspection. This is sufficient for a
baseline recommendation, but not for claiming source-equivalent reproductions.

The subsequent [frozen four-estimator evaluation](COVARIANCE_ESTIMATOR_STUDY_V2_RESULTS.md)
is now complete. It preserves the review's distinction between noise adaptation
and posterior calibration; its outcomes are separate from the literature claims
and development evidence recorded here.

The review supports an empirical calibration study. It does **not** establish a
new noise estimator, a previously unstudied camera-dropout problem, or superiority
over the literature. No estimator/controller code changed and no experiments
were run for this review.

## What the papers change about our question

Adaptive noise estimation, redundant sensing, and dual-camera manipulation all
have direct antecedents. In particular, the inspected dual-view manipulation
work already exercises missing/asynchronous measurements; recent learned
filtering also evaluates posterior uncertainty and missing measurement steps.
Noise changes, two cameras and dropout cannot serve as novelty claims by
themselves. See the method/experiment evidence for
[Ge](https://www.mdpi.com/1424-8220/19/6/1371),
[Zarei](https://arxiv.org/html/2510.05536v1), and
[Unscented KalmanNet](https://arxiv.org/html/2608.04201v2).

The defensible question is narrower: **under matched observations, when does a
lightweight online noise estimate make posterior position uncertainty more
trustworthy than well-tuned fixed noise, and what is its recovery and practical
cost?** Improvement in R estimation must be distinguished from agreement of P
with actual errors. Downstream MPC is one application check after this question
has been evaluated.

Average NEES or a single coverage percentage cannot settle the question.
[Chen](https://discovery.ucl.ac.uk/id/eprint/10185809/1/Kalman_Filter_Auto-Tuning_With_Consistent_and_Robust_Bayesian_Optimization.pdf)
motivates inspecting consistency distributions;
[Levi](https://arxiv.org/html/1905.11659v3) motivates checking error against the
uncertainty actually reported. Our resulting metric decisions appear below.
These are complementary diagnostics, not a new calibration theorem.

## Evidence map

The matrix is the canonical source extraction. Each record distinguishes a
verified paper statement, our derived applicability limit, and unresolved
reproduction details. “Not verified” never means “does not exist.”
Verified citation metadata is also saved in [the bibliography](references.bib).

| Reference | Role in this study | Reading depth | Decision |
| --- | --- | --- | --- |
| Chen et al., 2024 | Consistency diagnostics and fixed tuning | Close method/experiment audit | Use for metric design; do not reconstruct Bayesian optimization |
| Piché, 2016 issue / 2015 online | Deployable innovation diagnostics | Abstract and publisher metadata | Detailed test assumptions remain unverified |
| Särkkä and Nummenmaa, 2009 | Published linear adaptive estimator | Close method/experiment audit | First external estimator candidate |
| Särkkä and Hartikainen, 2013 preprint | Full-R/nonlinear VB extension | Close method/experiment audit | Background and extension limits; no nonlinear implementation |
| Ge et al., 2019 | Redundant measurement noise estimation | Close method/experiment audit | Attribute mechanism; do not call our update RMNCE |
| Zarei et al., 2025 preprint | Closest dual-camera arm application | Close method/experiment audit | Application overlap and correlation assumptions |
| Sinopoli et al., 2004 | Intermittent-observation theory | Selected assumptions/results/examples | Separate covariance stability from finite-outage calibration |
| Kuleshov et al., 2018 | Regression calibration definitions | Selected definitions/method | Distinguish marginal scalar calibration from joint state covariance |
| Levi et al., 2020 v3 | Uncertainty-conditioned diagnostics | Selected definitions/recalibration/experiments | Add reliability diagrams and a strong fixed reference |
| Gibbs and Candès, 2021 | Sequential coverage under shift | Selected algorithm/guarantee | Check feedback availability and time scale of guarantees |
| Chee et al., 2024 | Prediction regions used by control | Selected method/assumptions | Context; calibrated error quantity differs from camera posterior |
| Ko and Shafieezadeh, 2026 v2 preprint | Learned posterior uncertainty | Close method/experiment audit | Recent overlap; training and multivariate limits matter |
| Marques et al., CLAPS, 2026 v2 | Geometric action-prediction sets | Selected assumptions/method/experiments | Context, with marginal guarantee scope |

The additional screen records are original KalmanNet, a withdrawn adaptive
KalmanNet preprint, and calibrated VLA failure-risk gating. They concern related
architectures or different uncertainty objects; they are not admitted estimator
comparators. The withdrawn record is explicitly excluded as technical evidence.

## Closest methods: consequences of the audit

**Published VB-AKF is the feasible external candidate.** The 2009 paper provides
a linear estimator and an author-linked MATLAB demonstration. The demo archive
could not be inspected with the available web tool; its license and exact
contents remain unresolved. This is a useful starting point for verification,
not permission to copy unknown-license code. The later 2013 paper supplies a
full-covariance extension; it should not be conflated with the diagonal-noise
2009 algorithm. We need only one of these variants, not another family of
nonlinear estimators. [Author publication and artifact links](https://users.aalto.fi/~ssarkka/),
[2009 manuscript](https://users.aalto.fi/~ssarkka/pub/vb-akf-ieee.pdf),
[2013 formulation](https://arxiv.org/html/1302.0681v1).

**Redundant sensing does not identify every error source.** Our instantaneous
camera difference and Ge's temporal-difference construction are different
algorithms. Neither attribution nor favorable pilot results justifies a claim
that we invented redundant-measurement adaptation. More importantly, adapting
one shared scalar cannot identify arbitrary sensor-specific covariances,
cross-correlation or shared bias. Those are limitations of our current model,
not faults we need to add to this finite experiment.

**The closest arm paper limits the novelty claim.** Zarei's application is
tracking a moving target, whereas our proposed downstream test transports a
held object. That difference permits a distinct evaluation, but does not prove
that it adds publishable knowledge. Its adaptation-factor comparison also
makes tuning fairness material: an adaptive method cannot be compared only
against an avoidably poor fixed setting.

**Recent learned uncertainty is a relevant boundary, not an automatic baseline.**
UKN's training requirements differ from a filter that learns online from camera
pairs. We should report that distinction explicitly. Its stated limitation on
full multivariate calibration motivates evaluating our covariance shape; it
does not imply that our scalar method solves that limitation.

**Coverage guarantees have different objects and time scales.** Marginal
prediction-region coverage, long-run sequential coverage and short-window
posterior ellipsoid coverage are different claims. The conformal references
clarify these distinctions. Their guarantees cannot be transferred to our
Gaussian MPC margins, particularly when online ground-truth feedback is absent.

## Baseline recommendation before freezing the experiment

Use the following estimator set on identical recorded/synthetic observations.
At review time only the first and third existed. The subsequent
[implementation and engineering qualification](COVARIANCE_ESTIMATOR_QUALIFICATION.md)
now implements all four and passes bounded checks. A versioned study amendment
and final evaluation admission remain pending. The table preserves the work
identified by the review.

| ID | Estimator | Question answered | Remaining work |
| --- | --- | --- | --- |
| F-N | Fixed nominal R | What happens when nominal specifications are used? | Expose current fixed mode in the common harness |
| F-D | Fixed R scale fitted on separate development pairs | Does online adaptation beat an informed fixed compromise? | Fit one scale; freeze it before evaluation |
| A-P | Existing paired-camera EWMA scale | Is the lightweight mechanism useful? | Preserve current timing/rate/bounds and audit logs |
| A-VB | Särkkä–Nummenmaa linear VB-AKF | How does it compare with a published adaptive estimator? | Qualify equations, camera adapter, initialization, forgetting and iterations |

F-D should use one global development mixture with predeclared condition
weights, never one fit per test regime. For independent synchronized 3D pairs,
let d_k = z1_k - z2_k and W_k = R1_k^0 + R2_k^0. Under a common constant variance
multiplier, the Gaussian pair-likelihood estimate is

\[
\hat s_{\rm dev}=\frac{1}{3M}\sum_{k=1}^{M}d_k^\top W_k^{-1}d_k.
\]

This is our derived fixed-R reference. Apply the same declared scale bounds
when comparing with A-P. It needs development camera pairs, not evaluation
truth or a future fault schedule. A post-hoc scaling of **P**, such as a
regression uncertainty recalibrator, is a different experiment and must not be
described as this R fit.

A-VB should remain estimator-only initially. Freeze its covariance
parameterization, coordinate transforms, treatment of absent camera rows,
time-based forgetting during outages, prior and iteration budget. The published
diagonal-noise assumption may require whitening known nominal camera covariance
shapes; verify this against the actual interface before choosing the adapter.
Record its greater number of learned parameters, if applicable. All methods
must receive the same public observations, encoder transforms, Q and initial
state information. Document any labels used for development tuning separately;
evaluation truth is evaluator-only for every method.

Qualification must include a paper-equation fixture, nominal consistency,
missing observations, reacquisition, positive definiteness and finite runtime.
Use an independently written implementation if the demo license cannot be
resolved; do not label it author code or an exact reproduction. If this requires
a new optimization scheme or substantial estimator research, stop and record
the unresolved comparator decision rather than starting a reconstruction loop.

The original plan has 900 streams and two filters (1,800 evaluations). Four
qualified filters would mean 3,600 **filter evaluations**, with zero robot
episodes. This change requires a versioned pre-freeze amendment. It is not
silently included in the current manifest. The four downstream pipelines and
240 planned robot episodes are unchanged and remain unexecuted. There is no
reason to add VB-controlled robot runs before estimator evidence supports it.

## Required analysis and information timing

Retain the planned scalar primary contrast for A-P versus F-N, but interpret it
alongside F-D and the following diagnostics. Freeze the additional estimator
contrasts before collecting evaluation data; do not select the best-looking
metric or comparator afterward.

| Diagnostic | Required interpretation |
| --- | --- |
| Joint 3D coverage at 50/80/90/95/99% | Ellipsoid membership using the matching posterior P and chi-square_3 thresholds |
| Phase and observation-age strata | Show nominal, increased-noise, outage and recovery windows; distinguish outage age from time since noise ended |
| Accuracy and sharpness | Position RMSE alongside log determinant or 95% ellipsoid volume; large uncertainty is not automatically better |
| NEES distribution | Show quantiles/CDF and both tails, not only the ideal mean of three |
| Predicted-variance reliability | Compare mean squared error with mean predicted variance in predeclared development-defined bins; report sparse bins |
| Shape and direction | Whitened error mean/covariance and normalized projections onto fixed axes and relevant passage normals |
| Predictive innovation diagnostics | Score with covariance fixed before seeing the scored measurement; report dimension and camera availability |
| Recovery, cost and downstream behavior | Scale response/lag, coverage recovery, per-update compute, hold duration and existing application outcomes |

For position error e and a Cholesky factor P = LL^T, use L^{-1}e to inspect
whitened errors. A nominal chi-square reference assumes the corresponding
Gaussian calibrated model; it is a reference to test, not an automatic property
of an adaptive filter. Use one coordinate frame, position units and covariance
timestamp consistently. Separate posterior state error from horizon prediction
error and from the covariance used in a constraint margin.

In the current code, the scale is updated from a camera pair **before that same
pair is fused**. A NIS computed using this newly fitted R is not an ordinary
pre-measurement innovation test. Log predictive scores using the prior scale,
then log the adapted scale and posterior separately. Partial-camera and paired
observations also have different innovation dimensions. Do not treat sequential
updates from one capture as independent observations for a statistical test.

Bootstrap whole independent seed blocks, preserving all methods and time
samples within each block. Predeclare bin edges/merging and recovery criteria
using development data. Time samples are not independent trials. Conditional
plots provide empirical diagnostics for the tested strata; they do not prove
distribution-free conditional coverage.

## Implementation limits and proposed paper claim

The source audit of
[PositionPredictor](../perception_mpc/estimation/grasp_prediction.py) confirms
that the current method learns one common R multiplier, uses rate 0.2 and bounds
[1,100], and retains the previous scale without a synchronized pair. It does not
learn full R or Q. The lower bound prevents reporting sub-nominal variance.
For correlated cameras,
Cov(z1-z2) = R1 + R2 - C12 - C21; common bias can disappear from the difference
while remaining in the state error. The present study assumes independent,
zero-mean camera errors and should state that restriction plainly.

Proposed contribution statement, conditional on the eventual evidence:

> We evaluate posterior position-covariance calibration for fixed and adaptive
> estimators under matched two-camera noise shifts and finite outages. The study
> compares a nominal model, a development-fitted fixed reference, a lightweight
> paired-camera update and a qualified published adaptive estimator, measuring
> joint coverage, sharpness, directional error, transient recovery and cost.
> A fixed-base manipulation task tests downstream consequences using a shared
> Gaussian chance-constrained controller. Conclusions are restricted to the
> synthetic sensing model and tested conditions.

This is a proposed experimental contribution, not an established literature gap
or a reported result. The immediate next deliverable is the estimator interface
and bounded VB qualification specification, together with the existing-artifact
logging audit. Amend the protocol only after qualification. Keep the execution
lock, seed separation and stop rules in the study plan.
