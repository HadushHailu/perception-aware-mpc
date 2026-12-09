# Literature review for covariance calibration

The review must establish how to evaluate posterior covariance calibration,
which existing adaptation/calibration methods are relevant, and what a focused
manipulation experiment could add. It supports the
[active study](COVARIANCE_CALIBRATION_STUDY_PLAN.md). The source list below is a
starting set checked against primary sources; it is not a completed systematic
review or a verified novelty claim.

The [first focused review](COVARIANCE_CALIBRATION_REVIEW.md) and its
[evidence matrix](COVARIANCE_CALIBRATION_EVIDENCE.json) now record the bounded
screen, six close method/experiment audits, metric decisions and baseline
recommendation. Thirteen references are retained, including one with only
abstract/metadata access; twelve received selected full-text inspection. The
starting-list annotations below describe the earlier screening stage. They do
not replace the updated evidence matrix or imply that every method has been
reproduced.

## Six connected areas

| Area | Questions the review must answer | Consequence for our study |
| --- | --- | --- |
| Statistical consistency and calibration | What do NEES, NIS, empirical coverage, likelihood and sharpness test? Which assumptions justify chi-square references? | Establish valid metrics and avoid treating a correct average statistic as complete calibration |
| Online noise estimation | How do innovation matching, redundant measurements and variational Bayesian methods estimate R or Q? What is identifiable? | Attribute our scalar update and identify an appropriate estimation baseline |
| Camera fusion and correlation | How are common bias, shared dynamics, measurement correlation, synchronization and pose geometry handled? | Delimit our independent, synchronized two-camera model and assess the closest manipulation work |
| Missing observations and recovery | Which results concern expected covariance stability, burst losses, individual-camera losses or transient calibration? | Separate established dropout theory from the empirical outage/reacquisition question |
| Recalibration and prediction regions | How do fixed scaling, learned covariance and conformal methods improve coverage? What guarantee is marginal or conditional? | Separate covariance estimation from calibration of uncertainty sets |
| Consequences for control | How is uncertainty used in tightening, risk allocation and constraint evaluation? Is the calibrated quantity state error or model prediction error? | Keep MPC as application validation and avoid transferring unrelated safety guarantees |

Measurement covariance R, process covariance Q, posterior covariance P, and
uncertainty-set coverage are different objects. A method estimating R need not
produce calibrated P under model error. A calibrated prediction set need not
identify a Gaussian covariance or supply conditional coverage during an outage.
Each paper must be classified by the object it actually estimates or validates.

Camera geometric/extrinsic calibration is a separate topic. Include it only
when its uncertainty directly affects the covariance claim, rather than allowing
the word calibration to broaden the search into camera parameter estimation.

## Starting papers and their review roles

1. [Chen et al., Kalman Filter Auto-Tuning With Consistent and Robust Bayesian Optimization (2024)](https://discovery.ucl.ac.uk/id/eprint/10185809/1/Kalman_Filter_Auto-Tuning_With_Consistent_and_Robust_Bayesian_Optimization.pdf).
   The author manuscript explicitly discusses ambiguity in tuning with NEES/NIS
   and the distributions of those statistics under mistuning. Use it to examine
   what our consistency diagnostics can establish. Source checked: abstract
   and opening formulation; DOI 10.1109/TAES.2024.3350587.
2. [Piche, Online tests of Kalman filter consistency](https://researchportal.tuni.fi/files/3250626/KFconsistency2015.pdf).
   The indexed author-manuscript opening describes NIS tests without true state.
   Use it to separate deployable innovation diagnostics from evaluator-only
   NEES. Direct PDF retrieval failed in the current tool; complete full-text
   inspection before relying on detailed assumptions. The indexed manuscript
   is dated December 2014. The subsequent metadata check resolves first online
   publication to May 2015 and the journal issue to January 2016,
   30(1):115-124, DOI 10.1002/acs.2571. Full-text access remains unresolved.
3. [Sarkka and Hartikainen, Variational Bayesian Adaptation of Noise Covariances in Non-Linear Kalman Filtering (2013 preprint)](https://arxiv.org/abs/1302.0681).
   The formulation jointly estimates state and time-varying measurement
   covariance while taking process covariance as known. Read the approximation,
   covariance evolution and experiment sections as a candidate alternative to
   scalar covariance matching. Source checked: abstract and first formulation.
4. [Ge et al., Adaptive Unscented Kalman Filter for Target Tracking with Unknown Time-Varying Noise Covariance (2019)](https://www.mdpi.com/1424-8220/19/6/1371).
   The paper uses redundant measurements for measurement-noise estimation and
   innovation/residual information for process-noise estimation. This is direct
   attribution context for our two-camera disagreement statistic, not a claim
   that our code implements the complete UKF. Source checked: abstract and
   method discussion.
5. [Zarei et al., Correlation-Aware Dual-View Pose and Velocity Estimation for Dynamic Robotic Manipulation (2025 preprint)](https://arxiv.org/abs/2510.05536).
   This is a close application reference: adaptive Lie-group filters, eye-in-hand
   and eye-to-hand sensing, correlation-aware fusion, and physical-arm tracking.
   Inspect its uncertainty evaluation, missing-measurement protocol and
   adaptation assumptions in detail. Source checked: abstract and selected
   fusion/experimental passages. A keyword search alone cannot establish that
   a metric or experiment is absent.
6. [Sinopoli et al., Kalman Filtering With Intermittent Observations (2004)](https://web.eng.ucsd.edu/~massimo/Papers_files/Kalman.pdf).
   Studies observation arrival and expected error-covariance boundedness under
   its system/arrival assumptions. Read its assumptions before connecting the
   results to our scheduled finite outages. Source checked: opening, critical
   arrival-rate discussion and selected examples.
7. [Kuleshov et al., Accurate Uncertainties for Deep Learning Using Calibrated Regression (2018)](https://proceedings.mlr.press/v80/kuleshov18a.html).
   Useful for calibration definitions, recalibration and sharpness. Its regression
   setting and data assumptions must be distinguished from joint multivariate
   posterior ellipsoids in a temporal filter. Source checked: proceedings record
   and opening definition/assumption passages.
8. [Chee et al., Uncertainty quantification and robustification of model-based controllers using conformal prediction (2024)](https://proceedings.mlr.press/v242/chee24a.html).
   The official paper record connects model-uncertainty regions to dynamic
   constraint tightening. Review the full assumptions and calibrated error
   quantity before comparing it with camera/state estimation. Source checked:
   official abstract; full method/theorem audit remains to be done.
9. [Ko and Shafieezadeh, Unscented KalmanNet (2026 preprint)](https://arxiv.org/abs/2608.04201).
   The retrieved v2 explicitly learns covariance corrections and evaluates
   posterior calibration. It is a recent alternative, not an automatically
   admitted benchmark or evidence of a universal ranking. Separate training
   labels, evaluation truth, runtime inputs, datasets and computational cost.
   Source checked: v2 abstract/metadata; detailed audit pending.
10. [CLAPS, Lies We Can Trust (retrieved arXiv v2)](https://arxiv.org/html/2512.10294v2).
    Its opening describes conformal action-prediction regions on SE(2) and
    marginal coverage. Use it to examine calibrated sets versus Gaussian
    covariance, volume efficiency and guarantee scope. Its mobile-robot action
    predictions do not by themselves benchmark posterior object estimation.
    Source checked: selected introduction and scope statements.

These papers occupy different roles: definitions, adaptation candidates,
application context, or uncertainty-set alternatives. They must not all be
presented as interchangeable estimator benchmarks.

## Depth of reading

Start with about 20 screened primary-source records and select roughly 10 to 12
core full-text papers. Prioritize four or five nearest methods for an equation,
assumption and experimental audit. Expand only to resolve a concrete missing
method, assumption or closer overlapping study. Stop when the metric choices,
baseline choice and contribution question are supported; a larger citation
count is not the objective.

Record the exact version, publication status, query and inclusion reason.
Use backward citations for foundations and forward searches for closer recent
work. Surveys can locate methods; technical claims should point to original
papers. Keep preprints distinct from peer-reviewed publication records.

For each core paper, extract:

- Which of Q, R, P or a prediction region is learned, and in which coordinate
  frame; scalar, diagonal or full covariance; position versus full pose.
- The update equations, regularization, forgetting rate, initialization and
  positive-definiteness treatment, with equation/page references.
- Gaussianity, bias, sensor independence, synchronization, dynamics and
  stationarity assumptions; treatment of hyperparameter uncertainty.
- Ground truth or labels used separately for training, calibration, online
  estimation and evaluation; required measurements and number of sensors.
- Noise shifts, loss process, outage duration, single-camera availability,
  reacquisition and evaluation windows actually exercised.
- Accuracy, NEES/NIS distributions, multi-level joint coverage, covariance
  sharpness, likelihood and temporal dependence handling.
- Robot/task, simulation or hardware, repeat counts, comparators, ablations,
  uncertainty intervals and any downstream control outcome.
- Code, license and exact revision if obtainable; enough parameters to reproduce
  the estimator. Missing artifact evidence is not evidence that code does not
  exist.

Mark limitations as author-stated, logically derived from assumptions, or
unverified. An experiment not included in an inspected passage is not evidence
that the entire literature lacks it.

## Critical checks specific to our implementation

Our paired-camera statistic assumes synchronized observations of the same
quantity. In general, the covariance of z1-z2 is R1+R2-C12-C21, where C12/C21
are cross-covariances. Ignoring these terms needs an independence justification.
A common camera bias can cancel from the difference while still biasing the
estimated object position. Review these as scope limits; they do not
automatically add new fault families to our experiments.

Check whether estimating noise from a capture and updating the state with that
same capture changes the nominal reference distribution of innovation tests.
NIS must be evaluated with its information timing made explicit. Avoid an online
test that appears calibrated only because its own measurement was used to adjust
the test covariance.

Review conditional behavior by fault window and time since last observation,
not only aggregate coverage. Check covariance shape/directional projections as
well as scalar scale, because MPC margins depend on directions. Separate state
estimation calibration from physical tracking and future prediction calibration.

## Required review outputs and decisions

Deliver an evidence matrix with the fields above, short critical notes for the
closest papers, a metric/assumption checklist, a baseline selection and a
one-paragraph contribution statement. The review is complete when it supports
these decisions, not when every listed method has been implemented.

The fixed nominal-noise filter is a necessary reference, but comparing only with
an intentionally mismatched covariance may exaggerate the adaptation benefit.
Assess a fixed scale calibrated on separate development data and one feasible
standard adaptive estimator as baseline candidates. Record what each would
test and its implementation cost. Select only the necessary comparators before
freezing evaluation; do not start another collection of controller reconstructions.

A candidate contribution question is: **How do lightweight covariance adaptation
methods compare in posterior coverage, uncertainty size, outage recovery and
downstream manipulation under a matched observation protocol?** Whether this
combination adds something beyond prior work is still to be established.
If the closest work already answers it, revise the question before spending
the evaluation budget. Any resulting baseline/protocol amendment must precede
fresh experiments. No new experiments are launched by this review scope.
