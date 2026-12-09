# Literature review: perception-aware manipulation under sensing uncertainty

Review date: **7 December 2026**. Scope: focused, non-systematic review for this repository. Primary author manuscripts, official proceedings, institutional repositories and publisher records were used. Full-text access means relevant sections were inspected, not that every theorem was independently checked. No claim of exhaustive coverage or established novelty is made.

This review relates the literature to the implemented prototype, rather than assuming the prototype reproduces any cited method. Links identify the version actually inspected. BibTeX keys appear in parentheses and match [references.bib](references.bib).

For a detailed source-by-source limitation audit and proposed experiments, see
[LITERATURE_GAP_ANALYSIS.md](LITERATURE_GAP_ANALYSIS.md).

## Main assessment

**Joint motion and uncertainty planning is already established.** The most relevant mathematical comparator is Messerer et al.; Patil et al. is particularly relevant to manipulation with limited visibility; Donley and Moore address command-conditioned estimation error under intermittent corrections. These similarities are our assessment of the retrieved methods, not rankings asserted by their authors.

This review positions the project as an independent study of perception-aware manipulation under sensing uncertainty. Baselines are selected by the mechanisms they test.

## Comparison matrix

| Work | Verified focus | Connection to this project | Retrieved evidence |
|---|---|---|---|
| [Dual-view estimation (2025)](https://arxiv.org/abs/2510.05536) | Adaptive Lie-group fusion | Our estimator is simpler | Author preprint |
| [Platt et al. (2010)](https://www.roboticsproceedings.org/rss06/p37.html) | Belief-space planning | Foundational prior art | Proceedings/manuscript |
| [Patil et al. (2014)](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf) | Sensing discontinuities | Occlusion-aware manipulation | Author manuscript |
| [PAMPC (2018)](https://arxiv.org/abs/1804.04811) | Motion and visibility | Perception objectives | Author manuscript |
| [PAC-MPC (2024)](https://www.merl.com/publications/TR2023-147) | Action-dependent sensing | Constraints and feasibility | Institutional full text |
| [Messerer et al. (2023)](https://arxiv.org/abs/2209.07973) | Output-feedback dual control | Closest covariance formulation | Author manuscript |
| [Filter-Aware MPC (2023)](https://arxiv.org/abs/2304.10246) | Predicted estimator error | Computational alternative | Author preprint |
| [Sinopoli et al. (2004)](https://web.eng.ucsd.edu/~massimo/Papers_files/Kalman.pdf) | Intermittent estimation | Dropout covariance foundation | Author-institution PDF |
| [Chaves et al. (2015)](https://robots.engin.umich.edu/publications/schaves-2015b.pdf) | Random acquisition | Risk over covariance | Author-lab PDF |
| [Yan et al. (2022 revision)](https://arxiv.org/abs/2009.11071) | Dropout-aware output feedback | Feasibility benchmark | Author preprint |
| [Larsen et al. (1998)](https://orbit.dtu.dk/en/publications/incorporation-of-time-delayed-measurements-in-a-discrete-time-kal/) | Delayed sensor fusion | Replay/augmentation prior art | Institutional publisher PDF |
| [Särkkä and Hartikainen (2013)](https://arxiv.org/abs/1302.0681) | Measurement-noise adaptation | Adaptive-estimation baseline | Author preprint |
| [Jankowski et al. (2024 preprint)](https://arxiv.org/abs/2404.02795) | Contact belief dynamics | Uncertain physical interaction | Author preprint |
| [Donley and Moore (2026)](https://arxiv.org/abs/2610.09207) | Planner-conditioned error | Predictable mean error | Author preprint |
| [Zhang and Ohtsuka (2023)](https://ietresearch.onlinelibrary.wiley.com/doi/10.1049/cth2.12456) | Nonlinear output-feedback MPC | Alternative solver design | Publisher full text |

## Annotated reading notes

### 1. Correlation-Aware Dual-View Pose and Velocity Estimation for Dynamic Robotic Manipulation

**Citation key:** `zarei2025dualview`. **Year/version:** 2025. [Primary source](https://arxiv.org/abs/2510.05536).

Uses adaptive Lie-group filters for eye-in-hand and eye-to-hand views, followed by correlation-aware pose/velocity fusion; reports moving-target experiments on an xArm with RealSense cameras.

**Use in our study:** Closest estimation architecture. Our central error-state filter, independent-camera noise model and synthetic sensing are materially simpler.

**Access/verification:** Author preprint; abstract and estimation formulation inspected.

### 2. Belief Space Planning Assuming Maximum Likelihood Observations

**Citation key:** `platt2010belief`. **Year/version:** 2010. [Primary source](https://www.roboticsproceedings.org/rss06/p37.html).

Constructs tractable belief dynamics using maximum-likelihood future observations and demonstrates information-gathering manipulation through replanning.

**Use in our study:** Foundational prior art: planning over future state uncertainty, rather than only the current estimate, is established.

**Access/verification:** Official proceedings and author manuscript; abstract/formulation inspected.

### 3. Gaussian Belief Space Planning with Discontinuities in Sensing Domains

**Citation key:** `patil2014sensing`. **Year/version:** 2014. [Primary source](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf).

Handles discontinuous sensing regions, including camera field of view and occlusion. Examples include a three-link arm reaching for an uncertain object with a fixed or movable camera.

**Use in our study:** Direct comparator for viewpoint and observability planning. Our smooth visibility gate does not itself reproduce occlusion handling or belief truncation.

**Access/verification:** Author-hosted full text; sensing method and manipulation examples inspected.

### 4. PAMPC: Perception-Aware Model Predictive Control for Quadrotors

**Citation key:** `falanga2018pampc`. **Year/version:** 2018. [Primary source](https://arxiv.org/abs/1804.04811).

Combines dynamic motion objectives with visibility and image-motion objectives in receding-horizon optimization, with onboard flight experiments.

**Use in our study:** Establishes motion–perception trade-offs. A visibility penalty should not be treated as equivalent to predicting calibrated closed-loop tracking covariance.

**Access/verification:** Author preprint/institutional manuscript; perception objective and abstract inspected.

### 5. Perception-Aware Model Predictive Control for Constrained Control in Unknown Environments

**Citation key:** `bonzanini2024pacmpc`. **Year/version:** 2024. [Primary source](https://www.merl.com/publications/TR2023-147).

Connects action-dependent sensing quality to environment uncertainty and chance-constrained MPC, with recursive-feasibility/stability conditions under stated assumptions.

**Use in our study:** Strong prior art for sensing-dependent constraints and feasibility. Its environment/system structure and assumptions must be checked before transferring guarantees to manipulation.

**Access/verification:** Author-institution full text; uncertainty propagation and feasibility sections inspected. Journal issue 2024; technical report/online record 2023.

### 6. A Dual-Control Effect Preserving Formulation for Nonlinear Output-Feedback Stochastic Model Predictive Control With Constraints

**Citation key:** `messerer2023dual`. **Year/version:** 2023. [Primary source](https://arxiv.org/abs/2209.07973).

Approximates output-feedback stochastic control while preserving the dual effect. Propagates physical-state deviations, estimation errors and their cross covariance; future information influences later control.

**Use in our study:** Closest mathematical comparator. Separating estimation/tracking covariance and coupling them through feedback are prior art, not standalone novelty.

**Access/verification:** Author-hosted accepted/published manuscript; augmented covariance equations (14)–(15) and optimization formulation inspected.

### 7. Filter-Aware Model-Predictive Control

**Citation key:** `kayalibay2023filter`. **Year/version:** 2023. [Primary source](https://arxiv.org/abs/2304.10246).

Uses predicted estimator error, called trackability, to constrain MPC. A learned approximation reduces planning cost; examples include visual navigation and a two-link arm with occluded regions.

**Use in our study:** Relevant alternative to expensive explicit covariance-bank optimization. Its predicted estimator-error objective differs from physical trajectory-tracking error.

**Access/verification:** Author preprint; trackability method, approximations and arm example inspected. Cite retrieved preprint, without assuming a journal venue.

### 8. Kalman Filtering With Intermittent Observations

**Citation key:** `sinopoli2004intermittent`. **Year/version:** 2004. [Primary source](https://web.eng.ucsd.edu/~massimo/Papers_files/Kalman.pdf).

Models observation arrival as random and studies conditions governing expected estimation-error covariance, including critical arrival-rate behavior.

**Use in our study:** Foundation for dropout-aware estimation. These linear-system results are not collision-safety guarantees for our nonlinear robot.

**Access/verification:** Author-institution full text; observation-arrival model and covariance result inspected.

### 9. Risk Aversion in Belief-space Planning under Measurement Acquisition Uncertainty

**Citation key:** `chaves2015acquisition`. **Year/version:** 2015. [Primary source](https://robots.engin.umich.edu/publications/schaves-2015b.pdf).

Keeps measurement acquisition random, making predicted belief covariance random, and designs risk-averse planning objectives around that variability.

**Use in our study:** Our deterministic smooth visibility gate is not a calibrated acquisition probability and does not reproduce uncertainty over future covariance.

**Access/verification:** Author-lab full text; acquisition variables and risk formulation inspected.

### 10. Stochastic Output Feedback MPC with Intermittent Observations

**Citation key:** `yan2022intermittent`. **Year/version:** 2022. [Primary source](https://arxiv.org/abs/2009.11071).

For constrained linear systems, uses observation-dependent affine policies and Bernoulli sensor losses with known probability. Establishes recursive-feasibility and discounted-performance results under its assumptions.

**Use in our study:** A principled dropout-control baseline. Its discounted expectation constraint should not be relabeled as a per-step robot collision chance constraint.

**Access/verification:** Author preprint v3; affine policy, Bernoulli loss model and feasibility theorem inspected.

### 11. Incorporation of Time Delayed Measurements in a Discrete-time Kalman Filter

**Citation key:** `larsen1998delay`. **Year/version:** 1998. [Primary source](https://orbit.dtu.dk/en/publications/incorporation-of-time-delayed-measurements-in-a-discrete-time-kal/).

Examines delayed sensor fusion, including vision processing delay, and trade-offs among augmentation, recalculation and measurement extrapolation.

**Use in our study:** Delayed-measurement replay and state augmentation have longstanding prior art. Handling an old image in the filter is distinct from forecasting its future arrival inside MPC.

**Access/verification:** Institutional publisher PDF; delayed fusion, augmentation and recalculation discussion inspected.

### 12. Variational Bayesian Adaptation of Noise Covariances in Non-Linear Kalman Filtering

**Citation key:** `sarkka2013adaptive`. **Year/version:** 2013. [Primary source](https://arxiv.org/abs/1302.0681).

Estimates state and time-varying measurement-noise covariance with a variational Bayesian Gaussian-filter approximation. The displayed model assumes known process covariance.

**Use in our study:** A stronger adaptive-estimation comparator than heuristic scale matching. Do not describe this source, or our present filter, as unrestricted simultaneous identification of both Q and R.

**Access/verification:** Author preprint; state/noise model and adaptation scope inspected. A related MLSP paper has a different title.

### 13. Robust Pushing: Exploiting Quasi-static Belief Dynamics and Contact-informed Optimization

**Citation key:** `jankowski2024pushing`. **Year/version:** 2024. [Primary source](https://arxiv.org/abs/2404.02795).

Propagates configuration variance through quasi-static contact dynamics and constrains variance growth while optimizing pushing trajectories; also evaluates receding-horizon execution.

**Use in our study:** Shows why uncertain physical interaction must be represented. Our known welded grasp removes much of the partially observed object-state challenge.

**Access/verification:** Author preprint v2 inspected; author institution also lists an IJRR 2025 publication. Bibliography uses the retrieved preprint.

### 14. Belief-Space Planning with Planner-Conditioned Estimator Error under Intermittent Observations

**Citation key:** `donley2026conditioned`. **Year/version:** 2026. [Primary source](https://arxiv.org/abs/2610.09207).

Models planner-conditioned estimator-error means and covariances, including variability from intermittent corrections, and evaluates candidate commands using those predicted moments.

**Use in our study:** Especially close to the command-informed prediction direction suggested by our failures. A covariance-only novelty claim would miss this recent prior art.

**Access/verification:** Author preprint v1, 6 October 2026; error mean, moment propagation and command-blind example inspected. Peer review not established by the retrieved record.

### 15. Output-feedback Stochastic Model Predictive Control of Chance-constrained Nonlinear Systems

**Citation key:** `zhang2023output`. **Year/version:** 2023. [Primary source](https://ietresearch.onlinelibrary.wiley.com/doi/10.1049/cth2.12456).

Uses an EKF-based Gaussian information state and constrained approximate dynamic programming for nonlinear output-feedback MPC with chance constraints.

**Use in our study:** An alternative optimization formulation; relevant to whether a single-shooting SLSQP covariance bank is the best computational design.

**Access/verification:** Publisher open-access full text; Gaussian belief and constrained dynamic-programming formulation inspected.

## Synthesis for the paper

### Perception objectives and belief dynamics

Visibility-aware motion planning, Gaussian belief-space planning and action-dependent environment uncertainty should be introduced as related but distinct approaches. A camera may retain the target in view without producing accurate pose measurements. Likewise, reducing estimation covariance does not by itself establish reduced physical tracking error. The sources above provide the foundations for making these distinctions; our contribution must be positioned beyond simply adding a covariance term.

### Measurement noise, acquisition and delivery are separate uncertainties

Use three distinct models: measurement quality conditional on obtaining an image, whether a usable observation is obtained at all, and the time between capture and availability. Our current heuristic adaptation concerns measurement scale. Our visibility gate approximates sensing quality without a learned acquisition model. Timestamp replay addresses delayed filtering; the covariance bank addresses a truncated future delivery pipeline. Combining these modules is not, by itself, evidence of a new principle.

### Error mean matters alongside covariance

For estimator error e conditioned on planner information I, write m = E[e | I] and P = Cov[e | I]. With a fixed positive semidefinite weight W,

```math
E[e^T W e | I] = tr(W P) + m^T W m.
```

This identity shows why a covariance penalty alone can miss predictable error. P here is the planner-conditioned error covariance, which need not equal a filter’s internally reported covariance. The recent planner-conditioned-error paper is directly relevant, so command-informed prediction must be studied as a comparison or extension, not presented as an untouched idea. Our mean estimator still uses constant-velocity extrapolation.

## Candidate research question, not a novelty claim

**Can a computationally tractable manipulation controller jointly account for action-conditioned estimator error, camera capture/delivery timing and uncertain observation acquisition, while recovering feasible motion when observations degrade?**

This is a candidate integration and evaluation question. This review does not prove that the combination is absent from prior work. Before claiming novelty, inspect the closest methods and their references, and search specifically for delayed/age-aware belief MPC and uncertainty-aware recovery in manipulation.

Promising work packages for our implementation are:

1. **Make perception necessary.** Use an uncertain grasp transform, slip, or an independently uncertain target. Encoder-recoverable object pose under a known rigid weld is insufficient to demonstrate perception’s value.
2. **Compare mean-error models.** Separate a command-informed estimator from a planner that compensates a fixed estimator’s predictable error. For an independently moving target, robot commands affect camera observations rather than necessarily causing target motion.
3. **Complete delivery modeling.** Seed the prediction with observations already in flight, distinguish per-camera delays, and test jitter and stale-frame rejection. Our current forecast omits the initial in-flight queue.
4. **Model availability explicitly.** Compare assumed future visibility with stochastic acquisition/dropout models. Future simulator schedules must remain hidden from the policy.
5. **Address feasibility and computation.** Evaluate observation holds, replanning and controlled recovery under actual servo/contact dynamics. A hold is not a certified safe stop. Preserve collision and optimizer-failure outcomes in reporting.

## Baselines and evidence needed

| Baseline / ablation | What it isolates |
|---|---|
| Nominal visual MPC with the same estimator | Benefit of uncertainty-aware control |
| Frozen versus candidate-dependent covariance, matched model and weights | Benefit of within-solve covariance coupling |
| Timestamp replay with fresh versus delayed future covariance | Benefit of delivery-aware forecasting |
| Constant-velocity versus command-informed mean/error prediction | Benefit of reducing predictable error |
| Assumed availability versus stochastic acquisition modeling | Benefit of modeling missing future measurements |
| Hold-only versus a specified recovery policy | Feasibility and task-completion effects |

Use matched disturbances, held-out seeds and predeclared operating conditions. Report collision-free task completion, placement/tracking error, filter consistency, horizon prediction calibration, optimizer failures, timing and recovery duration. Evaluate timing with physics/control scheduling that reflects computation delay; paused offline simulation cannot establish real-time safety.

## What our existing results currently support

The existing [joint pilot](JOINT_MPC_RESULTS.md) establishes active action–covariance coupling in the chosen surrogate, with no demonstrated placement improvement. The [pause pilot](DROPOUT_PAUSE_RESULTS.md) supports a limited benefit of pausing in its tested development trials. The [delay-aware covariance pilot](DELAY_COVARIANCE_RESULTS.md) still had collisions in every episode; failed optimizer updates improved for delay alone and worsened for combined stress. Those are implementation findings, not comparative evidence against any literature method.

## Suggested reading order

1. Messerer et al. for coupled output-feedback covariance and the dual effect.
2. Patil et al. for manipulation with visibility discontinuities.
3. Donley and Moore for predictable error beyond zero-mean covariance.
4. Bonzanini et al. and Yan et al. for sensing-aware constraints and feasibility assumptions.
5. Larsen et al. for delayed fusion; Zarei et al. for dual-view estimation.
6. Select reproducible baselines from these methods before drafting comparative contribution claims.

## Search notes and exclusions

Search themes for this review include belief-space manipulation; perception-aware chance-constrained MPC; nonlinear output-feedback dual control; intermittent observations; delayed-measurement Kalman filtering; and adaptive covariance estimation. Reference dates were taken from primary records rather than search-engine crawl dates. Preprints are identified explicitly; journal metadata is not inferred from an arXiv upload alone.

No external PDFs were copied into the repository. Primary links and bibliographic metadata are provided instead. Unavailable publisher pages and secondary index summaries were not used to infer unverified technical details. Titles and versions were checked against primary records.

## Reproduction update

The [external benchmark plan](EXTERNAL_BENCHMARKS.md) separates original task
reproduction from transferring our mechanisms. The Messerer source benchmark is
now implemented with pinned author code. Filter-Aware MPC is also confirmed as
a published L4DC 2023 paper in [PMLR 211:1441–1454](https://proceedings.mlr.press/v211/kayalibay23a.html);
the earlier notes inspected its preprint. That venue confirmation supersedes the
earlier uncertainty about publication status, without changing the method audit.
