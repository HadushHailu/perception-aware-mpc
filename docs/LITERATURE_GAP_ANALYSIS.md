# Limitations of 15 related works and an evidence-based research plan

Review date: **7 December 2026**. This is a focused technical assessment of the sources in [references.bib](references.bib). The aim is to identify a defensible research question, not to manufacture a weakness in every paper or claim that our code already fixes it. Primary-source findings are paraphrased; code comparisons and proposed extensions are our analysis.

## Assessment rules

Implementation update: the first position-only hidden-grasp and motion-prediction
diagnostic is now implemented. Its [results](GRASP_PREDICTION_RESULTS.md) show
lower mean error but poor future covariance coverage. The controller comparisons
below still describe the existing MPC; this diagnostic has not changed MPC or
established better placement outcomes.

- **D — author discussion:** an explicitly stated limitation, experimental qualification or future-work item.
- **A — assumption:** a condition of the model, approximation or theorem. It is not an experimentally demonstrated failure.
- **S — scope:** a problem the retrieved method was not designed/evaluated to solve. This is not proof of an unsolved field-wide problem.
- **Implemented** means a mechanism exists and may have numerical checks. **Demonstrated** requires an experiment supporting the stated benefit. Neither word means novelty or general safety.

**Current conclusion:** our project has useful infrastructure and several tested mechanisms, but has not shown that it overcomes the limitations of these 15 methods. Some papers already address uncertainty more completely or offer stronger theoretical/hardware evidence than our implementation.

## Paper-by-paper audit

### 1. Dual-view pose/velocity estimation — Zarei et al. (2025)

**Reference:** `zarei2025dualview`. [Primary text](https://arxiv.org/pdf/2510.05536). **Evidence:** D + A. **Location:** Section IV, Scenario II and adaptation-factor study; Section V, Conclusions.

**Verified boundary or limitation.** The authors report degraded fusion when sparse measurements and non-Gaussian errors make local filters inconsistent. Adaptation factors need tuning; the setup uses fiducial markers and known grasp references. They identify non-Gaussian/data-driven estimation as future work.

**What our code currently does.** We use an adaptive error-state filter with synthetic poses. Its measurement scales change online and its SO(3) state avoids Euler wrapping, but it is not their decentralized Lie-group fusion and assumes independent camera errors.

**Assessment.** Not solved; our estimator and sensing are less complete.

**Evidence available.** The passive pilot improved uncertainty coverage under injected Gaussian noise. It did not test correlated camera failures, marker-free perception, or reproduce this fusion method.

**Test needed before claiming progress.** Test shared calibration error, correlated views, pose outliers and calibration drift. Compare centralized filtering and correlation-aware fusion under identical measurements; report consistency as well as RMSE.

### 2. Maximum-likelihood belief planning — Platt et al. (2010)

**Reference:** `platt2010belief`. [Primary text](https://people.csail.mit.edu/rplatt/papers/bp_rss10_4.pdf). **Evidence:** A. **Location:** Abstract; nominal belief dynamics; Section V convergence conditions.

**Verified boundary or limitation.** Nominal planning assumes maximum-likelihood future observations. Its convergence result has restrictive conditions, including deterministic underlying process dynamics in the stated lemma. These are conditions of that result, not a claim that every possible application must be deterministic.

**What our code currently does.** We propagate process and measurement uncertainty and react to actual missing frames. However, our future camera information remains deterministic conditional on a candidate path and learned scales. We do not branch over future innovations or acquisition outcomes.

**Assessment.** Partial mechanism; the approximation to future information remains.

**Evidence available.** Numerical covariance recursion checks pass. They do not establish a stronger belief-planning guarantee or a better policy than this paper.

**Test needed before claiming progress.** Compare deterministic-information forecasts with sampled observation/acquisition forecasts. Separate prediction error due to model mismatch from error due to the observation approximation.

### 3. Sensing discontinuities — Patil et al. (2014)

**Reference:** `patil2014sensing`. [Primary text](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf). **Evidence:** D + A. **Location:** Section VI performance table; Section VII, Conclusion and Future Work.

**Verified boundary or limitation.** The authors explicitly leave probabilistic collision avoidance and more general representations for multimodal beliefs to future work. Their method finds local solutions and reports nontrivial initial optimization times. It already handles field-of-view discontinuities and occlusion.

**What our code currently does.** Our joint controller combines smooth visibility with Gaussian clearance margins. However, the sensing simulator lacks rendered occlusion, the belief is unimodal, and collision checking in MPC uses limited geometric proxies.

**Assessment.** Partially implemented; the important perception and safety gaps remain.

**Evidence available.** Joint/frozen pilots succeeded under their tested conditions, but delayed-camera studies collided. We have not validated collision probability or multimodal estimation.

**Test needed before claiming progress.** Introduce actual occlusion and ambiguous object poses; compare visibility smoothing, explicit sensing-region handling and collision-risk calibration. Adding a smooth gate alone is not a new contribution.

### 4. PAMPC — Falanga et al. (2018)

**Reference:** `falanga2018pampc`. [Primary text](https://arxiv.org/pdf/1804.04811). **Evidence:** S. **Location:** Perception objective formulation; Section VII conclusion.

**Verified boundary or limitation.** The retrieved formulation optimizes visibility and image velocity through perception costs. It does not turn those proxies into a calibrated manipulation tracking-error distribution. The authors explicitly choose perception costs rather than hard perception constraints and demonstrate real-time onboard flight.

**What our code currently does.** Our future tracking covariance enters clearance constraints and perception costs. This targets a different quantity, but relies on assumed Gaussian noise and approximate geometry-dependent information.

**Assessment.** A different modeling emphasis is implemented; accuracy and runtime advantages are unproven.

**Evidence available.** Our joint modes miss their update budgets. The flight paper has stronger hardware/runtime evidence; neither task nor hardware is matched for a timing comparison.

**Test needed before claiming progress.** Use matched robot tasks to compare visibility-only costs against calibrated estimator/tracking-risk objectives. Retain actual image quality and deadline measurements.

### 5. Perception-aware chance-constrained MPC — Bonzanini et al. (2024)

**Reference:** `bonzanini2024pacmpc`. [Primary text](https://www.merl.com/publications/docs/TR2023-147.pdf). **Evidence:** A. **Location:** Section 2, Remark 1 and system/environment models; Sections 4–5.

**Verified boundary or limitation.** The core system is deterministic and known; uncertainty is attached to the perceived environment. Feasibility and stability results require specific terminal and uncertainty-model conditions. The constructive design is developed for linear dynamics.

**What our code currently does.** Our model includes tracking and estimation uncertainty during nonlinear-kinematic manipulation, while MuJoCo supplies a dynamic plant. But a dynamic simulator does not make our predictor a full stochastic robot-dynamics model. We have no corresponding terminal-set proof.

**Assessment.** Different scope; the theoretical gap is not solved.

**Evidence available.** All eight latest latency episodes failed physical success. Larger covariance margins can accompany infeasible optimizations, so constraint tightening alone is not a recovery design.

**Test needed before claiming progress.** Characterize a feasible operating region and an admissible terminal/recovery policy. Test forecast mismatch explicitly before proposing any transferable feasibility guarantee.

### 6. Dual-effect output-feedback MPC — Messerer et al. (2023)

**Reference:** `messerer2023dual`. [Primary text](https://publications.syscop.de/Messerer2023.pdf). **Evidence:** D + A. **Location:** Section III.C simplification discussion; equations (14)–(15); illustrative example.

**Verified boundary or limitation.** The authors restrict policies to a structured affine feedback family and linearize uncertainty dynamics. They explicitly warn that neglecting curvature is less accurate for more nonlinear dynamics and larger variance. Their covariance already separates physical deviations, estimator error and cross covariance.

**What our code currently does.** We differentiate a similar coupled covariance mechanism through candidate motion and camera quality. Our horizon model is position-only and uses a fixed feedback gain, whereas their formulation includes feedback gains as optimization variables.

**Assessment.** We share the approximation and use a more restricted feedback model.

**Evidence available.** Our analytical gradients and Monte Carlo covariance checks validate the implemented surrogate. They do not validate it against the full robot, and joint motion has not improved placement accuracy in the matched pilot.

**Test needed before claiming progress.** Validate predicted tracking covariance against closed-loop physical errors at increasing uncertainty and acceleration. Only then compare fixed versus optimized feedback gains or higher-order/non-Gaussian propagation.

### 7. Filter-Aware MPC — Kayalıbay et al. (2023)

**Reference:** `kayalibay2023filter`. [Primary text](https://arxiv.org/html/2304.10246v1). **Evidence:** D + A. **Location:** Section 4 approximation; Section 6 Limitations; Appendix B.

**Verified boundary or limitation.** The authors choose trackability thresholds manually and require sufficiently accurate rollout models. Their practical approximation evaluates future error as if initialized with a perfect state estimate, removing dependence on the actual estimator carry.

**What our code currently does.** Our forecast starts from the current position covariance and learned measurement scales, so it retains some current history information. It still discards much of the full pose/velocity estimator state and uses hand-specified geometry/process models.

**Assessment.** Partial response to history dependence; no demonstrated resolution of calibration or model mismatch.

**Evidence available.** Explicit covariance propagation is computationally expensive in our implementation. We have not compared it against learned trackability or evaluated transfer to unseen sensor regimes.

**Test needed before claiming progress.** Compare a learned state-only risk proxy, a proxy conditioned on uncertainty/observation age, and explicit propagation. Match training data, current belief and compute budget.

### 8. Intermittent Kalman filtering — Sinopoli et al. (2004)

**Reference:** `sinopoli2004intermittent`. [Primary text](https://web.eng.ucsd.edu/~massimo/Papers_files/Kalman.pdf). **Evidence:** D + A. **Location:** Linear-Gaussian model; independent Bernoulli discussion and extensions near the conclusion.

**Verified boundary or limitation.** The authors identify independent Bernoulli arrival as a simplifying assumption and discuss temporal/spatial correlation and state-dependent observation events as extensions. The result concerns estimation-covariance behavior for a linear system, not obstacle avoidance.

**What our code currently does.** Our evaluator can impose burst outages and field-of-view loss, and the controller pauses on missing observations. However, its forecast has no identified burst-duration or state-dependent acquisition distribution.

**Assessment.** Broader injected scenarios; the theoretical/modeling limitation remains.

**Evidence available.** Three development trials benefited from pause behavior. This is not a new expected-covariance bound or evidence of robust handling of arbitrary burst patterns.

**Test needed before claiming progress.** Compare independent losses, correlated burst losses and geometry-dependent loss at matched average availability; evaluate reacquisition and forecast calibration separately.

### 9. Risk under acquisition uncertainty — Chaves et al. (2015)

**Reference:** `chaves2015acquisition`. [Primary text](https://robots.engin.umich.edu/publications/schaves-2015b.pdf). **Evidence:** A + S. **Location:** Belief-inference/acquisition model; risk objective; simulation evaluation and conclusion.

**Verified boundary or limitation.** The paper uses Gaussian belief inference and a modeled acquisition process, with mobile-robot simulation examples. It explicitly retains randomness in covariance caused by missing observations. A deterministic expected-information trajectory does not reproduce that capability.

**What our code currently does.** Our smooth visibility weights produce deterministic information for a candidate. They are not learned availability probabilities, and we do not propagate a distribution over possible covariance outcomes.

**Assessment.** Not solved; the paper models acquisition risk more explicitly than we do.

**Evidence available.** Our dropout generator is hidden correctly, but injecting dropout is not the same as predicting acquisition uncertainty. Our current controller cannot claim this risk-aware planning mechanism.

**Test needed before claiming progress.** Calibrate observation-acceptance probability from causal sensor features, then compare mean-information planning with a small scenario or burst-aware risk model. Test probability calibration out of sample.

### 10. Output-feedback MPC with losses — Yan et al. (2022 revision)

**Reference:** `yan2022intermittent`. [Primary text](https://arxiv.org/html/2009.11071v3). **Evidence:** A. **Location:** Section 2 system assumptions; Sections 6–8 feasibility, stability and arrival-probability mismatch.

**Verified boundary or limitation.** The base problem has linear dynamics, i.i.d. disturbances/losses and a specified Bernoulli arrival probability. Its constraint is a discounted expectation of output energy, not a per-step collision event. It also analyzes arrival-probability mismatch; it should not be described as ignoring that issue.

**What our code currently does.** We simulate nonlinear robot dynamics and tighten geometric clearances, but retain a linear position uncertainty model and have neither the same policy class nor the same constraint definition.

**Assessment.** Different constraints and system scope; no stronger guarantee established.

**Evidence available.** Our hold policy and Gaussian margins have no recursive-feasibility result. Failed optimizations and collisions are still observed with delay.

**Test needed before claiming progress.** Adapt a clearly defined loss-aware output-feedback baseline to a common reduced robot task. Report geometric collision risk separately from any discounted quadratic constraint.

### 11. Delayed-measurement filtering — Larsen et al. (1998)

**Reference:** `larsen1998delay`. [Primary text](https://backend.orbit.dtu.dk/ws/files/4363506/Larsen.pdf). **Evidence:** D + S. **Location:** Introduction and delayed-measurement methods, including augmentation and recalculation.

**Verified boundary or limitation.** The paper discusses the cost/optimality trade-off for incorporating delayed data, including other updates during the delay. State augmentation grows with delay, and recalculation can be expensive. Its focus is estimation, not a manipulation MPC recovery policy.

**What our code currently does.** Our bounded replay includes adaptive-filter history; future covariance banks captured errors until delivery. But captures are synchronized, the simulator has constant shared delay, and the forecast omits observations already in flight at horizon start.

**Assessment.** Delay handling implemented in a restricted model; latency robustness failed.

**Evidence available.** Replay equivalence and delayed covariance Monte Carlo checks pass. Both replay and fresh-update treatments failed the previous latency pilot; delayed future covariance still failed all latest physical episodes.

**Test needed before claiming progress.** Add initial in-flight information, different camera delays, jitter and asynchronous timestamps. Verify current and forecast moments against a timestamp-consistent reference before re-evaluating control.

### 12. Noise adaptation — Särkkä and Hartikainen (2013)

**Reference:** `sarkka2013adaptive`. [Primary text](https://arxiv.org/pdf/1302.0681). **Evidence:** D + A. **Location:** Model (1), variational factorization and Section 4 Conclusion and Discussion.

**Verified boundary or limitation.** The displayed model treats process covariance as known and estimates time-varying measurement covariance under a Gaussian/variational approximation. The authors explicitly identify process-covariance estimation and full smoothing as nontrivial extensions.

**What our code currently does.** We adapt translational/rotational measurement scale factors, optionally shaped by camera geometry. Actual filter Q remains fixed; the joint predictor uses an assumed speed-dependent process law. It is not online identification of that law.

**Assessment.** Limited measurement-scale adaptation; process identification remains unresolved.

**Evidence available.** The passive Gaussian-noise pilot improved nominal uncertainty coverage from 6.2% to 92.4%, with little RMSE change. It did not establish full covariance learning or resistance to non-Gaussian outliers.

**Test needed before claiming progress.** Compare heuristic scale adaptation with a structured covariance estimator. Separate Q and R changes experimentally and check identifiability; use held-out calibration and prediction tests.

### 13. Robust pushing — Jankowski et al. (2024 preprint)

**Reference:** `jankowski2024pushing`. [Primary text](https://arxiv.org/html/2404.02795v2). **Evidence:** D + A. **Location:** Section 4.1 quasi-static/high-stiffness assumptions; Section 8 Discussion.

**Verified boundary or limitation.** The authors simplify slow contact to object-only dynamics using high robot stiffness. They state that enclosing grasps and robot–environment contacts can break this assumption, and limit experiments to planar pushing. Unanticipated perturbations still require feedback.

**What our code currently does.** Our transport task uses an ideal known weld until release. It has more robot degrees of freedom, but does not model uncertain grasp formation, slip or contact belief dynamics.

**Assessment.** Not solved; our physical interaction is substantially more idealized.

**Evidence available.** A full MuJoCo plant does not remove the ideal-grasp assumption or supply a valid contact-uncertainty model. Existing successes cannot demonstrate contact robustness.

**Test needed before claiming progress.** Introduce a controller-unknown grasp transform first, then controlled slip/contact variability. Keep object truth evaluator-only and measure whether cameras are necessary to reach the placement tolerance.

### 14. Planner-conditioned estimator error — Donley and Moore (2026 preprint)

**Reference:** `donley2026conditioned`. [Primary text](https://arxiv.org/pdf/2610.09207). **Evidence:** D. **Location:** Section VI/VII prediction qualification and evaluation; Section VIII future work.

**Verified boundary or limitation.** The authors report prediction gains that vary by regime and horizon, including deterioration in some regimes. Their 16 paired simulation groups are too small to establish a capture-probability difference. They propose adaptive/regime-conditioned models and better long-horizon calibration.

**What our code currently does.** We have not implemented planner-conditioned estimator-error means. World-frame mean prediction remains constant velocity; covariance growth cannot represent a predictable mean offset by itself.

**Assessment.** Not implemented; the paper is ahead of our current model here.

**Evidence available.** Our delay failures motivate testing predictable error, but do not prove it caused the collisions. Such a causal attribution needs matched mean-model ablations.

**Test needed before claiming progress.** Identify and validate command/age-conditioned error means and residual covariance on held-out motion regimes. Compare covariance-only, bias compensation and a command-informed estimator without conflating them.

### 15. Nonlinear output-feedback MPC — Zhang and Ohtsuka (2023)

**Reference:** `zhang2023output`. [Primary text](https://ietresearch.onlinelibrary.wiley.com/doi/10.1049/cth2.12456). **Evidence:** D + A. **Location:** Sections 3–4 Gaussian belief and chance-constraint approximation; Section 4.1 feasibility discussion.

**Verified boundary or limitation.** The authors approximate nonlinear conditional distributions as Gaussian and linearize chance constraints. They explicitly leave dedicated formulations guaranteeing feasibility outside the study scope. Their local solver convergence result is not a global robot-safety guarantee.

**What our code currently does.** Our formulation uses a different single-shooting optimizer, Gaussian spectral margins and a position surrogate. Its hold-on-solver-failure behavior does not restore feasible predictive control in general.

**Assessment.** Shared approximation; feasibility and runtime are unresolved.

**Evidence available.** The delay-aware pilot still collided in all eight episodes; two joint delay smoke solves averaged about two seconds each. No matched algorithm/hardware speed comparison was performed.

**Test needed before claiming progress.** Benchmark alternative structured solvers and feasible recovery on the same model and constraints. Evaluate deadline misses in the physical scheduling loop, not only offline solve timings.

## What we can claim now

| Capability | Current evidence | Permissible claim |
|---|---|---|
| Adaptive measurement scale | Passive matched-observation diagnostic; better coverage, small accuracy change | Limited calibration benefit under that injected-noise setting |
| Observation-loss pause | Strict success 0/3 to 3/3 on three development seeds; duration 14.0 to 15.4 s | Improvement over our own unpaused baseline in that pilot |
| Candidate-dependent covariance | Correct analytical derivatives, covariance recursion/Monte Carlo checks and changed commands | Mechanism verified within the chosen surrogate |
| Joint versus frozen optimization | Six paired-mode episodes succeeded; joint placement error was slightly worse in every pair | No task-performance advantage demonstrated |
| Timestamped replay | Agreement with chronological filtering under tested synchronized captures | Correct handling of the tested delayed-estimator model |
| Delayed future covariance | Correct delivery/feedback timing; Monte Carlo and sensitivity checks | A verified truncated future-pipeline mechanism |
| Robust manipulation under 300 ms latency | Latest eight comparison episodes all collided | Not achieved |
| Real-time delayed joint control | Two integration-smoke solves averaged about 2006 ms | Not achieved at the 100 ms target period |
| Novelty relative to the 15 papers | No faithful method-to-method benchmarks or exhaustive gap search | Not established |

The pause trial counts are small, reused development cases and include a deliberate time cost. They are not an estimated population safety rate. The joint six-episode comparison and the eight-episode delayed-covariance comparison use different controller variants; their outcomes must not be pooled as one controller’s success rate.

Evidence: [estimator diagnostic](UNCERTAINTY_RESULTS.md), [pause comparison](DROPOUT_PAUSE_RESULTS.md), [joint comparison](JOINT_MPC_RESULTS.md), [timestamp delay](CAMERA_DELAY_RESULTS.md), [delayed covariance](DELAY_COVARIANCE_RESULTS.md). Forty-four software checks passed after repository organization; those checks are not 44 successful robot trials.

## The research direction worth testing

**Action- and observation-age-aware prediction for manipulation with an uncertain grasp, integrated with feasible recovery and a bounded compute budget.**

This is a candidate research direction, not a claim that its combination is absent from all prior work. It is motivated by the gap between the machinery we implemented and our unsuccessful delayed-camera behavior. Diagnose that gap before adding more optimizer terms.

A useful controlled starting model is

```math
p_o(k) = p_g(q_k) + R_g(q_k) r_k,
```

where q is observed robot configuration, p_g and R_g are gripper kinematics, and r is an unknown object-to-gripper displacement, possibly evolving with small slip. The controller receives a prior over r, not the realized reset value. A camera observation belongs to its capture-time configuration. Known robot motion then informs object-motion prediction without revealing the hidden grasp or future measurements. This initial position model does not solve full contact dynamics or uncertain object orientation.

For an independently moving target, use an independent target-motion model instead: robot commands affect viewpoint and measurement quality, not necessarily target motion. Do not impose grasped-object kinematics on a free target.

## Recommended sequence and decision criteria

### 1. Establish a genuinely partially observed task

Add a hidden grasp displacement before adding slip or visual ambiguity. Keep identical reset priors for all policies. Demonstrate that an encoder-only policy cannot meet the selected placement accuracy reliably under this uncertainty, while an on-time visual reference can. Choose task/tolerances before final evaluation and do not tune them to a desired success table.

**Deliverable:** a frozen task specification and observability check. This addresses an experimental weakness in our project, not a limitation that we have discovered in all 15 papers.

### 2. Test the predictor before closing the MPC loop

Compare world-frame constant velocity, command-informed kinematic prediction, and compensation for a fixed estimator’s predicted error. Use the same recorded inputs and camera deliveries to isolate prediction. Train or fit only on designated data; evaluate on unseen accelerations, view changes and sensor regimes.

**Deliverable:** horizon-, observation-age- and motion-conditioned mean error, mean squared error and predictive coverage. A pooled RMSE improvement is insufficient if the model degrades in the near-obstacle regime. Verify the proposed mean model helps before moving it into control.

### 3. Make the delivered-information forecast internally consistent

Seed the forecast with observations already in flight, using capture times and the information actually available to the policy. Retain appropriate cross covariance, avoid counting an image twice, and distinguish captured, delivered and incorporated observations. An exactly known capture queue is legitimate only if the real sensor interface exposes it; otherwise forecast a queue distribution from available timestamps.

**Deliverable:** prediction agreement with a chronological reference and empirical error moments for zero delay, unequal camera delays, jitter, burst loss and out-of-order arrivals. Future acquisition and disturbance realizations remain hidden. A larger covariance is not automatically better; check calibration.

### 4. Add and evaluate a specified recovery policy

Use calibrated current and predicted uncertainty to decide whether to progress, hold, or execute a reachable recovery maneuver. Account for deceleration, obstacle geometry, table contact, grasp state and release conditions. If no admissible recovery exists, report unsuccessful termination. Do not relabel every optimizer hold as safe behavior.

**Deliverable:** a matched comparison of continuation, the existing pause policy, and the proposed recovery policy, reporting collisions, actual task completion, failure reason and elapsed time. Any formal safety result must state its model/noise/feasibility assumptions separately from this empirical test.

### 5. Optimize the validated model within a realistic time budget

Compare frozen and candidate-dependent covariance only after the predictor passes its independent checks. Profile and reduce the covariance bank and sensitivities, or assess structured optimization/learned approximations. Keep a fallback for missed deadlines. Do not equate nonlinear forward kinematics with full robot-dynamics prediction.

**Deliverable:** both offline solution quality and a scheduled closed-loop test where computation time affects action availability. Report typical and tail latency, missed deadlines, stale commands and recovery behavior. Compare on the same hardware/model, without transferring timing claims from unrelated papers.

### 6. Run the final comparative study

Use a small set of strong baselines rather than implementing all 15 papers. Prioritize a matched output-feedback covariance formulation inspired by Messerer et al., visibility-aware planning informed by Patil et al., and a command/error-conditioned predictor motivated by Donley and Moore. Adaptations to a common robot task must be described; they are not automatically faithful reproductions.

Freeze development settings before held-out evaluation. Include uncertainty-free and on-time controls, then noise-only, dropout-only, delay-only and combined conditions, with matched disturbance seeds and severity sweeps. Choose sample size for the effect being tested; report uncertainty on collision-free completion and retain every numerical/physical failure.

**Deliverable:** an ablation table that attributes gains to individual mechanisms. If accurate forecasts do not improve control, investigate feasibility, objective weights and task geometry using development data; do not claim success from lower covariance or final error alone.

## Claims to avoid and claims to pursue

| Avoid | Pursue only after supporting evidence |
|---|---|
| “We introduce joint motion and uncertainty optimization.” | State the precise new model, approximation, computational method or validated operating regime. |
| “The controller is robust to camera failures.” | Report the tested loss/delay/noise distributions, task-success uncertainty and limits. |
| “We solved limitations of prior work.” | Name a verified assumption/boundary, show the extension, and provide a matched experiment or proof. |
| “The risk budget guarantees collision safety.” | Verify calibration, geometric coverage and the assumptions of any bound. |
| “A dynamic simulator validates a dynamics-aware MPC.” | Describe the predictor separately from the plant and quantify mismatch. |
| “More conservative covariance is safer.” | Measure calibrated prediction and collision-free feasible behavior under equal task conditions. |

**Recommended next implementation:** the hidden-grasp task and command-informed estimator/predictor comparison. They make the problem meaningful and test the suspected mean-prediction deficiency before further enlarging joint covariance optimization.
