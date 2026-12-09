# Paper study plan and implementation checklist

**Working title:** A Comparative Evaluation of Gaussian Chance-Constrained and Belief-Space Model Predictive Control for Robotic Manipulation under Sensing Uncertainty

**Prepared:** 8 December 2026. **Status:** proposed protocol, not an executed or frozen confirmatory study. Numerical ranges, trial counts and decision margins below are starting proposals. Select them using development data, then freeze them before new evaluation outcomes. No large experiment batch or video recording was started by creating this plan.

**Independent-comparison correction:** the [source/fidelity audit](INDEPENDENT_COMPARATOR_AUDIT.md)
now governs external method selection. V1's case schedule is preserved but needs
revision before execution; a published fixed-arm belief-space MPC baseline is
not admitted, and the external Gaussian-MPC role remains unfilled. Internal
Gaussian/joint variants alone do not support a literature-wide comparison.

**Bounded version-1 study:** [the complete fixed-base protocol](FIXED_BASE_STUDY_V1.md)
and [machine-readable configuration](../configs/fixed_base_study_v1.json) now
supersede this document's provisional method/task matrix, episode counts and
optional experiments for the next study. Version 1 has 800 evaluation episodes
and at most 32 development episodes. This broader document remains a research
backlog; its extra sweeps and comparator proposals are not automatic run stages.

**Current ordering:** fixed-base manipulation first, using methods with original
fixed-base arm experiments; mobile robots later, as a separate study. The
[platform comparison plan](FIXED_BASE_COMPARISON_PLAN.md) sets CC-VPSTO's Franka
experiment as the first candidate for reproduction and matched transfer, pending
artifact/task admission. Messerer's original mobile benchmark moves to Phase II;
its existing Franka adaptation remains supplementary cross-domain evidence.

## 1. Research question and contribution

Determine when a computationally inexpensive Gaussian chance-constrained NMPC achieves adequate manipulation performance, and when planning motion, future observations and feedback jointly provides an advantage worth its cost. Do not design experiments to prove the joint method unnecessary.

The intended contribution is a reproducible comparison and operating-region map: sensing severity, geometric clearance, opportunity to gather information, covariance calibration and computation budget. A scene that differs from earlier papers is not by itself a methodological novelty claim.

Working hypotheses, all allowed to be rejected:

- H1: On well-observed, prescribed transport paths, frozen-covariance Gaussian CC-NMPC achieves practically comparable success and placement with lower computation.
- H2: With actionable sensing choices and uncertain object location, joint planning can improve outcomes or information quality; delayed information can reduce that benefit.
- H3: Benefits change when actual computation delay is included instead of pausing physics during optimization.
- H4: Covariance calibration, pause/reacquisition behavior and process-model choice may explain apparent advantages attributed to planning complexity.

Existing evidence is development only: `joint_directional_validation_v3` reused one retired grasp/sensor pair, completed nominal and combined faults, and exceeded the 100 ms budget on all 180 active joint updates. Earlier failed versions remain in the archive. The older published-reference pilot had only two independent grasp draws. Neither establishes equivalence, general safety, or SOTA superiority.

## 2. Literature comparators and their roles

This is a focused primary-source shortlist checked on 8 December 2026, not an exhaustive ranking of current SOTA. Distinguish author reproduction, robot-task adaptation, conceptual inspiration and internal ablation.

| Priority | Work | Why include it | Implementation decision |
| --- | --- | --- | --- |
| Phase I first candidate | [CC-VPSTO, April 2026 revision](https://arxiv.org/abs/2402.01370v4) | Chance-constrained online trajectory optimization with a fixed-base Franka conveyor experiment | Audit artifacts/license and reconstruct the original arm task before a matched sensing extension. Its obstacle-motion uncertainty needs a common prediction interface; it is not the same as our current grasp uncertainty. |
| Phase I conditional second | [Filter-Aware MPC, 2023](https://proceedings.mlr.press/v211/kayalibay23a.html) | Learned trackability approximation; includes a fixed-base two-link arm as well as navigation | Recover original arm/filter/critic and training protocol. A Franka transfer is an adaptation; report training cost and held-out generalization. |
| Phase I optional recent candidate | [Enwerem, Baras and Belta, risk-constrained belief-space optimization, September 2026 revision](https://arxiv.org/abs/2604.03868v2) | CVaR/MPPI belief-space control for vision-guided MuJoCo stowing | Audit robot assets, formulation and implementation availability. Latent slot geometry and contact-rich stowing differ from our uncertain welded grasp; this is not automatically active future-measurement planning. |
| Historical arm reference | [Patil et al., sensing discontinuities](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf) | Includes a fixed-base three-link arm and mobile examples | Use the arm example for sensing-domain positioning or an optional validated comparison. A movable camera is not a mobile base. Retain continuation and no-measurement belief treatment. |
| Phase II mobile reference; Phase I supplementary transfer | [Messerer, Baumgaertner and Diehl, nonlinear output-feedback SMPC, 2023](https://arxiv.org/abs/2209.07973) | Joint future-information/feedback formulation; [author code](https://github.com/fmesserer/ofsmpc) is pinned | Original example is a nonholonomic mobile robot. Retain its reproduction for Phase II and the Franka adaptation as supplementary cross-domain evidence, with process/risk differences disclosed. |
| Related work | [Bonzanini et al., perception-aware constrained MPC](https://www.merl.com/publications/docs/TR2023-147.pdf) | Perception/chance-constraint coupling | Use for positioning; not an admitted fixed-base comparator. |

Minimum coherent fixed-base conference scope: one admitted reference with an original arm experiment plus controlled internal comparisons. A second arm comparator strengthens coverage if reproducible. The existing mobile-origin Franka transfer does not fill that primary slot. Do not port every paper and sacrifice fair evaluation. No claim that this exact combination is the first until a broader backward/forward citation review is complete.

## 3. Controllers and a fairness contract

Core operational comparison:

| ID | Controller | Purpose |
| --- | --- | --- |
| C0 | Deterministic NMPC, zero uncertainty tightening | Establish whether uncertainty treatment is useful at all |
| C1 | Gaussian NMPC with maximum-eigenvalue buffers | Isolate the value of directional rather than isotropic tightening |
| C2 | Frozen-covariance Gaussian CC-NMPC, existing `belief-grasp-directional` | Inexpensive main comparator; local Gaussian chance-constraint approximation |
| C3 | Joint motion-belief-feedback NMPC, existing regularized task-space policy | Main joint planner; 3x3 future gain matrices, not unrestricted joint-space feedback |
| R1 | Fixed-base-origin external reference, CC-VPSTO first candidate | Primary external subset after native-task and adaptation admission; not implemented yet |
| R2 | Filter-Aware MPC arm reference, conditional | Optional information-aware comparison after artifact/training admission |
| R-X | Existing Messerer OF-SMPC Franka adaptation | Supplementary cross-domain comparison; original mobile reference belongs to Phase II |

C0 must still receive the same current mean estimator, observation-pause wrapper and release interface. It is not an estimator-free controller. Specify current-state feedback and estimator use for every method.

Keep identical plant, observations, target, limits, current prior/filter, nominal mean cost, horizon, geometric proxies, fault schedule, release and fallback rules wherever the formulation permits. Randomize/balance method order. Use independent reproducible random streams for grasp, observations, faults and disturbances; draw noise at every scheduled capture, including hidden/dropout frames, to preserve paired draws. Different action paths can still change realized observations.

Freeze solver choices, regularization, warm starts, CPU/thread settings and development tuning budget. Report build/JIT time separately from steady operation and also provide total/amortized cost. Run timed trials sequentially without video encoding or competing solver jobs.

The existing C2 uses an empirical full-horizon covariance table, whereas C3 uses a Markov first-horizon approximation with candidate speed scaling. C2 also uses changing closest-box normals, while C3 uses supporting planes fixed within each solve; solver backends differ. Thus C2 versus C3 measures whole-controller performance, not a clean causal effect of joint optimization. Report these differences or add shared-model/geometry variants without rewriting historical baselines. State/input risk allocations and soft versus hard penalties are not automatically equivalent; equal numeric alpha does not imply equal episode collision risk.

## 4. Common simulation setup and task families

Start with the current Franka Panda, parallel gripper, wrist and overview camera, table, grasped object, configurable walls and placement region. Retain dynamic MuJoCo execution, 2 ms physics, 100 ms primary command period and the baseline six-node 0.6 s horizon. Log public model assumptions separately from evaluator-only truth.

These settings define our manipulation task family. A native literature-task
reconstruction first preserves its own plant, uncertainty and planning settings.
For CC-VPSTO, start with its fixed-base arm conveyor experiment, then freeze a
matched transfer/extension. Do not apply the passage grid below to that comparator
before validating its dynamic obstacle model and task interface. Native-task and
common-task outcomes are separate result groups.

The present grasp is a fixed unknown translational weld and the camera stream consists of synthetic pose detections. Rendered RGB/depth images do not make the controller image based. Keep this scope for a controlled first study; add actual rendered detection/occlusion and slip as distinct extensions, not unannounced changes.

| Task | Question | Proposed design and admission test |
| --- | --- | --- |
| T1: transport and placement | Is complex belief planning useful on the current ordinary task? | Existing 180 mm passage, fixed approach/transfer path and 10 mm placement tolerance; independent full-footprint passage scoring. |
| T2: constrained precision | Does the conclusion change near the feasibility boundary? | Develop an approximately 160 mm passage and 5 mm placement tolerance. Check reset, reachable configurations and oracle geometric feasibility before freezing. Do not assume it is feasible for every uncertainty draw. |
| T3: information-choice transport | Can belief planning exploit an actual sensing opportunity? | A short poorly observed route versus a longer observable route or an optional observation waypoint. Give all methods the same admissible route/action choices and objective. Allow viewpoint/speed changes rather than forcing an identical rigid trajectory. |

For T3, first demonstrate on retired development inputs that actions change predicted AND realized observation quality, the sensor model represents the declared sensing regions/occlusions, and information arrives early enough to affect later actions within the horizon. A fixed trajectory with no useful sensing choice cannot meaningfully test active information gathering. If multiple routes need a shared outer planner, implement it for every controller and disclose it. Do not provide the joint method a privileged route library or future fault schedule.

Evaluate every robot link, object, obstacle and table at physics rate; distinguish permitted grasp/support contact from forbidden environmental contact. The optimizer's object/hand proxies are not full-arm stochastic safety guarantees. Report link-specific failures even if only the object is chance constrained. Preserve the current passage ceiling to prevent bypassing the intended task.

Hardware is a separate strengthening phase if available: repeat representative nominal, delay, dropout and combined cases using real sensing, calibrate extrinsics/time synchronization, and report actual detection failures. Simulation renders must be called renders, not hardware photographs. Hardware is not a prerequisite for completing the first simulation comparison, but venue scope must reflect that evidence.

## 5. Sensing conditions, seeds and sample size

Core five conditions, paired across controllers:

1. Nominal sensing.
2. Known fixed 300 ms camera delay only.
3. Increased observation-noise standard deviation only, initially 4x over a declared interval.
4. Missing observations only, initially a 1.2 s burst.
5. The same delay, noise and dropout combined.

Keep nominal noise geometry dependent. Fault schedules are evaluator inputs, hidden from policies. Known delay is declared equally to capable estimators; misreported/variable latency is a separate mismatch experiment. Vary fault onset within preregistered task phases on fresh random seeds; also retain a small fixed-clock replication block of the earlier protocol. Do not select onset times after seeing failures.

Use separate disjoint development, calibration and evaluation seeds. Each paired trial has a fresh grasp and sensor/fault realization. Reusing a grasp over sensor replicates creates clustered data and does not multiply independent grasp draws. Common seeds across scenario cells induce dependencies that the analysis must retain.

Provisional budget, to be finalized after development runtime and precision calculations:

- Core: 4 controllers x 3 tasks x 5 conditions x 30 paired seeds = **1,800 episodes**.
- R1 external reference: provisionally 2 tasks x 3 conditions x 20 paired seed IDs = **120 additional episodes**, only if that matched task grid is admitted for the fixed-base reference. Native-task reproduction is separately budgeted; comparator admission may change this proposal before freezing.
- Mechanism ablations: 4 predeclared cells x first 20 core seeds x 3 additional matched variants = **240 additional episodes**; reuse matching C3 observations only as its already completed paired runs, not new independent samples.
- Selected one-factor stress sweeps and a possible recent external comparator are separately budgeted; do not run a giant full factorial.

Thirty pairs per cell is an initial precision budget, not a power guarantee or proof of equivalence. Use development-only discordance/variance estimates to choose sample sizes for declared practical margins. If confidence intervals cannot resolve the claim, report inconclusive results or use a preregistered fixed larger evaluation tier. Do not stop when significance appears.

Estimate cost before launching: C3 alone has 450 core episodes; 90 active solves x the observed 1.41–4.83 s range implies roughly **16–54 CPU-hours** for its active planning alone, if comparable across new tasks. Other controllers, longer horizons, compilation, calibration and retries add time. These are rough development-based estimates, not scheduling promises. First run a small instrumentation batch on retired seeds.

## 6. Matched mechanism ablations and stress tests

Implement these inside one shared Markov model, geometric representation, solver backend, current estimator, expected-cost form and risk settings. They are distinct from the operational empirical-table baseline C2.

| Ablation | Candidate-dependent uncertainty | Future observations | Feedback parameters |
| --- | --- | --- | --- |
| A0 | All uncertainty-derived forecasts/penalties and margins evaluated on one common warm start, then frozen during the solve | Off | Fixed G |
| A1 | On | Off | Same fixed G |
| A2 | On | On, delivered after known delay | Same fixed G |
| A3 | On | On, delivered after known delay | Optimized G; equivalent to C3 after matching all settings |

Specify exactly what is frozen: state/object/control covariance, uncertainty cost contribution and uncertainty backoffs, rather than claiming to freeze covariance while leaving its dependence hidden elsewhere. Obstacle planes are held fixed within each solve for every ablation. Fixed G means fixed task-space parameters; derived joint gains may still depend on geometry in A1/A2. Check gradients and flags before evaluation.

Additional limited sweeps, each chosen before evaluation:

- Delay 0/100/300/500 ms; dropout duration 0/300/600/1200 ms; noise std scale 1/2/4. Sweep one factor at a time first.
- Clearance versus sensing quality: measure actual geometric clearance relative to projected uncertainty, not only nominal gate width.
- Horizon sensitivity, e.g. 0.6/1.2 s on selected cells. When arrival delay approaches/exceeds the horizon, future-measurement benefit is structurally limited. Match horizons across methods in each block.
- One independent plant-model mismatch (servo response or grasp drift/slip), introduced after the core fixed-grasp study; update truth/evaluator correctly and keep the planner assumption explicit.
- One heavy-tail/outlier or correlated-camera extension to test Gaussian misspecification, after the nominal Gaussian analysis.
- Shared pause policy on/off and future-information scale sensitivity on selected retired-development inputs first. A pause ablation changes execution policy and is not part of the pure planner ablation.
- Regularization and solver-tolerance/iteration sensitivity with equal tuning budgets. Unrestricted 7x10 feedback optimization remains an optional numerical experiment until full-task validated.

## 7. Algorithmic performance versus execution-time performance

Report two separate regimes:

**Offline closed-loop evaluation:** physics pauses during each solve. This isolates planning behavior given unlimited elapsed computation, while retaining a compute-cost log. It cannot establish real-time execution.

**Deadline-aware evaluation:** physics continues at the declared command period. Use an asynchronous snapshot/worker interface with timestamped observations and plans, no unlimited solve queue, a common stale-plan acceptance rule, and the same previous-command hold/recovery rule. Overdue plans do not arrive retroactively. Log observation age, solution age, dropped plans, missed deadlines and time spent holding. Validate the scheduler against a deterministic injected-delay test before comparing controllers.

Start with 100 ms. A separately frozen 100/500/1000/5000 ms budget sweep on selected cells can reveal the performance/compute frontier. Clearly separate altering the allowed compute budget from altering plant command periods or prediction discretization. Do not make a slow method appear real time by replaying simulation at convenient speed.

## 8. Deep analysis and statistical decision rules

### A. Physical outcome and reliability

Primary endpoints: collision-free valid passage plus placement within declared tolerance before timeout; and the same outcome while satisfying the declared execution-deadline policy. Report geometric contacts/collisions separately from convergence failures and task failure. A single solver rejection is a separate numerical-reliability endpoint; do not silently redefine a physically successful episode as failure without displaying both measures.

Report success, forbidden-contact episode fraction, penetration/contact severity, minimum object and whole-arm clearance, XY/3D placement error, orientation error if task relevant, completion time, path length and control effort. Distinguish post-release error from transport error. Keep every failure, timeout, rejected solve and engineering termination. Show error conditional on success alongside failure-inclusive success/accuracy curves; successful-only boxplots can favor a controller that often fails.

Use paired success-rate differences and confidence intervals; exact McNemar tests can support binary paired comparisons. Bootstrap continuous paired differences at independent episode/seed level, clustering repeated grasp/scenario data. Do not count frames or horizon nodes as independent trials. Report effect sizes and intervals, not only p-values. Prespecify primary comparisons and adjust any family of exploratory tests.

To say C2 is sufficient, define practical margins before evaluation, for example at most a 5 percentage-point success disadvantage and at most 1 mm additional placement error, subject to task requirements. These are proposals requiring justification and sample-size planning. Failure to find a significant difference is not equivalence/noninferiority. If the interval crosses a practical margin, the correct conclusion is unresolved.

Zero collisions in 30 independent episodes gives a one-sided 95% binomial upper bound of approximately 9.5%, not evidence of <5% collision probability. Horizon risk allocations, per-constraint rates and whole-episode collisions are different quantities; never equate their nominal alpha values.

### B. Uncertainty calibration and prediction

Log current estimation-error NEES and innovation NIS with their actual dimensions and assumptions. For each horizon, compare predicted physical tracking covariance with the corresponding future error relative to that time's predicted mean. Current estimator error, physical tracking spread and posterior estimation uncertainty are different objects.

Use chi-square ellipsoid coverage curves at 50/80/90/95%, direction-wise normalized error, covariance eigenvalues, log volume and Gaussian negative log likelihood where numerically defined. Analyze accepted and rejected forecasts separately, including post-dropout and first-reacquisition windows. Use independent rollout ensembles from selected frozen checkpoints to validate conditional predictions; one realized future per forecast and overlapping receding horizons are not independent calibration samples. Replanning can change future feedback relative to a predicted policy, so include a controlled policy-execution diagnostic before interpreting forecast discrepancies.

Plot calibration separately before/during/after faults, by horizon and by direction toward active obstacles. Correlated heavy-tail noise may invalidate Gaussian tests; state that rather than forcing nominal chi-square interpretation. Validate the empirical process table under MPC motion; its earlier calibration limitations remain relevant.

### C. Mechanism and information-value analysis

Event-align observation age, actual error, covariance, predicted information, speed, clearance, risk backoff, task progress, optimized G and solver status at fault onset, first missing delivery, first resumed delivery and passage entry. Account for arrival time rather than confusing it with capture time.

Test the causal chain on paired ablations: changed motion -> changed realized observation quality -> changed estimation/tracking uncertainty -> changed feasible clearance or placement -> task outcome. A smaller predicted covariance or tighter buffer alone does not show greater safety or better performance. Measure visibility time, observation-waypoint use, route choice, motion slowing and normalized prediction error. Verify that gains actually change and their effect survives common process/risk models.

### D. Numerical and computation analysis

Report end-to-end controller update and optimizer-only median/p95/p99/max, deadline-miss fraction, compile/warm-start cost, accepted/rejected counts, statuses, primal/dual residuals, iterations, covariance eigenvalue checks and fallback duration. Distinguish physical hold after observation loss from hold caused by optimization failure. Analyze cost scaling with horizon and delay-window size; do not attribute every runtime difference to mathematical complexity without backend/derivative/tolerance sensitivity evidence.

### E. Operating-region and failure analysis

Produce success/accuracy/runtime Pareto plots and maps indexed by clearance-to-uncertainty ratio, delay/horizon ratio, dropout duration and opportunity for information gathering. Label regions as demonstrated C2 adequacy, demonstrated joint advantage, both inadequate, or statistically unresolved. Use prespecified criteria and uncertainty intervals, not an attractive hand-drawn boundary. A learned boundary is exploratory unless evaluated on additional held-out cases.

Classify failures: poor observation/inconsistent belief, overoptimistic forecast, geometric proxy violation, infeasible current state, nonconvergence/time cap, stale plan/deadline miss, passage bypass, release/landing error and actuator/model mismatch. Include representative counterexamples that contradict the preferred hypothesis.

## 9. Videos, images and replay instrumentation

Current code produces static camera previews and 10 Hz trajectory summaries. Those summaries omit enough state that they cannot support faithful 30 fps contact/release replay. Implement capture before collecting final experiments.

- Save evaluator-only full MuJoCo state at >= recording frame rate: time, qpos, qvel, activation/internal state needed for rendering/replay, ctrl, equality activation/release, mocap state if used, camera parameters and event IDs. Keep physics-rate contact metrics and event timestamps. Use a documented state specification and verify reconstructed poses against saved truth.
- Save original observations with capture/arrival times, uncertainty assumptions, accepted plan IDs and candidate forecasts. Quantitative analyses use original logs, not interpolated video frames. Any visualization interpolation must be labeled and never used to infer contact metrics.
- Record headless during dedicated visualization reruns or render from captured states after timing measurements. If a rerun is used, retain its own seed/source/trace and verify trajectory agreement before associating it with a scored run.
- Provide a fixed oblique overview, top-down passage view and wrist-camera inset. Use matched camera poses, scale and lighting across controllers.
- Overlay method, episode ID, simulated time, capture/arrival age, fault state, task phase, reference progress, error, solver/update time, deadline status and selected hold/recovery. Distinguish evaluator truth overlays from controller inputs. A rendered image can still be available for a viewer while the controller observation is dropped; label that explicitly.
- If drawing ellipsoids, specify the assumed Gaussian confidence level and use the correct 3D chi-square scale. Do not label an uncalibrated ellipse a safety guarantee.
- Produce paired side-by-side clips aligned by simulation time for algorithmic runs, plus a separate wall-clock/deadline-aware clip. Label speed changes, solver-paused physics, failure freezes and cut boundaries.
- Select representative clips using a prespecified median-outcome rule, include failures and a counterexample where the joint method helps if observed; do not select only attractive successes. Archive complete uncut source clips.

Photo/figure plan: (1) setup with dimensions/sensor frames; (2) pipeline and information boundary; (3) same-time transport sequence; (4) fault/reacquisition sequence; (5) overview of the three task families. Simulation-only material is captioned as rendered images. Export quantitative plots as vector PDF plus high-resolution PNG with readable IEEE-column text.

Supplementary video storyboard, approximately 3–5 min subject to chosen venue rules: question/setup; nominal matched run; isolated faults and combined case; information-choice example; deadline behavior; representative failure; quantitative trade-off summary. Rendering rate and playback rate must not imply measured controller frequency.

## 10. Required logs, figures and reproducibility artifacts

Per episode: unique run ID, split/paired seed IDs, controller, task, actual fault parameters, source/config/vendor hashes, environment/CPU/thread metadata, simulation and wall-clock times, original observations, filter state, candidate and selected forecasts/gains, solver residuals, commands, contacts, passage/placement outcomes and full replay state. Simulator truth is evaluator-only. Keep actual parameters hidden from the planner except explicitly public assumptions such as configured fixed delay.

Expected paper figures/tables:

1. Setup/task panel and method information-flow diagram.
2. Success, collision and placement distributions with paired intervals and failure-inclusive accuracy curves.
3. Runtime distributions, deadline compliance and accuracy/success-versus-compute Pareto front.
4. Time traces around dropout/delay/reacquisition with error, covariance, speed and clearance.
5. Horizon/direction-specific uncertainty calibration and coverage.
6. Matched ablation table with paired effects.
7. Operating-region map, including unresolved regions.
8. Representative success/failure image sequences and numerical failure taxonomy.

Release protocol, exact configs/seeds, runtime lock, adapted-reference differences, license notices, raw compact logs, aggregation scripts, replay/render commands and checksums. Keep old studies immutable. A new frozen study gets a new directory and source snapshot. Choose the target IEEE venue and its current page/video requirements before manuscript layout; do not assume acceptance from the current pilot.

## 11. Ordered implementation TODO and completion gates

### P0 — positioning and protocol

- [x] Set fixed-base-first/mobile-later ordering and classify original experiments; see [platform plan](FIXED_BASE_COMPARISON_PLAN.md).
- [ ] Update related work with the two recent manipulation comparators; finish backward/forward citation review.
- [ ] Admit CC-VPSTO as the primary fixed-base reference after artifact/task audit; choose any second arm comparator based on faithful reproducibility, not favorable outcomes.
- [ ] Finalize hypotheses, physical success definitions, practical comparison margins, seed splits and scope (simulation/hardware).
- [ ] Freeze a development protocol before changing controllers or tasks; existing retired seeds stay development only.

**Gate:** agreed method matrix and claims boundary; no "joint planning is useless" conclusion built into the protocol.

### P1 — instrumentation and fair interfaces

- [x] Implement full-state recording, observation provenance and deterministic replay checks; see [recording admission](RECORDING_AND_REPLAY.md).
- [x] Add rendering/overlays separately from timed controller execution; audited nominal/combined demonstration clips and stills are available.
- [x] Add common physical/numerical/deadline scores, failure reasons and fault-window coverage checks; see [deadline admission](DEADLINE_EXECUTION_RESULTS.md).
- [x] Extend whole-arm geometric clearance analysis beyond forbidden-contact events: per-link/gripper/object replay distances, explicit pair coverage, threshold exposure and retired-trial geometry audit; see [clearance evaluation](WHOLE_ARM_CLEARANCE.md).
- [x] Implement shared asynchronous deadline policy and deterministic timing tests; admit nominal/combined retired cases and overrun probes.
- [x] Implement common-model deterministic/frozen-Gaussian/joint modes with forecast-anchor parity and mechanism checks; see [matched pilot](COMMON_MODEL_RESULTS.md). Independent feedback/information sub-ablations remain follow-up work.

**Gate:** a retired nominal and combined run can be replayed and scored identically; recorded timing excludes graphics; failure handling and all ablation dependencies are auditable.

### P2 — task and comparator admission

- [ ] Audit CC-VPSTO artifacts and parameters, reconstruct its native arm conveyor task, and validate its full sampling constraint/optimizer.
- [ ] Implement the common dynamic-obstacle prediction interface for matched fixed-base transfer, then specify a common sensing-fault extension.
- [ ] Admit T1/T2 through geometric preflight and current-state feasibility diagnostics.
- [ ] Implement/admit T3 with useful common sensing actions; verify predicted and realized information response.
- [ ] Check covariance coverage on development/calibration data and choose declared treatment for mismatch.
- [ ] Reproduce selected external methods on original author tasks; validate every adaptation and label departures.
- [ ] Measure batch cost; choose fixed evaluation sample sizes and analysis/clip-selection rules.

**Gate:** credible tasks and functioning comparators. A failed port or a task with no information value is diagnosed before confirmatory data collection.

### P3 — freeze and evaluate

- [ ] Freeze controller/solver settings, task geometry, sensing distributions, seed list, timeout/budget rules and analysis scripts.
- [ ] Run core comparisons in balanced sequential order with all outcomes retained.
- [ ] Run predeclared reference subset, matched ablations and selected stress/deadline blocks.
- [ ] Audit hashes, random-stream pairing, fault realization, passage and contact scoring.

**Gate:** completed manifest with finished/failed/unattempted accounting and no tuning on evaluation outcomes.

### P4 — analyze and produce evidence

- [ ] Compute paired intervals and practical-adequacy tests; distinguish unresolved results from equivalence.
- [ ] Produce covariance calibration, event-aligned mechanism traces, computation scaling and failure taxonomy.
- [ ] Generate Pareto/operating-region plots with uncertainty; verify claims against matched ablations.
- [ ] Render representative synchronized videos, setup images and failure sequences from traceable runs.
- [ ] Independently replay selected covariance forecasts and recorded physics states.

**Gate:** every main claim is tied to a table/figure and traceable raw run; clips illustrate rather than replace aggregate evidence.

### P5 — paper and release

- [ ] Write methods including proxy geometry, synthetic sensing, unknown grasp scope, known delay and task-space policy restrictions.
- [ ] Write balanced results, negative findings, statistical limits and real-time limitations.
- [ ] Format IEEE figures/manuscript for the selected venue, assemble supplementary video and reproduction package.
- [ ] Final consistency review of title, abstract, claims, tables, videos, code and versioned results.

**Progress:** full-state recording/replay, original-observation provenance, separate rendering, unified scoring and asynchronous deadline handling are implemented. The complete P1 gate is still open: common-model modes, numerical parity and small paired pilots are implemented; independent sub-ablations and task/comparator admission remain. Full deadline admission currently covers Gaussian CC-NMPC; the native joint case is only a short timing probe.

**Immediate next work:** complete the CC-VPSTO fixed-base artifact/parameter audit
and native arm-task specification, then implement the validated reference and
shared obstacle-prediction interface. Existing gripper geometry, placement,
solver-reliability and information-choice admission gates remain open. Do not
launch the full batch or restart the stopped solver diagnostic from this plan.

Storage planning: the current self-contained binary model is about 32 MB per
recorded episode, before roughly 6–10 MB of compressed state/observation data
and controller forecast logs. An 1,800-episode batch could therefore need on the
order of 70 GB or more before media. Plan compression/deduplication and an
external raw-data artifact store before that batch; do not commit full binary
recordings into Git. Current compact archives index the raw artifacts by hash.

**Shared-estimator follow-up:** paired-camera noise-scale adaptation, future-noise
model coupling, 300 synthetic checks, matched replay and 16 new full manipulation
trials are complete; see [results](ADAPTIVE_NOISE_RESULTS.md). Empirical calibration
is improved but approximate. Correlated/bias faults, finite-sample scale uncertainty
and the information-choice task remain open.

## Information-choice development follow-up (2026-12-08)

Implemented a public synthetic sensing-quality lane with a common 0.6 s horizon
and 0.3 s camera latency. Four mechanism checks and the full 154-test suite pass.
The single paired development seed fails full-task admission: deterministic and
frozen Gaussian have ~0.21 mm hand–wall overlaps despite passing the existing
0.5 mm collision-event tolerance; joint belief terminates after three CPU-limit
rejections. Preserve this diagnostic outcome. Next prerequisites are a verified
gripper geometry bound, full-transfer geometric admission and reliable
six-stage joint solves, followed by no-future-information and no-lane controls.
See [development results](INFORMATION_CHOICE_RESULTS.md).
