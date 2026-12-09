# Research documentation

**Latest completed evaluation:** [120-case fresh paired payload study](COVARIANCE_PAYLOAD_EVALUATION_RESULTS.md). All 30 seed pairs are retained, with 16,800 optimizer calls and zero rejections. Under faults, adaptation reduces position RMSE from 5.53 to 2.69 mm and raises observed 95% coverage from 23.6% to 98.2%. Strict success is 28/30 for both methods; no manipulation advantage is demonstrated. Figures, selected videos, analysis inputs and audits are archived in `results/covariance_payload_evaluation_complete_v1/`.

**Active study plan:** [covariance calibration in Gaussian chance-constrained manipulation](COVARIANCE_CALIBRATION_STUDY_PLAN.md)
and its [planning manifest](../configs/covariance_calibration_study_v1.json).
Covariance calibration is the primary objective: compare fixed/adaptive filtering
on identical observations. Deterministic/Gaussian MPC supplies downstream
validation on one fixed-base task, with three sensing conditions and a finite
admission/evaluation budget. Joint
belief optimization and published-controller reconstruction are deferred. This
remains the manipulation design, with the frozen fresh evaluation now complete.
The estimator-only branch has now completed its separate version-2 amendment.

**Latest preparation:** [fresh paired payload evaluation](COVARIANCE_PAYLOAD_EVALUATION_PREPARATION.md)
freezes 120 cases over 30 fresh pairs. Calibration remains primary; failures and
missing windows have explicit retention/bounding rules. Three preparation tests
and the seed/storage checks pass. This preparation receipt is historical; the separately archived execution is now complete.

**Latest mechanism/fault result:** [v4 bounded checks](COVARIANCE_MARGIN_CHECK_RESULTS.md)
pass: two covariance-only probes demonstrate 4.387 mm outward planning response;
two fixed/adaptive fault episodes complete with zero rejections and verified
passage exposure. Estimation improves in one reused pair, with conservative
coverage and no clear manipulation advantage. The earlier v3 whole-transport
isolation failure remains recorded.

**Latest setup-validation result:** the
[wider-passage payload fixture](COVARIANCE_PAYLOAD_SETUP_RESULTS.md) completes
one nominal task with 140 accepted solves and 11.871 mm minimum forbidden mesh
clearance. Payload constraints activate after early approach gripper constraints;
its frozen whole-transport gripper-inactivity gate fails. No faults, adaptive
episodes or margin probes run. Figure, snapshots, video and exact recordings
are retained, and the completed study stays unchanged.

**Previous setup-validation result:** the
[safety-sensitive follow-up](COVARIANCE_SAFETY_SETUP_RESULTS.md) is not admitted.
Two retained nominal attempts end before passage/placement; no adaptive or
fault case starts. The opt-in gripper-plane consistency adapter passes saved-
candidate/native-geometry and derivative tests, but later solves reach the
400-iteration limit while gripper constraints bind and object constraints remain
inactive. Eight new checks pass; both recordings and stopped ledgers are saved.
The completed 240-case study is unchanged. A larger comparison remains unadmitted.

**Latest application result:** the
[fresh-seed manipulation evaluation](COVARIANCE_MANIPULATION_EVALUATION_RESULTS.md)
completes all 240 prelisted cases across twenty paired seed blocks. S2 noise-
window RMSE falls from 5.165 to 1.764 mm with adaptation, while coverage rises
from 40.33% to a conservative observed 100%. Every pipeline achieves 18/20
strict successes per condition; the S2 G-A minus G-F success difference is
0 percentage points, conservative 95% CI [−19.68, +19.68]. All physical
failures are pre-fault hand/wall interactions, and all outages follow passage
exit. Independent audits pass; 33,600 solves have zero rejections. Figures,
comparison/failure videos and a compact reanalysis archive are saved. The
[preparation receipt](COVARIANCE_MANIPULATION_STUDY_V1_PREPARATION.md) remains
unchanged history; no settings were tuned and no cases replaced.

**Latest engineering result:** [twelve-case manipulation admission](COVARIANCE_MANIPULATION_ADMISSION_RESULTS.md)
passes with twelve strict task completions and zero optimizer rejections across
1,680 solves. S2 adaptation reduces held position RMSE from 4.723 to 1.189 mm
for the one retired seed, but improves neither placement nor completion.
Object/obstacle constraints remain inactive and the outage begins after passage
exit. Independent physics, posterior-score and outage-propagation audits pass.
Figures and a recorded three-view replay are saved. That admission milestone
launched no fresh evaluation; the later evaluation is reported above. The
earlier estimator results remain unchanged.

**Latest scientific result:** the [frozen four-estimator calibration study](COVARIANCE_ESTIMATOR_STUDY_V2_RESULTS.md)
completed 300 fresh seed blocks, 900 streams and 3,600 filter evaluations.
Paired adaptation gives 90.22% coverage in the noisy outage window versus
27.31% nominal fixed, 68.89% development-fitted fixed and 72.01% for the frozen
VB configuration. Its 94.87% pooled coverage hides the transient shortfall.
All cases and the independent audit pass; zero robot episodes or MPC calls.
These results do not establish nominal transient calibration or improved
manipulation. See the [unchanged pre-execution protocol](COVARIANCE_ESTIMATOR_STUDY_V2.md).

The [focused calibration review](COVARIANCE_CALIBRATION_REVIEW.md) and
[evidence matrix](COVARIANCE_CALIBRATION_EVIDENCE.json) record 16 screened works,
13 retained references and six close method/experiment audits. One retained
reference remains abstract/metadata only. The review recommends a development-
fitted fixed reference and one published linear VB-AKF candidate alongside the
existing estimators. At that review milestone, qualification and a versioned
protocol amendment were pending and no new experiments had been run. The
[review scope](COVARIANCE_CALIBRATION_LITERATURE_SCOPE.md) preserves the review
questions and extraction requirements. Novelty is not established.

**Setup milestone:** the [dedicated Franka fixture and fault-wiring check](COVARIANCE_CALIBRATION_SETUP.md)
passes: one stationary physics check, three frozen-pose sensing streams, both
camera views, and five targeted tests. Effective public inputs and evaluator
schedules are separated. This is zero MPC calls and zero manipulation episodes;
the later full-task admission is reported above.

**Estimator milestone:** the [four-estimator interface and VB-AKF qualification](COVARIANCE_ESTIMATOR_QUALIFICATION.md)
pass 19 targeted tests, a bounded synthetic engineering batch and replay of the
saved Franka camera streams. All four estimators and the fixed development fit
are implemented. Zero robot episodes, MPC calls and parameter searches. The
versioned diagnostic amendment and estimator evaluation are now completed in
the result above. Full-task controller admission now passes as reported above.

**Latest historical numerical result:** [sampling and trust feedback validation](PATIL_GLOBALIZATION_VALIDATION.md).
The bounded correction is implemented and 78 targeted tests pass. Neither of
the two saved alpha-27 stages converges: terminal QRQP success disagrees with
invalid cut weights and a non-descent model direction. Forecasts, physical
feasibility and recorded sample locality pass. Exactly two saved-stage solves,
zero new robot episodes; comparator admission remains locked. Complete terminal
QP capture/certification would be needed to continue that reconstruction. That
branch is now deferred under the active narrowed study.

**Previous audit:** [saved-direction and source-fidelity audit](PATIL_DIRECTIONAL_AUDIT.md).
Value-only probes show a specific mechanism in our numerical extension: larger
QP steps cross nearby unrepresented shadow features, while tiny accepted steps
leave the next trust radius unchanged. Independent covariance/value checks agree.
No optimizer calls, new robot episodes or controller changes. Source equivalence
remains unverified; the correction and failed validation above followed this audit.

**Current closed-loop result:** [v3 reaches the SQP iteration limit](PATIL_CLOSED_LOOP_V3_RESULTS.md).
The repaired QP gate passes its former failure points, but both frozen initial
plans stop after 40 iterations at slope 27. No commands are applied. Final
sampled residuals remain about 48 times tolerance despite tiny backtracked
steps. Source/candidate audits pass; unchanged code retains its 67-test evidence.
Inspect the saved visibility models and line searches before another run.

**Previous numerical result:** [QP capture and acceptance repair](PATIL_QP_ACCEPTANCE_REPAIR.md).
Both complete failed QPs pass independent convexity/primal/dual checks. The
fallback now admits the certified polished point despite the earlier SLSQP
status; both saved QP solves pass with identical solutions and 67 tests pass.
No new robot episode or full-plan call with the repaired policy was run at that
milestone. The subsequent v3 result above remains a failed validation.

**Earlier closed-loop result:** [sampled-branch revalidation failed](PATIL_CLOSED_LOOP_REVALIDATION.md).
Both frozen cases stopped on their initial QP fallback at slope 27, before any
actuation. Sources, rejected forecasts and six intermediate stage certificates
pass their checks; 58 targeted tests pass. Full closed-loop behavior is still
unvalidated. These failures are preserved; the QP follow-up above resolves their
fallback admission issue. No comparison or real-time claim is admitted.

**Earlier saved-problem result:** [captured Patil visibility stall resolved](PATIL_NONSMOOTH_RESOLUTION.md).
The sampled-branch SQP solver accepts the saved full replan in 21.8 s with
unchanged physical settings and outer budgets. All five optimized stages pass
their finite-neighborhood residual checks, the independent audit passes and
57 targeted tests pass. Two failed development versions are preserved. No new
robot episodes were run at that milestone; the subsequent revalidation above
failed. Comparator admission and real-time readiness remain open.

**Previous implementation:** [Patil numerical safeguards](PATIL_SOLVER_SAFEGUARDS.md).
Physical first-order convergence checks, bounded actual-merit backtracking and
visibility-feature-aware secant updates are implemented; 42 tests pass. The one
frozen saved-problem replay stops with `trust_region_stalled` at slope 1, instead
of advancing on a trust-limited small-step flag. Boundary convergence remains
unresolved. No new robot episodes, retries or comparative runs were made.

**Earlier diagnostic:** [Patil convergence and sensing mechanisms](PATIL_MECHANISM_DIAGNOSTIC.md).
One saved planning replay reproduces the rotating-camera failure exactly.
Small-scale derivatives agree, but trust-region-limited steps can be labelled
convergence and visibility changes affect the local model. A paired completed
non-detection/dropout fixture passes; 35 targeted tests pass. No new robot
episodes or controller repairs were made. Numerical convergence remains the
next implementation task; the reference is still unadmitted.

**Earlier closed-loop validation:** [Patil closed-loop reconstruction](PATIL_CLOSED_LOOP_VALIDATION.md).
The fixed-camera case completed 12/12 steps and reached within 25.9 mm of the
object (40 mm declared tolerance). The rotating-camera case stopped after one
step on an SQP iteration limit. Both trace audits pass; informative negative
observations were not exercised. The comparator remains unadmitted.

**Earlier comparator work (deferred):** [independent published comparator audit](INDEPENDENT_COMPARATOR_AUDIT.md)
and [admission registry](../configs/independent_comparator_admission.json).
The v1 schedule below is preserved as a design candidate and requires revision
before execution: an independent published belief-space MPC baseline is not
admitted. Source screening identifies Patil's arm MPC as the first belief-space
candidate; Gaussian-MPC reference qualification is still open. No new experiments
were launched by the audit.

The first implementation milestone is complete:
[Patil reference implementation record](PATIL_REFERENCE_IMPLEMENTATION.md) and
[parameter/provenance manifest](../configs/patil_2014_admission.json).
Its numerical belief/sensing core passes 14 mathematical tests; the native
geometry and SQP/homotopy controller have since been implemented; see the
[reconstruction and repair results](PATIL_RECONSTRUCTION_RESULTS.md).
All 27 targeted checks pass. The first two attempts stopped before actuation;
after repair, both initial planning replays pass. The subsequent closed-loop
validation has the partial pass documented above. This does not admit the
reference or a comparison batch.

The earlier [fixed-base version-1 protocol](FIXED_BASE_STUDY_V1.md)
and its [exact configuration](../configs/fixed_base_study_v1.json) specify four methods,
two tasks, five sensing conditions, 800 paired-method episodes, and at most 32
development episodes. The preparation tool produces the complete case schedule
and a readiness report; it never launches simulations. This protocol supersedes
the broader roadmap's original provisional counts, but is not the revised
literature-comparison execution matrix.

The [comparative-paper study plan](PAPER_STUDY_PLAN.md) defines the proposed
controller comparisons, recent literature shortlist, task/sensing matrix,
statistical analysis, recording pipeline and ordered implementation checklist.
It is a planning document, not an executed confirmatory experiment.

The [fixed-base-first comparison plan](FIXED_BASE_COMPARISON_PLAN.md) records the
current platform order, CC-VPSTO arm-task admission steps, conditional arm
comparators and the later mobile-robot study. Historical Messerer-to-Franka
results remain supplementary cross-domain evidence.

[Full-state recording and replay](RECORDING_AND_REPLAY.md) documents the first
implemented instrumentation milestone, retired-seed validation, and audited
video/still rendering commands.

[Deadline execution](DEADLINE_EXECUTION_SPEC.md) and its
[engineering admission](DEADLINE_EXECUTION_RESULTS.md) document unified scoring,
asynchronous wall-paced physics, late/stale-plan holds and the distinction
between full tasks and short solver-timing probes.

[Whole-arm clearance evaluation](WHOLE_ARM_CLEARANCE.md) adds per-link, gripper
and carried/released-object distances after execution, with independent geometry
checks and explicit exclusions.

[Common-model protocol](COMMON_MODEL_SPEC.md) and [paired pilot results](COMMON_MODEL_RESULTS.md)
compare deterministic, frozen Gaussian and joint belief planning, with separate
development/fresh seed batches and covariance-calibration diagnostics.

Read the [focused literature review](LITERATURE_REVIEW.md) and its
[BibTeX references](references.bib) for related methods and research positioning.
The [limitations audit and research plan](LITERATURE_GAP_ANALYSIS.md) distinguishes
verified paper limitations from mechanisms our current code has actually validated.

Start with [architecture](ARCHITECTURE.md) and [reproduction](REPRODUCING.md) for
the current layout. Historical documents retain their original filenames and
command examples.

| Topic | Protocol | Findings |
|---|---|---|
| Scene and task | [Task](TASK_SPEC.md) | [Pilot](PILOT_RESULTS.md) |
| Kinematic NMPC | [NMPC](NMPC_SPEC.md) | See original controller documents |
| Estimation | [Uncertainty](UNCERTAINTY_SPEC.md) | [Results](UNCERTAINTY_RESULTS.md) |
| Belief MPC | [Protocol](BELIEF_MPC_SPEC.md) | [Results](BELIEF_MPC_RESULTS.md) |
| Noise and dropout | [Comparison](CAMERA_COMPARISON_SPEC.md) | [Results](CAMERA_COMPARISON_RESULTS.md) |
| Observation-loss pause | [Protocol](DROPOUT_PAUSE_SPEC.md) | [Results](DROPOUT_PAUSE_RESULTS.md) |
| Joint motion and covariance | [Protocol](JOINT_MPC_SPEC.md) | [Results](JOINT_MPC_RESULTS.md) |
| Timestamped delay | [Protocol](CAMERA_DELAY_SPEC.md) | [Results](CAMERA_DELAY_RESULTS.md) |
| Delayed future covariance | [Protocol](DELAY_COVARIANCE_SPEC.md) | [Results](DELAY_COVARIANCE_RESULTS.md) |
| Hidden grasp and motion prediction | [Protocol](GRASP_PREDICTION_SPEC.md) | [Results](GRASP_PREDICTION_RESULTS.md) |
| Motion covariance calibration | [Protocol](MOTION_CALIBRATION_SPEC.md) | [Results](MOTION_CALIBRATION_RESULTS.md) |
| Unknown-grasp closed-loop MPC | [Protocol](GRASP_MPC_SPEC.md) | [Results](GRASP_MPC_RESULTS.md) |
| Directional Gaussian clearance | [Protocol](DIRECTIONAL_CONSTRAINTS_SPEC.md) | [Results](DIRECTIONAL_CONSTRAINTS_RESULTS.md) |
| Passage-width stress test | [Protocol](PASSAGE_WIDTH_SPEC.md) | [Results](PASSAGE_WIDTH_RESULTS.md) |
| External original robot benchmark | [Protocol](MESSERER_BENCHMARK_SPEC.md) | [Results](MESSERER_BENCHMARK_RESULTS.md) |
| Feasibility and recovery | [Protocol](FEASIBILITY_RECOVERY_SPEC.md) | [Results](FEASIBILITY_RECOVERY_RESULTS.md) |

The earlier development pilots use synthetic poses and an ideal known grasp. Delay
studies had collisions in every tested episode. Joint optimization has not
established task superiority.

The new hidden-grasp diagnostic uses unknown welded offsets and shared scripted
motion. It improves position prediction but exposes poor future covariance
coverage. It does not modify MPC or measure placement success.

The subsequent motion-covariance model improves long-horizon coverage, but fails
the 95% validation target on faster motion. A later closed-loop pilot tests it
without retuning: both motion-informed MPC variants passed 9/9 precision-placement
trials without recorded collisions. The calibrated variant improved final error;
its additional safety benefit over fixed buffers remains unproven.

Directional projection reduced covariance margins by 17.5% on fresh paired
trials, with unchanged success/collision outcomes and negligible placement
differences. Mean computation increased; a task-performance advantage is unproven.

The 36-episode passage pilot exposes a feasibility difference at 140 mm:
directional projection had 7 versus 88 rejected solves and zero versus three
recorded collision trials, but only 1/6 versus 0/6 strict successes. Wider
openings passed all trials. Full-arm clearance and solver failure handling
remain unresolved; see [results](PASSAGE_WIDTH_RESULTS.md).

The external Messerer comparison ran 100 episodes using unmodified author
modules and a matched headless runner. Directional transfer matched the reference
19/20 completed runs without boundary violations; spectral transfer achieved
17/20 and was slower. This does not establish improvement over the literature
or evaluate the full Franka controller. See [results](MESSERER_BENCHMARK_RESULTS.md).

The subsequent 18-episode feasibility pilot is negative: the existing directional
controller completed 6/6 tasks, while both new opt-in recovery variants completed
0/6. All methods had 0/6 strict successes. Arm envelopes and preview guards expose
current-state, placement and observation-hold failures, but do not yet improve
completion. Full-arm computation also exceeds the 100 ms budget on every solve.
See [findings and next targets](FEASIBILITY_RECOVERY_RESULTS.md).

The completed shared-Franka literature transfer pilot has eight finished trials:
both the current directional controller and regularized published OF-SMPC
adaptation achieved 4/4 strict task successes with no recorded collisions.
Mean logged optimizer time was 37.94 ms versus 1,082.25 ms. This is a two-seed
pilot with distinct process/risk models and paused physics, not a broad SOTA
ranking. See [the full comparison](FRANKA_LITERATURE_RESULTS.md).

The opt-in joint directional extension implements candidate-dependent covariance,
known-delayed future camera updates and optimized future task-space feedback.
After preserving two failed versions, stronger feedback regularization enabled
the retired-seed full-task pilot; computation remains above the 100 ms budget.
See [results](JOINT_DIRECTIONAL_RESULTS.md).

[Shared noise-adaptation protocol](ADAPTIVE_NOISE_SPEC.md) and
[validation/results](ADAPTIVE_NOISE_RESULTS.md) cover paired-camera scale learning,
matched observation replay, synthetic calibration and new closed-loop comparisons.

[Synthetic information-choice protocol](INFORMATION_CHOICE_SPEC.md) and
[development results](INFORMATION_CHOICE_RESULTS.md): longer-horizon delayed sensing,
CPU-limit failures and independently verified hand–wall overlap; benchmark not admitted.
