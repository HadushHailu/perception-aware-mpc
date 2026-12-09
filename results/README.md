# Research result archives

**Latest completed evaluation:** [120-case fresh paired payload study](../docs/COVARIANCE_PAYLOAD_EVALUATION_RESULTS.md). All 30 seed pairs are retained, with 16,800 optimizer calls and zero rejections. Under faults, adaptation reduces position RMSE from 5.53 to 2.69 mm and raises observed 95% coverage from 23.6% to 98.2%. Strict success is 28/30 for both methods; no manipulation advantage is demonstrated. Figures, selected videos, analysis inputs and audits are archived in `results/covariance_payload_evaluation_complete_v1/`.

Latest preparation: [covariance_payload_evaluation_v1](covariance_payload_evaluation_v1/README.md).
Frozen 30-pair, 120-case protocol and pending ledger; zero robot/optimizer calls.
This preparation archive must remain distinct from later execution results.

Latest mechanism/fault validation: [covariance_margin_check_v4](covariance_margin_check_v4/README.md).
Two saved-state solves plus two retired-seed fault episodes: mechanism and
exposure checks pass, both physical tasks complete, no new statistical batch.

Latest engineering validation:
[covariance_payload_setup_validation_v3](covariance_payload_setup_validation_v3/README.md).
One completed nominal task, 140 optimizer calls, zero rejections and active
payload constraints. The frozen whole-transport isolation gate fails because
gripper constraints bind earlier during approach. Zero margin probes, fault
or adaptive episodes. Sources, exact compressed recording, audits, figure and
video are retained. No comparison batch follows.

Previous engineering validation:
[covariance_safety_setup_validation_v2](covariance_safety_setup_validation_v2/README.md).
Two stopped nominal attempts, zero fault/adaptive episodes and no new comparison
batch. Both versions, an opt-in gripper-certificate repair, eight passing guard/
regression checks, full source snapshots, partial-run diagnostics and replay
are preserved. The nominal task and covariance-driven motion remain unvalidated.

Latest application result:
[covariance_manipulation_evaluation_v1](covariance_manipulation_evaluation_v1/README.md).
All 240 frozen episodes are complete, with twenty independent paired seed
blocks, 216 strict successes and zero rejections across 33,600 optimizer calls.
Adaptation improves fault-window position error but gives conservative
covariance and no demonstrated strict-task benefit. The compact archive keeps
original inference inputs, independent audits, source snapshots, figures and
comparison/failure videos; full physics recordings remain in local ignored
outputs. The estimator and admission archives remain unchanged.

Original preparation: [covariance_manipulation_study_v1](covariance_manipulation_study_v1/README.md).
This immutable receipt predates execution. Twenty explicit
seed pairs, balanced execution ledger, fixed analysis, source snapshots,
seed-history audit and 21-test verification are preserved. Zero new robot
episodes or MPC calls at preparation.

Latest manipulation engineering result:
[covariance_manipulation_admission_v1](covariance_manipulation_admission_v1/README.md).
All twelve prelisted retired-seed tasks pass, with 1,680 optimizer calls and
zero rejections. Adaptation improves fault-window estimation but shows no
placement/completion benefit in this block. Sources, case logs, independent
audits, figures and replay media are preserved. That admission milestone ran
no fresh evaluation; the later evaluation is archived above. The completed
300-seed estimator study is unchanged.

Current numerical result: [sampling and trust feedback validation](../docs/PATIL_GLOBALIZATION_VALIDATION.md),
archived in [patil_globalization_validation_v1](patil_globalization_validation_v1/).
Exactly two saved-stage solves; both fail convergence with invalid cut weights
and non-descent terminal QP directions. Forecast/feasibility/locality audits and
78 targeted tests pass. A reporting-only recovery reuses the completed first
case without rerunning it. Zero new robot episodes, controls or full-plan calls.

Previous audit: [source fidelity and saved directions](../docs/PATIL_DIRECTIONAL_AUDIT.md),
archived in [patil_directional_audit_v1](patil_directional_audit_v1/).
Ten saved rows, 290 production and 290 independent value rollouts, plus 144
covariance-only checks. Local predictions agree at tiny steps and fail across
nearby unrepresented visibility features. Zero optimizer/plant calls or repairs;
this identifies a reconstruction mechanism, not a published-method limitation.

Current closed-loop result: [v3 SQP iteration-limit stops](../docs/PATIL_CLOSED_LOOP_V3_RESULTS.md),
archived in [patil_closed_loop_validation_v3](patil_closed_loop_validation_v3/).
Both former QP failures pass the repaired gate; both initial plans then exhaust
40 iterations at slope 27 without convergence. Zero commands applied. Independent
audits confirm candidate forecasts and failed stopping checks; test evidence reuses 67 passing tests on
unchanged sources. No retries or tuning; no closed-loop success or comparison.

Previous numerical result: [QP acceptance repair](../docs/PATIL_QP_ACCEPTANCE_REPAIR.md).
[patil_qp_capture_v1](patil_qp_capture_v1/) preserves two exact legacy-policy
planner replays and complete rejected QPs, independently verified.
[patil_qp_repair_v1](patil_qp_repair_v1/) preserves two accepted fixture solves
with unchanged polished solutions, full certificates and 67 passing tests.
No new closed-loop episodes, commands or sensor frames were added.

Earlier closed-loop result: [failed sampled-branch revalidation](../docs/PATIL_CLOSED_LOOP_REVALIDATION.md),
archived in [patil_closed_loop_validation_v2](patil_closed_loop_validation_v2/).
Exactly two cases attempted; both initial plans rejected at slope 27 on QP
fallback failure. Zero commands or sensing frames applied. Frozen-source and
candidate reconstruction audits pass; 58 targeted tests pass. This is preserved
failure evidence and does not validate closed-loop behavior or a comparison.

Earlier saved-problem result: [Patil sampled-branch resolution](../docs/PATIL_NONSMOOTH_RESOLUTION.md).
[v1](patil_nonsmooth_validation_v1/) and [v2](patil_nonsmooth_validation_v2/)
preserve failed numerical development; [v3](patil_nonsmooth_validation_v3/)
accepts the saved full replan in 21.8 s. Independent algebra/covariance audits and
57 targeted tests pass. These are saved-problem solves, with no new robot
episodes or comparative claims.

Previous numerical implementation: [Patil solver safeguards](../docs/PATIL_SOLVER_SAFEGUARDS.md),
archived in [patil_solver_safeguards_v1](patil_solver_safeguards_v1/).
42 targeted tests pass. One saved planning replay with unchanged physical
settings and limits stops with `trust_region_stalled`; no robot commands or
episodes were added and no comparison is admitted.

Earlier bounded evidence: [Patil solver and sensing diagnostic](../docs/PATIL_MECHANISM_DIAGNOSTIC.md),
archived in [patil_mechanism_diagnostic_v1](patil_mechanism_diagnostic_v1/).
One identical saved-plan replay, finite-difference and trust-region audits,
paired completed-negative/dropout sensor fixture, and 35 passing tests;
zero new robot episodes. The rotating-camera solver remains unresolved.

These files copy original summaries, manifests and available original source
snapshots. Their hashes and numeric outcomes are preserved. New runs go to ignored
outputs/runs/ and must not overwrite this evidence.

| Directory | Evidence |
|---|---|
| camera_failure_study | Original 39-episode noise/dropout comparison and exploratory tracking summaries |
| dropout_pause_v1 | Four paired comparisons against the earlier adaptive controller |
| joint_mpc_v1 | Six joint/frozen-model episodes and a same-belief diagnostic |
| camera_delay_v1 | Eight arrival/replay latency episodes |
| delay_covariance_v1 | Eight fresh/delayed-covariance latency episodes |
| uncertainty | Passive estimator benchmark report |
| uncertain_grasp_prediction_v1 | Six unknown-grasp plant trajectories, 30 sensing replays; position prediction and covariance coverage |
| motion_covariance_calibration_v1 | Disjoint fit/calibration/validation motion trials; improved coverage but failed faster-motion calibration |
| unknown_grasp_mpc_v1 | 30 closed-loop episodes; both motion-informed variants achieved 9/9 precision placements without recorded collisions |
| directional_constraints_v1 | 18 paired episodes; directional margins 17.5% smaller with unchanged success/collision outcomes and negligible placement changes |

| passage_width_setup_diagnostic_v1 | Aborted invalid initial fixture; excluded from controller performance comparisons |
| passage_width_v2 | Corrected passage-width comparison with reset preflight, clearance and constraint activity |

| messerer_comparison_v1 | 100 original-task episodes using pinned author solvers; directional transfer matched 19/20 reference completions, spectral achieved 17/20 |
| passage_failure_diagnostic_v1 | Post-hoc audit of solver statuses and link6 contacts in the frozen 140 mm study |
| feasibility_recovery_v1 | 18 fresh episodes; baseline completed 6/6 tasks, each new increment completed 0/6; strict success 0/6 for all methods |

The earliest manifest hashes refer to the original flat layout; newer studies
snapshot the package layout. Snapshots are kept
for inspection, not imported by current code or discovered as tests. Full raw logs
remain local under outputs/. See [reproduction](../docs/REPRODUCING.md) and
[findings](../docs/README.md).

| Archive | Description |
| --- | --- |
| franka_literature_setup_diagnostic_v1 | Interrupted transfer pilot; two completed directional episodes, three interrupted reference episodes, seven unattempted cases; excluded from rankings |
| franka_reference_numerical_development_v2 | Retired-seed solver development, captured-input replay and successful full nominal reference admission |
| franka_literature_v2 | Eight finished matched Franka trials; both methods 4/4 strict task successes, no collisions; directional mean optimizer time 37.94 ms versus 1,082.25 ms for the regularized published reference adaptation |

The opt-in joint directional extension implements candidate-dependent covariance,
known-delayed future camera updates and optimized future task-space feedback.
After preserving two failed versions, stronger feedback regularization enabled
the retired-seed full-task pilot; computation remains above the 100 ms budget.
See [results](../docs/JOINT_DIRECTIONAL_RESULTS.md).

| Recording admission | Evidence |
| --- | --- |
| recording_validation_v1 | Retired nominal/combined full-state capture, exact physics replay, original observations, 30 fps multi-view MP4s and selected stills; compact archive indexes raw MJB/NPZ under ignored outputs/ |
| recording_validation_v2 | Reusable admission runner plus command-boundary invariant; same retired seeds, not additional independent performance evidence |

See [recording and replay](../docs/RECORDING_AND_REPLAY.md) for reproducible
commands and the distinction between compact Git evidence and full replay blobs.

| Deadline admission | Evidence |
| --- | --- |
| deadline_admission_v1 | Full retired nominal/combined Gaussian CC-NMPC deadline cases, injected-overrun guard and a one-second native joint-solver probe; exact replay and nominal demonstration movie |
| deadline_admission_v2 | Reusable runner and expanded scoring, full nominal/combined cases and injected-overrun guard; same retired seeds, plus combined-fault movie |
| deadline_admission_v3 | Authoritative actuator-write timing: full nominal/combined cases passed with zero completion, stale-plan or application-deadline misses; injected-overrun guard and combined-fault movie; same retired seeds |

Versions 1 and 2 recorded collection time as application time. Their
application-deadline endpoints are superseded by version 3; correction notes
preserve this distinction alongside the original logs.

Read [deadline results](../docs/DEADLINE_EXECUTION_RESULTS.md): short probes are
not placement comparisons. Raw full-state blobs remain indexed under outputs/.

| Clearance admission | Evidence |
| --- | --- |
| whole_arm_clearance_v1 | Posthoc nominal/combined deadline-v3 recordings: per-link/gripper/object geometry distances, independent mesh/table minima audit and compressed raw-log references; no new trials |

See [clearance scope and results](../docs/WHOLE_ARM_CLEARANCE.md).

| Common-model ablation | Evidence |
| --- | --- |
| common_model_pilot_v1 / v2 | Preserved short-gate harness diagnostics; no full trials started |
| common_model_pilot_v3 | Twelve completed development trials on reused feasibility seeds, kept separate from fresh evidence |
| common_model_fresh_pilot_v1 | Twelve completed fresh exploratory trials: every mode 4/4 physical successes; paired logs/plots, phase clearance and NEES diagnostics, interface/mechanism/replay audits and combined-fault videos |

See [matched comparison findings](../docs/COMMON_MODEL_RESULTS.md). All comparisons
are offline; small pilot outcomes do not establish equivalence or SOTA superiority.

| Noise-adaptation study | Evidence |
| --- | --- |
| adaptive_noise_pilot_v1 | Twelve adaptive common-model trials, 300 synthetic filter diagnostics, matched-observation replay, same-seed Gaussian control analysis, covariance/coverage plots and audits |
| adaptive_noise_fixed_control_v1 | Four fixed-noise Gaussian control trials using the adaptive pilot's same new seeds and faults; kept separate from the three-controller adaptive comparison |

See [noise-adaptation results and limits](../docs/ADAPTIVE_NOISE_RESULTS.md).

| Information-choice development | Evidence |
| --- | --- |
| information_choice_development_v1 | Three initial retired-seed gates; no full tasks; all replay audits passed |
| information_choice_development_v2 | Three repeated gates and three full paired trials; joint CPU-limit termination and two confirmed hand–wall overlaps; plots, source snapshots and nine total replay audits across both archives |

See [results and limits](../docs/INFORMATION_CHOICE_RESULTS.md). This task is not admitted for an expanded benchmark.

| Published-comparator numerical validation | Evidence |
| --- | --- |
| patil_belief_core_v1 | 14 mathematical component checks passed; independent paper implementation in progress, no native-task reproduction or robot episodes |

See the [implementation record](../docs/PATIL_REFERENCE_IMPLEMENTATION.md).
This archive contains no controller-performance comparison.

| Planar reference reconstruction | Evidence |
| --- | --- |
| patil_native_reconstruction_v1 | Two bounded original attempts stopped on QP failure before any command; captured subproblems and original source snapshots |
| patil_initial_plan_replay_v1 | Repaired fixed/rotating-camera initial plans accepted; no plant stepping or new episodes; 27 targeted tests and predicted-belief figure |

See the [reconstruction results](../docs/PATIL_RECONSTRUCTION_RESULTS.md).
At that milestone, closed-loop reaching after repair was unvalidated. The
following validation records the later partial pass; no comparator is admitted.

| Post-repair closed-loop validation | Evidence |
| --- | --- |
| patil_closed_loop_validation_v1 | Frozen two-case engineering batch: fixed camera completed 12/12 and reached within 25.9 mm; rotating camera stopped after one action at a later SQP iteration limit; independent log audits, 31 targeted tests, actual-state MP4/stills and uncertainty plots |

See [closed-loop results](../docs/PATIL_CLOSED_LOOP_VALIDATION.md).
No informative-negative-observation update occurred. The reference is not yet admitted.
