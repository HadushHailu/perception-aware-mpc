# Deadline/scoring engineering admission

This milestone adds common physical/numerical/deadline scoring and an opt-in asynchronous execution path. Physics advances with wall-clock pacing during planning. A single worker processes timestamped snapshots; late/stale/rejected results retain the previous applied target. Offline behavior remains available. See [execution contract](DEADLINE_EXECUTION_SPEC.md).

## Full-task checks

The reusable runner's version 3 admission used the retired grasp/sensor pair 901/1001 and the existing 180 mm passage. It ran Gaussian CC-NMPC in nominal sensing and combined 300 ms delay, 4x noise over [4,7) s and missing captures over [5,6.2) s. This is implementation admission, not a held-out robustness or controller-superiority study. Versions 1 and 2 used the same seeds and are not independent evidence. Their application timestamps were collected before the actuator write; that measurement defect was corrected and the full admission rerun in version 3. Earlier application-compliance fields are superseded, while their physical outcomes and solver-completion latencies remain diagnostic evidence.

| Version 3 case | Physical success | Deadline-compliant task success | Planning jobs | Applied motion jobs | Completion deadline misses | Mean dispatch-to-completion |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| Nominal full task | Yes | Yes | 140 | 140 | 0 | 42.95 ms |
| Combined-fault full task | Yes | Yes | 160 | 140 | 0 | 38.49 ms |

Both cases had zero stale-plan rejections, zero application-deadline misses, zero rejected optimizations and no recorded collisions. Placement XY errors were 5.491 mm nominal and 6.114 mm combined. Physical durations were 14.1 and 16.1 s. The combined case had 19 parent-side observation-pause ticks; worker observation holds can extend by one collection cycle and are logged separately from newly applied motion.

Both fault arrival windows completed. Combined delivered-frame ages were 300 ms, 36 delivered frames came from the increased-noise capture window, and none came from the declared dropout capture window. The capture-time motion lookup rejected no frames. Returned estimator states were scored once against truth at their own timestamps; stale estimates were not assigned current-time NEES.

Completion budget was 100 ms, maximum result snapshot age 120 ms, and application-compliance jitter tolerance 2 ms. Physics scheduling lag was measured: maxima were approximately 15.44 ms nominal and 6.96 ms combined. Meeting the declared planning/application checks does not imply every 2 ms physics tick met a hard real-time deadline. Startup includes a held target until the first result can be collected. Backend compilation and final worker join are outside the physical episode timing and are reported separately.

## Deliberate overrun and native joint probe

These are **one-second scheduler probes, not full placement trials**. Do not pool them with the full-task results above.

- A 200 ms injected worker delay produced four deadline-missed jobs and zero applied jobs in all three admission versions. Task reference progress remained zero, previous position/gripper targets were retained, and physics still advanced for the full one-second episode. No worker exception occurred.
- Version 1 additionally ran the actual joint task-space controller with no injected delay. Its first solve was numerically accepted, but dispatch-to-completion took 1.343 s, beyond the 100 ms budget and the one-second probe. Zero jobs were applied. The worker was joined afterward, and its result was marked `episode_ended`; it was not retroactively actuated.

This validates rejection and accounting of overruns, including a native solver. It does not compare full-task joint and frozen controllers under deadlines, prove all joint solves are too slow on every platform, or establish general superiority. A matched fresh-seed comparison with declared budgets/execution policies is still required.

The executor applies only the first position/gripper target returned by a solve, then holds that target until a new eligible result. It does not execute the old predicted horizon or optimized future gains while busy. Consequently, a larger compute budget alone does not preserve the same task pace. Latency compensation, trajectory execution during planning and a decoupled estimator are separately testable implementation choices rather than assumed capabilities.

## Verification and artifacts

The complete suite passed 135 tests, including offline recording/pause regressions and six deadline/scoring checks. Pure-clock tests check exact completion/age boundaries. Event-gated worker tests verify one in-flight solve, chronological observation catch-up and rejection of a late release. A paced-physics integration test checks progress despite a busy worker and unchanged grasp activation on rejected jobs. Endpoint tests distinguish physical success, numerical failure and deadline failure.

Full-state pose/contact reconstruction and every uninterrupted one-step physics transition replayed with zero maximum discrepancy in this runtime for all admitted full/short cases. Command boundaries preserved physical state. Replays are not perception/controller reruns or a cross-version determinism guarantee.

`results/deadline_admission_v1`, `results/deadline_admission_v2` and `results/deadline_admission_v3` preserve original source/config snapshots, compact logs, scores, replay audits and raw artifact checksums. Full MJB/NPZ blobs remain in ignored `outputs/runs/`; the compact Git archive is not a complete physics replay bundle without those indexed blobs. Version 1 retains the original development driver. Version 2 admits the reusable module and the expanded scorer. Version 3 records application after actuator/release assignment, checks timestamp ordering and is authoritative for application compliance. Post-hoc scoring/renderer changes are separately identified where applicable.

Audited 30 fps demonstration media show nominal version 1 and combined version 3 execution. They explicitly label asynchronous execution; the displayed loop poll/dispatch time is not the planner solve time. Planner latency is in `deadline_jobs.json` and episode scores. Media illustrate instrumentation and do not replace aggregate evidence.

## Next work

Add whole-arm geometric clearance analysis beyond contact events, matched common-model ablations, the information-choice task and statistically designed fresh-seed comparisons. Keep the current first-target/hold execution policy and known-delay assumptions explicit when interpreting any outcome.
