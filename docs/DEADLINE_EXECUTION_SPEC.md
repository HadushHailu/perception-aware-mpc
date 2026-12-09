# Common episode scoring and asynchronous deadline execution

Status: engineering implementation/admission, not a frozen fresh-seed controller comparison. Offline execution remains the default. Supported deadline adapters are scripted, encoder NMPC, grasp Gaussian CC-NMPC, joint task-space belief NMPC and the published OF-SMPC adaptation. Other recovery controllers require separate admission.

## Execution contract

`--deadline-config configs/deadline_execution_config.json` enables one persistent planning thread and at most one in-flight solve. A timestamped encoder/observation snapshot is submitted at a control tick. The plant advances at 2 ms physics with wall-clock pacing while the worker solves. Results are polled at control ticks; even a very fast result is first applied at a subsequent tick, creating a common sampled-actuation delay. The original position/gripper target is held at startup.

A result can change actuators only if it completes within `budget_s`, its wall-clock snapshot age at collection is at most `max_plan_age_s`, the solver accepted it, the controller has not terminated, and both its observation state and the current camera pause state permit motion. Numerical rejection, late completion, stale snapshots, dropout and incomplete/exceptional jobs retain the previous applied position/gripper target. They do not advance task progress or release. A hold is an experimental fallback, not a certified physical stop.

The 100 ms completion budget and default 120 ms maximum snapshot age are different quantities. Completion eligibility is checked against actual monotonic time, not a simulated/fabricated solve time. Actual application is timestamped after writing controls/release state, separately from result collection, with an explicit 2 ms software jitter tolerance for the application-compliance endpoint. This tolerance is configurable and must be held fixed for comparisons. Host scheduling lag is measured, not hidden; this Python/threaded software loop is not a hard real-time system.

No unbounded solve queue is allowed. While busy, the runner retains incoming encoder and pose-observation updates for chronological estimator catch-up. Before the next optimization the worker processes older updates without running extra optimizations, then plans from the newest snapshot. Capture timestamps and corresponding encoder FK are retained, so delayed frames are not relabeled as current measurements. Observation-pause/reacquisition state and applied reference/phase/command are supplied by the actuator-side execution history. The worker never reads plant truth or future fault schedules.

Commands are not silently rebased to a later plant state or corrected with simulator truth. The common one-tick actuation delay is therefore part of the evaluated implementation; an explicit latency-compensated predictor would be a separate ablation.

Estimator updates are delayed by a busy planning worker in this initial shared-thread architecture; they are not an independent real-time estimator service. This is part of the declared end-to-end implementation and must not be mistaken for an isolated comparison of planners behind a zero-latency estimator. Returned filter estimates are timestamped. NEES/RMSE evaluation compares each returned estimate once with evaluator truth at that estimate's snapshot time, not with a later plant state. A future decoupled-estimator regime needs separate design/admission.

Backend/JIT construction occurs before the paced clock begins, as in the offline experiments. Startup cost remains in backend metadata. After the physical episode ends, the runner joins its one outstanding worker and labels the result `episode_ended`; it never retroactively applies it. Shutdown wait is reported separately and can extend process runtime beyond the physical episode. Threads cannot forcibly cancel native numerical code; use bounded numerical solvers, and treat process-isolated cancellation as a separate extension.

## Logs and score

Every new episode writes `episode_score.json`; `python -m perception_mpc.analysis.episode_score EPISODE` recomputes the same score for compatible old episodes without altering their files.

- `physical_task_success`: completed, placed, collision free, and valid passage where required.
- `optimizer_reliability_success`: physical success plus zero rejected optimizations, distinct from physical outcome.
- `deadline_compliant_task_success`: in deadline mode only, physical success plus zero job deadline misses, stale-plan rejections and applied-result deadline misses.
- `offline_compute_budget_compliant_task_success`: in offline mode only, physical success plus all measured main-loop updates within the command period. This is not real-time execution evidence.

The nonapplicable timing endpoint is `null`, not a fabricated success. Additional fields include optimizer/loop/job-latency median, p95/p99/max, forbidden contacts, penetration, placement error, observation holds and execution outcomes. Job timing includes dispatch-to-completion latency (injected delay/catch-up included); worker command time is also separate. Main-loop update time in asynchronous mode is dispatch/poll work, not solver runtime.

Deadline episodes also write `deadline_jobs.json`, `execution.json` and the actual `deadline_config.json`. These identify each job's snapshot/reference time, dispatch/completion/collection, acceptance outcome, buffered update count, actual application age, numerical validity and deadline result. Candidate optimizer acceptance does not imply that execution applied that plan. Parent-side pause logs track actual observation arrivals even while the worker is busy.

`injected_delay_s` is an engineering-test parameter, applied inside the real worker wall time. It is not a sensing delay, not a controller optimization setting and must remain zero for ordinary controller timing comparisons.

## Use and admission

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.simulation.experiment \
  --controller belief-grasp-directional --grasp-seed 901 --record \
  --deadline-config configs/deadline_execution_config.json \
  --output outputs/runs/my_deadline_episode
```

This CLI example uses the normal task configuration, not the passage-study protocol. A retired-seed admission runner supplies the passage configuration explicitly. Choose fresh output directories. Full-state replay remains available; rendered labels distinguish asynchronous deadline execution from solver-paused offline physics. Neither replay mode is hardware footage.

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.experiments.validate_deadline \
  --output outputs/runs/my_deadline_admission
```

`--skip-joint-probe` omits the native joint-solver compilation/probe. The full nominal/combined cases use Gaussian CC-NMPC; injected-overrun and native joint cases are only one-second scheduler probes and are not comparable placement trials. The published adaptation has an available execution interface but has not yet received a full deadline admission in this study.

Admission requires deterministic pure-clock deadline/age boundary checks, single-worker buffering/catch-up tests, rejected late-release tests, and a paced-physics integration test with deliberately overdue planning. The offline recording and pause tests must still pass. Full nominal/combined retired episodes establish integration behavior; they are not independent new performance evidence. Any numerical or task failure remains in the admission archive.

## Timing correction record

Versions 1/2 of engineering admission stamped the field called application time
at result collection, before the actuator write. Version 3 moves that stamp to
a callback after `d.ctrl`/release assignment and verifies collection <= actual
application ordering. Original raw logs remain intact with correction notes;
use version 3 for application-deadline conclusions. This did not change the
late-solve admission test or reinterpret short probes as full tasks.
