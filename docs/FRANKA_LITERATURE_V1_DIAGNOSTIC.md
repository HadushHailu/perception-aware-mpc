# Franka literature transfer: incomplete setup diagnostic

Status: interrupted before a complete paired benchmark. This experiment does not
establish that directional MPC outperforms the published reference.

The main-paper benchmark should use our shared Franka manipulation task. The
Messerer output-feedback controller is a published formulation adapted to this
task; its original mobile-robot reproduction remains separate. The task,
information, deliberate modeling differences and numerical checks are specified
in [FRANKA_LITERATURE_SPEC.md](FRANKA_LITERATURE_SPEC.md).

The frozen pilot planned 12 episodes: two controllers, three paired seeds, and
nominal/combined-fault conditions at a 180 mm passage. The retired-seed admission
check passed all five commands, including convergence, feasibility and covariance
checks. This short check did not validate a full reference episode.

Only two nominal directional episodes completed before interruption:

| Grasp seed | Strict task success | Observed collision | XY placement error | Mean logged solve time |
| --- | --- | --- | --- | --- |
| 1601 | Yes | No | 8.080 mm | 39.399 ms |
| 1603 | Yes | No | 2.855 mm | 36.627 ms |

Both traversed the passage and had no final optimizer rejection or logged full
update overrun. These are a partial subset, not a success-rate estimate for the
planned cohort. Simulation pauses during computation.

Three nominal reference episodes started and were interrupted; none produced a
complete task outcome. Two worker logs reached update 30 with
`Maximum_Iterations_Exceeded` at 400 iterations, taking 392.488 s and 391.141 s
for the respective solves. The other worker last logged update 25 before
interruption. Earlier accepted solves also took several seconds. The current
reference transfer therefore needs numerical investigation before a credible
full-task comparison. This observation concerns this implementation and task,
not the general performance of the published method.

Seven cases were not attempted. Neither these cases nor interrupted reference
episodes count as controller task failures. No combined-fault result or paired
controller outcome is available. The run was manually stopped before its
predeclared worker timeout; it is archived as a setup diagnostic. All worker
processes were verified exited. A brief debugger attach to one worker yielded no
useful symbolic stack and slightly perturbed wall-clock timing.

The complete raw partial pilot, frozen source/configuration, retired-seed
precheck, per-case status, source-hash verification and archive hashes are in
[the diagnostic archive](../results/franka_literature_setup_diagnostic_v1/STATUS.json).
The archived `pilot/report.json` contains only the two completed cases; consult
`STATUS.json` before interpreting it. Original results have not been overwritten.

Next: diagnose convergence on retired development seeds, validate at least one
complete nominal reference task, then freeze a new study version using fresh
paired seeds. Report physical outcomes, strict acceptance and computation time;
retain the differences in risk semantics and future-sensing assumptions. Do not
claim SOTA superiority from this incomplete transfer.
