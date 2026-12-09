# Synthetic information-choice development results

The longer-horizon implementation works, but this pilot is not an admitted
benchmark for demonstrating an information-seeking advantage. Joint belief MPC
terminated on its solver CPU limit; the two completed trajectories had small
hand–wall overlaps. These failures are retained, with no post-result tuning or
seed replacement.

## Implemented and checked

The common horizon is six 0.1 s stages. With known 0.3 s camera latency, captures
1–3 arrive at stages 4–6. A smooth public synthetic spatial-quality lane affects
both independent pose cameras, the estimator's geometric noise assumption and
the planner's future precision. The shared paired-camera variance adaptation
remains enabled. The delay-only scenario isolates this sensing geometry from
scheduled extra noise/dropout. This is an idealized pose-observation model,
not RGB-D image inference or occlusion simulation.

Four mechanism tests check numeric/symbolic map parity and finite derivatives,
realized noise and public covariance scaling, delayed covariance updates within
the extended horizon, and frozen/joint forecast equality at the common anchor.

## Paired full task: development seeds 74001 / 84001

| Controller | Contact-threshold task success | Final XY error (mm) | Sampled whole-arm minimum (mm) | Rejected updates | Mean optimizer update (ms) |
| --- | --- | --- | --- | --- | --- |
| Deterministic | yes | 6.901 | −0.208 | 0 | 43.74 |
| Frozen Gaussian | yes | 9.485 | −0.210 | 0 | 62.30 |
| Joint belief | no | 387.324 (incomplete) | 54.166 (incomplete) | 3 | 4582.83 |

All three fail the stricter combined endpoint requiring task completion and
nonnegative sampled whole-arm clearance. The joint run's positive minimum is
from an aborted trajectory, so it is not evidence of safer completed transport.
This is one exploratory paired seed, not statistical evidence of superiority.
Timing is offline and specific to this implementation/machine; it is not a
real-time deadline experiment or a general complexity result.

The final three joint updates returned `Maximum_CpuTime_Exceeded` at reference
times 2.5, 2.6 and 2.7 s. The existing rejection guard then terminated execution.
Wall solve times (5.63, 5.56 and 5.38 s) may exceed the 5 s CPU limit. The initial
short gate passed for all methods, but covers initialization rather than the
full transfer. It cannot admit this task as safe or numerically reliable.

## Why the contact score and geometry audit differ

The pre-existing event score ignores penetrations smaller than its declared
0.5 mm tolerance. The approximately 0.21 mm overlaps therefore do not trigger
its collision flag. They are real contacts, not missing physics records:
replay at the minimum has the same signed contact distance, and an independent
separating-axis test of the transformed convex hand mesh against the wall box
confirms intersection (minimum projection overlap 0.207598 and 0.210498 mm).
The archive preserves the original score and adds a stricter geometric endpoint;
it does not silently rewrite previous success definitions.

Both completed minima occur at 3.462 s, hand against `wall_left_geom`. The
planning model's hand sphere is a proxy rather than a conservative certificate
for the complete collision mesh. This setup needs a more conservative gripper
collision constraint and full-transfer geometric admission before wider testing.

## Sensing behavior and interpretation

The deterministic and frozen Gaussian completed paths are effectively the same.
Their mean transfer variance multiplier is 16.98, with 22.5% of transfer samples
within one quality-lane width. Their held-phase position RMS errors are 6.825
and 6.822 mm. Joint belief stops before reaching the better-sensing region; its
shorter-window RMS/NEES cannot be ranked against the completed episodes.
No useful information-seeking route has been demonstrated.

The next development order is: repair and verify the gripper geometry bound;
require a full-transfer retired-seed admission with nonnegative mesh clearance;
make the six-stage joint solver reliable within the common declared CPU budget;
then run joint-without-future-information and matched no-lane controls. Only
after those checks should we freeze a larger fresh-seed protocol, test extra
noise/dropout, and evaluate whether sensing-aware motion brings practical value.
A route change alone would not establish its cause because joint MPC also
optimizes feedback gains.

## Provenance and reproduction

- Protocol: [INFORMATION_CHOICE_SPEC.md](INFORMATION_CHOICE_SPEC.md).
- Config: `configs/information_choice_development_config.json`.
- Raw gate-only attempt: `outputs/runs/information_choice_development_v1`;
  three gates passed, no full tasks. A fourth mechanism test and the posthoc
  analysis module were added before the subsequent source snapshot.
- Raw completed study: `outputs/runs/information_choice_development_v2`;
  repeated three gates plus three full trials, all retained.
- Compact archive: `results/information_choice_development_v2`; immutable
  source snapshot/config, timing logs, original scores, stricter posthoc endpoint,
  independent geometry audit, figure, replay/interface/mechanism audits and
  hashes indexing large raw artifacts. A separate gate-only archive preserves v1.
- Pre-use manifest audit found no earlier use of development seeds 74001/84001
  among 70 checked prior manifest files. This is not a preregistered holdout.

Run with the benchmark venv and one BLAS/OpenMP thread:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
 .venv-franka-benchmark/bin/python -m perception_mpc.experiments.compare_common_model \
 --settings configs/information_choice_development_config.json \
 --output outputs/runs/CHOOSE_A_NEW_DIRECTORY
```

Posthoc: `python -m perception_mpc.analysis.analyze_information_choice STUDY`.
The archived finalization script adds the stricter geometric endpoint; the
independent SAT and plotting scripts are also preserved. Do not pool these
six-stage results with previous three-stage pilot results.
