# Patil reconstruction: closed-loop validation

Latest follow-up: [sampled-branch closed-loop revalidation](PATIL_CLOSED_LOOP_REVALIDATION.md).
Both replacement-solver initial plans failed before actuation. This page
preserves the earlier solver's two-case results.

Follow-up: [saved-plan convergence diagnosis and scripted sensing check](PATIL_MECHANISM_DIAGNOSTIC.md).
The failure replays exactly, the non-detection/dropout mechanism check passes,
and a trust-region stopping-rule weakness remains unresolved. No new robot
episodes were run in that follow-up.

**8 December 2026 — partial pass.** The fixed-camera case completed and met its
declared reaching tolerance. The rotating-camera case stopped on the second
planning call. The reference remains unadmitted for comparison or Franka transfer.

This follows the [geometry/optimizer milestone](PATIL_RECONSTRUCTION_RESULTS.md).
The [post-repair protocol](../configs/patil_closed_loop_validation_v1.json) was
frozen before execution and references the unchanged
[reconstruction settings](../configs/patil_2014_reconstruction_v1.json) by SHA-256.
Exactly two cases were attempted, using the existing engineering seeds. These
are reused development cases, not independent performance samples. There were
no retries, changed parameters or extra full episodes after seeing the outcomes.

## Results

| Case | Applied steps | Outcome | True tip-to-object error at stop | Camera detections | Informative negative updates |
| --- | --- | --- | --- | --- | --- |
| Fixed camera | 12/12 | Complete, reaching criterion passed | 25.90 mm | 11 | 0 |
| Rotating camera | 1/12 | Stopped: SQP iteration limit | 269.76 mm; incomplete task | 1 | 0 |

The reaching tolerance was **40 mm**, fixed in the original reconstruction.
It is not the Franka precision-placement criterion. The fixed case covered
3.0 simulated seconds; its object mean error decreased from 98.49 to 10.09 mm,
and posterior object covariance trace from 0.0288 to 7.2544e-5 m².
This shows one working closed-loop engineering example, not robustness,
calibration, a success-rate estimate or superiority over another controller.

The fixed case had one geometric non-detection at the last frame. Its estimated
object was also outside the expected sensing region, so the update correctly did
not apply informative-negative-observation truncation. The rotating case had
one detection before stopping. **Neither trajectory exercised an informative
non-detection update.** That mechanism is covered by component tests and remains
an open closed-loop coverage item.

## Rotating-camera failure

The first 12-interval plan was accepted and its first action applied. After the
noisy measurement, the remaining horizon shrank to 11 intervals. The next solve
converged at visibility slopes 1, 3 and 9, then reached the predeclared **40 SQP
iterations at slope 27**. Planning took 6.79 s, below the 60 s wall cap; this was
an iteration-limit stop rather than a wall-time stop.

The final candidate was feasible, but it had not met the configured convergence
criteria. The runner rejected it and applied no second command. At the last
iteration, predicted merit reduction was 3.31e-7 (threshold 1e-7) and step infinity
norm 5.57e-4 rad/s (threshold 1e-4). These logs identify the next diagnostic input;
they do not justify increasing limits or accepting the unfinished candidate.
No optimizer or plant replay was performed to repair this new failure here.

## Offline integrity checks

The [audit](../perception_mpc/analysis/audit_patil_closed_loop.py) independently
reconstructs the process and sensor random streams and checks every applied
command, posterior and future covariance against the recorded data. It never
calls the optimizer or advances a new plant.

Both traces passed their integrity checks, including:

- Only accepted plans actuated, and each applied command matched the plan's first
  action. The rejected rotating-camera replan did not actuate.
- Remaining-horizon dimensions and warm starts matched the previous plan with
  its first action removed. No interval was appended.
- Logged plant states and noisy observations matched the frozen model and draws.
  Missing object observations were JSON nulls, never fabricated zero poses.
- Posterior measurement updates and every logged future covariance matched an
  independent information-form calculation. Scalar truncation replay uses SciPy
  moments if the branch is encountered; it was not exercised in these runs.
- Covariances stayed symmetric and positive semidefinite. Minimum recorded full
  covariance eigenvalues were 2.5871e-5 and 7.0060e-5 for fixed and rotating cases.
- Every applied plan passed joint, actuator and terminal-mean checks; maximum
  logged plan-constraint violation was zero. Completion and final error were
  recomputed from evaluator truth rather than trusted from success labels.

There are **31 passing targeted tests**: the previous 27 plus four offline-audit
regressions. The new tests reject altered commands/warm starts, modified sensor
data, invalid covariances and fabricated success on an incomplete trace. Their
two-step fixture is a saved-log prefix, not another simulated episode.

The [raw and derived archive](../results/patil_closed_loop_validation_v1/summary.json)
contains source/config snapshots, all plans, observations, applied actions,
posteriors, separate evaluator truth, audit results and checksums. The original
controller and base configuration hashes match the accepted initial-plan replay;
the runner only gained protocol checks and additional logging.

## Recorded evidence

[MP4 recording](../results/patil_closed_loop_validation_v1/closed_loop_recording.mp4)
shows the sampled actual states, not the earlier predicted open-loop trajectory.
The rotating arm remains at its last recorded state after stopping. Playback is
0.5× simulation speed, with initial/final holds. Optimization pauses the plant
clock; this is not a wall-clock real-time experiment.

![Recorded trajectories](../results/patil_closed_loop_validation_v1/recorded_trajectories.png)

![Recorded errors and covariance](../results/patil_closed_loop_validation_v1/uncertainty_and_errors.png)

Green visibility and orange object truth in the drawings are evaluator views.
They were not provided to the planner. The blue contour is the model's Gaussian
95% contour, not an empirical coverage guarantee. This is planar kinematic
reaching with synthetic observations, without a physical grasp, MuJoCo contacts
or a collision-risk certificate.

## Reproduction and next work

The archived sources reproduce these two cases. The command used was:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.validate_patil_reconstruction \
  --closed-loop-protocol configs/patil_closed_loop_validation_v1.json \
  --output outputs/runs/patil_closed_loop_validation_v1
```

Output directories cannot be overwritten. Analysis and rendering are separate:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.analysis.audit_patil_closed_loop \
  --run outputs/runs/patil_closed_loop_validation_v1
MPLCONFIGDIR=/tmp/patil-closed-loop-mpl python3 \
  -m perception_mpc.analysis.plot_patil_closed_loop \
  --run outputs/runs/patil_closed_loop_validation_v1
```

Next, inspect the saved rotating-camera replan's convergence and visibility
derivatives, and define a bounded mechanism check that exercises informative
non-detection. Finish native behavior and reconstruction-fidelity review before
Franka adaptation. Exact author parameters remain unrecovered, the independent
Gaussian CC-MPC reference role remains open, and no comparative batch is admitted.
