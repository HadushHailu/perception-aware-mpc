# Four-estimator implementation and engineering qualification

The common interface, development-fitted fixed reference and linear VB-AKF are
implemented. Nineteen targeted tests, a bounded synthetic qualification, and
replay of saved stationary Franka camera streams pass. No manipulation episodes,
MPC calls or parameter searches were run at this milestone. The subsequent
[frozen estimator evaluation](COVARIANCE_ESTIMATOR_STUDY_V2_RESULTS.md) is now
complete; the qualification data below remain separate development evidence.

## Interface and attribution

[calibration_estimators.py](../perception_mpc/estimation/calibration_estimators.py)
provides `CalibrationEstimator.step(time_s, measurements)`. All methods receive
identical synchronized 3D grasp-frame measurements and nominal covariances.
Captured camera extrinsics and encoder tool transforms supply the camera adapter.
There is no state truth or hidden fault schedule in estimator inputs.

| ID | Implementation | Estimated noise parameters |
| --- | --- | --- |
| F-N | Existing held-grasp Kalman predictor with nominal R | None |
| F-D | Same predictor with development-fitted R multiplier | One fixed value; never refitted online |
| A-P | Existing paired-camera EWMA | One shared multiplier; rate 0.2, bounds [1,100] |
| A-VB | Linear VB-AKF with a whitening/camera adapter | Three variance channels per camera, six total |

State priors and process diffusion are shared. Invalid covariance, duplicate
camera and timestamp checks precede state mutation. Delay and out-of-order
captures are rejected. Existing fixed/adaptive predictor results are preserved
on identical input batches. Controller code is unchanged.

F-D fits one scalar from separate development camera pairs, without state
labels, using equal weight per available pair. Development and qualification
seeds are disjoint and must be retired from fresh study evaluation.

VB follows equations 7-8 and Algorithm 1 of
[Särkkä and Nummenmaa (2009)](https://users.aalto.fi/~ssarkka/pub/vb-akf-ieee.pdf).
Its effective noise is beta/alpha, the inverse expected precision, rather than
the inverse-Gamma variance mean. Iterations use the same state prior and
increment shape once per capture. Example parameters are used without searching:
rho=1-exp(-4) per 100 ms, two iterations, alpha0=beta0=1 in normalized channels.

Our adapter whitens supplied nominal covariance and stacks available channels.
Missing cameras get no likelihood update; all noise priors forget with elapsed
time. State covariance propagates with Q during outages. No scalar clipping is
added to VB. Six channel variances versus A-P's one scalar is an explicit model
difference, not a scalar-only ablation.

This is an independently written equation implementation. No author demo code
was copied; its license remains unverified. It is not a reproduction of the
published benchmark. Whitening, camera registration and missing-channel handling
are our interface adaptations.

## Predeclared qualification and results

The [qualification configuration](../configs/covariance_estimator_qualification_v1.json)
was saved before execution: twelve development streams (four seed blocks over
three conditions), 64 independent nominal streams, and two fault-interface
streams on retired seed 1001. Streams last twelve seconds at 100 ms intervals.
The nominal covariance is fixed and the simulated random-walk Q matches the
filter. There are 264 filter evaluations, separate from the proposed study.
The development fit uses 1,392 pairs and gives variance multiplier **3.2327**.

Nominal scores below use one final posterior per independent seed:

| Estimator | Nominal 95% coverage | Position RMSE | Mean NEES | Update p95 |
| --- | --- | --- | --- | --- |
| F-N | 62/64 (96.9%) | 1.268 mm | 2.583 | 0.202 ms |
| F-D | 63/64 (98.4%) | 1.440 mm | 1.792 | 0.192 ms |
| A-P | 62/64 (96.9%) | 1.279 mm | 2.463 | 0.213 ms |
| A-VB | 62/64 (96.9%) | 1.273 mm | 2.602 | 0.345 ms |

These are development checks, not a ranking or calibration certificate. The
exact 99% interval for 62/64 is approximately 86.3%-99.8%. The
[complete report](../results/covariance_estimator_qualification_v1/report.json)
includes 50%/80% coverage and exact intervals. The known-R reference's
predeclared binomial sanity check passes. Other methods' performance does not
control qualification or trigger tuning.

The mixture-fitted fixed reference is conservative under nominal sensing: its
nominal 50% region contains 48/64 cases (75%). This illustrates the need to
interpret coverage with uncertainty size. It does not establish fault tolerance
or manipulation behavior.

All covariances stay positive definite. The independently hand-derived scalar
fixture agrees within 5.56e-17. Every method propagates Q through twelve missing
S2 captures, leaves its unobserved mean unchanged, and receives observations at
6.2 s. The largest outage covariance discrepancy is 1.70e-21. Tests additionally
cover whitening against an independent information-form update, partial cameras,
forgetting, permutation, legacy parity and innovation-score timing.

Timing includes common-interface validation/diagnostics on this host, excludes
robot control and images, and is not an end-to-end real-time claim.

## Saved Franka camera replay and information timing

The [adapter replay](../results/covariance_setup_estimator_replay_v1/report.json)
reuses three frozen-pose streams: twelve estimator replays, 1,440 updates, and
no new sensing or robot motion. Encoder-only Franka forward kinematics supplies
tool transforms. Frozen object truth is read separately for scoring. Every
method finishes with finite estimates and positive covariance. S2 retains the
twelve missing captures and observation recovery. F-D reuses its separate
synthetic development fit rather than fitting this replay.

This is a stationary interface check. It does not test moving-arm model mismatch,
grasp-offset variation across independent trials or task completion.

Synthetic qualification uses nominal R fixed independently of the current
measurement, so its pre-adaptation innovation score has a pre-measurement noise
specification. The Franka adapter retains the controller's noise-shape evaluation
at the noisy measured position. Its logged NIS uses a **pre-adaptation scale
with a plug-in nominal R**, not an entirely pre-measurement covariance. Ordinary
chi-square consistency claims are not justified for that replay score. Freeze
this information convention and metric labels before confirmatory evaluation.

## Reproduce and next boundary

Run from the repository root, choosing new output directories:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.qualify_calibration_estimators \
  --output outputs/covariance_estimator_qualification_recheck

env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.analysis.replay_calibration_setup \
  outputs/covariance_calibration_setup_v1 \
  outputs/covariance_estimator_qualification_recheck \
  --output outputs/covariance_setup_estimator_replay_recheck
```

Replay requires the compiled model and observations from the
[Franka setup command](COVARIANCE_CALIBRATION_SETUP.md). Curated reports and
traces are in the linked result directories; hashes describe inputs at
generation. The original qualification preceded the separate replay module.

The subsequent version-2 protocol explicitly amended and completed the
four-estimator diagnostic. Full-task MPC admission and comparative manipulation
remain unperformed.
