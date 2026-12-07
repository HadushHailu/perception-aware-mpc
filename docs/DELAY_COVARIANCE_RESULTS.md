# Delay-aware covariance results v1

The forecast now preserves capture-to-delivery correlations within the 3D position
output-feedback surrogate. The filter is unchanged; both paired treatments use
capture-time replay. Public expected delay is 0 or 0.3 s; actual camera delay is
0.3 s for both. No controller weights were tuned. See `DELAY_COVARIANCE_SPEC.md`.

42 checks passed, including zero-delay equivalence, correct delayed feedback timing,
Monte Carlo covariance agreement, covariance sensitivities and the joint objective
and constraint gradients with delayed covariance.

| Condition | Forecast | Strict / physical success | Collision trials | Failed optimizer updates | Mean final XY error (mm) |
|---|---|---:|---:|---:|---:|
| delay_only | fresh_prediction | 0/2 / 0/2 | 2/2 | 114 | 340.39 |
| delay_only | delayed_prediction | 0/2 / 0/2 | 2/2 | 60 | 172.43 |
| delay_noise_dropout | fresh_prediction | 0/2 / 0/2 | 2/2 | 40 | 162.83 |
| delay_noise_dropout | delayed_prediction | 0/2 / 0/2 | 2/2 | 53 | 90.97 |

All eight episodes still collided and failed physical success. Placement error
cannot establish improvement in task completion. In delay-only runs the failed
optimization count dropped from 42 to 29 (seed 7) and 72 to 31 (seed 10). With
noise and dropout it increased from 23 to 24 and 17 to 29. This is a mixed outcome,
not demonstrated delay robustness. The zero-expected-delay baselines exactly
reproduced placement error and failure counts of the previous replay study.

Delivery logs verified 300 ms measurement age. Forecast logs verified no future
measurement update for the first three prediction nodes, followed by deliveries
of capture nodes 0, 1 and 2. Replay reported no old, duplicate or invalid frames.
Current source hashes match the archived snapshot. Results use development seeds
7 and 10 and the same paired force disturbance; this is not a new validation set.

The eight episodes used the earlier adaptive pause controller with frozen
within-solve covariance. Joint mode is integrated and its derivatives tested.
A separate 0.7 s joint integration smoke run produced two accepted solves, zero
failed solves and correct delivery-node logs. Its timeout correctly counted as
unsuccessful. Mean solve time was about 2006 ms, so it is not a 10 Hz controller.
The paired delay-aware episode means were 109–121 ms and each missed deadlines.
Simulation does not advance while computing, so these are not real-time outcomes.

Limits: the initial queue of already-captured, undelivered frames is omitted.
The future model includes newly predicted captures only; it is not a full delayed
belief model or a safety guarantee. The mean estimator still extrapolates using
constant velocity, without commanded robot motion. Future unexpected dropouts are
not supplied to the controller. Covariance and tracking dynamics remain a linear
position surrogate with known gain. Synthetic poses, ideal grasp and partial
collision proxies remain. This does not reproduce or improve PAS-MPC as a claim.

Next research step: separately test action-conditioned mean prediction and
a feasible recovery policy. Any such experiment needs a new frozen protocol.

Raw results: `outputs/delay_covariance_v1/results.json`.
Rerun: `OPENBLAS_NUM_THREADS=1 .venv/bin/python compare_delay_covariance.py`.
