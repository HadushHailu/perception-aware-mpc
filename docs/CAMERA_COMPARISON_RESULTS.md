# Camera noise and dropout: completed pilot

39 episodes completed: 36 visual-policy trials across four sensing conditions and three matched seeds, plus three encoder-only references. All used 10 Hz control and the same scene, horizon, costs, and force settings. No numerical simulation failures occurred. The implementation tests passed (21 checks).

## Task and solver outcomes

Physical success requires completion, placement, and no recorded disallowed collision. Strict success additionally requires zero failed optimizer updates. Placement error alone does not imply success.

| Sensing condition | Method | Physical successes | Strict successes | Collision trials | Mean placement error | Total failed updates |
|---|---|---:|---:|---:|---:|---:|
| nominal_sensing | Visual deterministic | 3/3 | 3/3 | 0/3 | 3.99 mm | 0 |
| nominal_sensing | Fixed uncertainty | 3/3 | 3/3 | 0/3 | 7.73 mm | 0 |
| nominal_sensing | Adaptive uncertainty | 3/3 | 3/3 | 0/3 | 7.63 mm | 0 |
| noise_only | Visual deterministic | 3/3 | 3/3 | 0/3 | 3.98 mm | 0 |
| noise_only | Fixed uncertainty | 3/3 | 3/3 | 0/3 | 7.72 mm | 0 |
| noise_only | Adaptive uncertainty | 3/3 | 3/3 | 0/3 | 7.88 mm | 0 |
| dropout_only | Visual deterministic | 3/3 | 2/3 | 0/3 | 3.98 mm | 5 |
| dropout_only | Fixed uncertainty | 3/3 | 3/3 | 0/3 | 7.73 mm | 0 |
| dropout_only | Adaptive uncertainty | 3/3 | 3/3 | 0/3 | 7.69 mm | 0 |
| noise_and_dropout | Visual deterministic | 2/3 | 0/3 | 1/3 | 3.98 mm | 5 |
| noise_and_dropout | Fixed uncertainty | 2/3 | 1/3 | 1/3 | 7.72 mm | 4 |
| noise_and_dropout | Adaptive uncertainty | 2/3 | 0/3 | 1/3 | 7.64 mm | 4 |
| encoder_reference | Encoder reference | 3/3 | 3/3 | 0/3 | 2.23 mm | 0 |

## Temporary tracking errors

This post hoc exploratory analysis evaluates actual held-object position against the common trajectory reference. It was added after observing the first dropout runs; it did not change the controller or the primary task/solver outcomes. Values below are means of per-seed RMSE over 4–7 seconds.

| Sensing condition | Visual deterministic | Fixed uncertainty | Adaptive uncertainty |
|---|---:|---:|---:|
| nominal_sensing | 13.8 mm | 13.8 mm | 14.0 mm |
| noise_only | 26.4 mm | 26.4 mm | 28.8 mm |
| dropout_only | 154.8 mm | 109.5 mm | 111.2 mm |
| noise_and_dropout | 392.3 mm | 375.2 mm | 197.4 mm |

## Supported interpretation

- Noise alone worsened perception accuracy, but all three methods recovered and completed all trials without recorded collisions or failed solves.
- Dropout alone produced large temporary excursions. Visual deterministic MPC had five failed optimizer updates across three trials; both uncertainty-aware methods had none. All three methods ultimately passed the physical task in all dropout-only trials.
- Combined noise/dropout caused one collision trial per method. Adaptive uncertainty reduced average stress-interval tracking RMSE substantially, but did not reduce the observed collision count. Different methods collided on different seeds.
- A small final placement error hid earlier collisions and large trajectory deviations. Time-resolved errors, contact history, and solver status are necessary evaluation outcomes.
- The approximate covariance/feedback model and frozen tightening are insufficient for a safety claim. Enlarged margins did not reliably prevent collision. Three seeds are a diagnostic pilot, not evidence of statistical significance or a verified chance-constraint violation rate.
- Encoder-only MPC passed all three references with about 2.23 mm mean placement error. Its known ideal grasp makes vision redundant; it cannot serve as evidence that cameras are intrinsically harmful or that the visual methods improve on PAS-MPC. A genuinely partially observed task and a faithful PAS-MPC baseline remain necessary.

## Evidence and next diagnostic

Full per-run data, configurations, source hashes, contact events, covariance/trajectory logs, summaries, and comparison plots are under `outputs/camera_failure_study`. `CAMERA_COMPARISON_SPEC.md` records the protocol. No gains were retuned after observing failures.

The next engineering diagnostic is to validate the motion/estimation predictor during dropout and define an explicit missing-observation fallback or trajectory slowdown/replanning rule. That change should be tested as a new version against these frozen results, including collision and solver outcomes.
