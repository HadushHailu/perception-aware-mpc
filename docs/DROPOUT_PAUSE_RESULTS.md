# Improvement 1: observation-loss pause results

Only observation-loss behavior changed. Estimator, MPC weights, horizon, covariance
model, noise schedule, force sequence, and 16-second timeout were retained. See
`DROPOUT_PAUSE_SPEC.md` for the implementation and accounting.

Paired combined-stress results: development seeds 7–9, common 10 Hz control.

| Metric | Original adaptive MPC | With observation-loss pause |
|---|---:|---:|
| Physical task successes | 2/3 | 3/3 |
| Strict successes (no collision or failed solve) | 0/3 | 3/3 |
| Collision trials | 1/3 | 0/3 |
| Total failed optimizer updates | 4 | 0 |
| Mean placement XY error | 7.64 mm | 4.93 mm |
| Task duration | 14.0 s | 15.4 s |
| Intentional hold updates per trial | 0 | 14 |

Intentional holds are separate from optimizer solves, not counted as successful
solves. New episodes had 140 actual optimizations plus 14 hold updates. Release
was delayed with task progress. Covariance continued growing during missing
observations; simulator truth did not fill the measurement gap.

Nominal-sensing regression, seed 7: no holds, 14-second duration, zero collisions
or failed solves, and exactly the same 4.955769 mm placement error as the original
adaptive MPC.

All 25 implementation checks passed, including delayed release, real-time
covariance growth during a hold, consecutive-frame reacquisition, and unsuccessful
timeout under permanent observation loss. Baseline result hashes and paired
task/sensor/NMPC/risk configurations were verified unchanged. The archived original
study code matches its recorded source hashes.

This is a useful first engineering improvement, not a statistical safety guarantee
or PAS-MPC comparison. These seeds were already used for development, and the
benefit includes deliberately accepting a longer task duration. The imperfect
prediction model during dropout is unchanged; holding prevents its extrapolated
mean from driving motion while both cameras are absent.

Next small validation: use fresh seeds and different dropout durations with this
implementation and its three-frame reacquisition threshold frozen. No further
controller changes were made in this ablation.
