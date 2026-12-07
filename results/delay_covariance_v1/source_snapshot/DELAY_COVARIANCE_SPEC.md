# Delay-aware MPC covariance pilot v1

Predeclared comparison: eight episodes, two scenarios (300 ms camera delay alone,
or with 6x noise standard deviation during 4–7 s and missing captures during
5–6.2 s), seeds 7 and 10 with force seeds 91 and 94. Both treatments use capture-time
filter replay, the adaptive pause controller, 10 Hz control and existing weights.
Only risk setting `expected_camera_delay_s` differs: 0 versus 0.3. Both retain
the same physical camera delay of 0.3 s. No tuning during or after the runs.

This isolates a change to the covariance forecast rather than changing the mean
estimator or jointly changing perception cost weights. The forecast is integrated
in joint and frozen-joint modes too; analytical joint derivatives are tested, but
these eight physical episodes use the earlier `belief-paused` controller.

The expected latency is a public controller assumption (not learned and not read
from the hidden simulator delay). Delivery occurs at the first prediction tick
at or after capture plus expected latency. The position error model banks errors
at future captures and their cross covariance with current tracking and estimation
errors. Tracking evolves under the same feedback gain and shared process noise as
before. At delivery, the current and historical estimation errors update using
their correlation with the captured error; physical tracking error does not
instantly shrink. Its covariance changes later through feedback.

The first capture in the forecast is at t+dt. Frames already in flight at t are
omitted; this truncates the pipeline and can miss information that would arrive
earlier. This is not a complete delayed-belief model or a guaranteed conservative
safety bound for the real robot. Actual estimation still uses capture-time replay.
Future camera quality is predicted at capture time; unexpected future dropout is
not supplied to the policy. Current position process model, fixed gain, isotropic
camera covariance and independent views remain approximations. No action-conditioned
mean estimator has been added by this change.

The covariance bank and its action sensitivities are propagated during joint
candidate evaluation. For zero expected delay the existing zero-delay implementation
is retained. Tests check equality to the previous recursion, delivery and feedback
timing, Monte Carlo covariance agreement and numerical gradient agreement.

Report task and strict success, collision trials, optimizer failures, final XY
placement error, estimation RMSE and compute time. Intentional pauses are not
failed optimizations. Runtime does not advance simulated physics. The original
delay pilot source and outputs remain archived. These are reused development
seeds, synthetic poses, an ideal known grasp and partial collision proxies; no
PAS-MPC superiority, real-time or real-robot safety claim follows.
