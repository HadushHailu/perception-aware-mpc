# Synthetic information-choice development protocol

This follow-up tests whether candidate-dependent future sensing can matter in
our common-model comparison. It is exploratory development, not a held-out
performance test, a reproduction of a published task, or real image perception.

The same passage, initial state, reference, cost, risk allocation, estimator,
solver limits and six-stage (0.6 s) horizon apply to deterministic, frozen
Gaussian and joint belief MPC. Known camera latency is 0.3 s. Future captures
at steps 1–3 now arrive at prediction steps 4–6. Pending pre-horizon captures
remain uncredited in prediction. Execution is offline.

Both synthetic independent pose cameras have a public spatial quality map:

`variance_multiplier(x) = 1 + 24 * (1 - exp(-0.5*((x - 0.43)/0.025)^2))`.

This idealized lighting region is best near world x=0.43 m; quality decreases
smoothly away from it. It multiplies measurement covariance, not standard
deviation. Simulator generation, estimator nominal noise and joint future
information use the same map. The map is public; truth is used only to generate
and score observations. The estimator evaluates geometry at its noisy measured
pose, so its covariance remains approximate. Existing hidden noise/dropout
schedules are not supplied to the planner. Existing paired-camera scale
adaptation remains common to all methods. The delayed scenario initially
isolates known latency and spatial quality without extra scheduled faults.

The strip lies beside the common transfer reference x=0.40 m, inside the
0.18 m passage. It creates an available information gradient; it does not prove
that a useful safe detour exists or that the controller will exploit it. The
initial gate audits optimizer feasibility, contacts and posthoc whole-arm
clearance before a full development episode is admitted. Full episodes retain
all failures. No claim of joint benefit follows from a successful gate.

Primary development checks: realized position error/NEES during the held phase,
trajectory proximity to the quality strip, future information delivery, final
placement, contacts, whole-arm minimum clearance, rejection counts and solve
latency. At minimum compare all three methods on identical seeds. If all take
the same route or succeed equally, report that result; do not label this an
information-seeking success. A later no-future-information joint ablation is
required to attribute a route change to sensing rather than feedback gains.
Do not pool this six-stage study with prior three-stage timing/results.

Development seeds 74001/84001 are reserved for this task; these are not held-out
confirmation seeds. Retired gate seeds remain 901/1001. Defaults and archived
configurations have no quality lane and preserve previous behavior.
