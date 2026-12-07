# Timestamped camera delay pilot v1

Protocol fixed before runs: two paired seeds (7 and 10), two sensing scenarios,
and two timestamp treatments, eight episodes total. Both treatments use the same
adaptive, covariance-tightened MPC with observation-loss pause, 10 Hz control,
three-frame reacquisition, existing weights and 16 s timeout. No parameter search.

Both cameras capture at control ticks and deliver after a constant 300 ms.
Capture timestamps and capture-time camera extrinsics are retained. Missing
captures remain missing when their delivery time arrives. Queue delivery occurs
at the first control tick at or after its scheduled delivery. This is processing
latency, not artificially shifted current-state noise.

Scenarios: delay with ordinary sensor noise, and delay plus 6x measurement
standard deviation during 4–7 s plus both cameras missing during 5–6.2 s.
Both retain the existing 2 N force disturbance during 3–8 s, paired force seeds
91 and 94. Seeds have been used during earlier development; these are pilot
comparisons, not an independent validation dataset.

Arrival treatment applies each observation to the current filter state, ignoring
age. Replay treatment applies it at capture time, then replays the complete
filter (including adaptive scales) and prediction ticks to the present, with a
1 s history. Replay preserves prediction boundaries of the discrete process
model. Older, duplicate, future and unsynchronized observations are rejected
and counted. Current implementation assumes synchronized control/camera ticks;
it does not yet support arbitrary asynchronous timestamps, jitter, or packet
reordering in the simulator. Neither treatment receives hidden noise/dropout
schedules or true state. The controller uses timestamps, not the hidden delay
value, to perform replay; that setting only enables replay for this experiment.

Report strict and physical success, collisions, failed optimizations, placement
error, current-time estimation RMSE, duration, pause updates and compute time.
Strict success includes no optimizer failures. Delivery logs verify actual ages.
Startup without delivered images pauses the reference; release waits for task
clock progression. Pause availability reflects arriving observations. The MPC
future covariance model still assumes future current-time observations and
does not explicitly forecast delivery queues; replay corrects current belief,
not this remaining prediction mismatch.

Synthetic pose sensing, known ideal initial grasp, simplified plant prediction,
partial collision proxies, no wall-clock solver integration, small sample and
no PAS-MPC reproduction limit the claims. No real-time or safety guarantee.
