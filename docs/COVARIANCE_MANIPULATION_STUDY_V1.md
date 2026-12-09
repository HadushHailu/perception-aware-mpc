# Fresh-seed covariance manipulation evaluation: frozen version 1

This protocol fixes the downstream evaluation after the twelve-case retired-
seed admission. The paper's primary calibration result remains the completed
300-seed estimator experiment. This study evaluates repeatability and practical
consequences on the admitted fixed-base Franka task. It does not introduce a
new estimator/controller or promise an improvement in manipulation.

## Matrix, pairing and execution

Use twenty independent grasp/sensor seed pairs, each repeated across D-F, D-A,
G-F and G-A under S0, S1 and S2: exactly 240 robot episodes. The preparer emits
every integer seed and every case before data collection. Grasp seeds are
770000000–770000019 and sensor seeds 770000100–770000119. The bootstrap uses
880000101. Seeds are selected without previewing their grasp offsets or outcomes.

Check recorded seed-bearing fields in JSON and compressed JSON history under
configs, results and all local outputs, including ignored directories. Save the
search method, matched-file hashes and any limitations. Unrecorded external
runs and implicit historical ranges cannot be certified by this search.
Creating this freeze reserves the seeds; a duplicate freeze is refused.

Run conditions S0, S1, S2 in that order, and pairs in their frozen ascending
order. Within each condition/pair block, rotate [D-F,D-A,G-F,G-A] by
(pair_index + condition_index) modulo four. Each pipeline occupies each order
position five times per condition, fifteen times overall. Shared seeds preserve
exogenous draws; differing robot trajectories need not deliver identical poses.
The sensor consumes six standard-normal draws per camera and capture tick,
including missing/out-of-view frames.

Reuse the exact effective task, scene, motion covariance, predictor, cost,
Gaussian risk allocation, pause/release rules and numerical settings from the
passed admission receipt. Explicitly compare the complete effective settings
before freezing. Keep the 180 mm passage, three-step horizon, 100 ms command
period, 18 s timeout, 10 mm XY placement tolerance, 400 iterations and five
CPU seconds per solve. Fixed measurement noise stays nominal; adaptation
retains rate 0.2 and variance-scale bounds [1,100]. No development-fitted or
VB filter is added to the four downstream pipelines.

S0 has nominal noise. S1 raises its standard deviation fourfold on [4,7) s.
S2 adds a both-camera outage on [5,6.2) s. Camera delay and injected force are
zero. Hidden schedules and evaluator truth never enter controller assumptions.
The generator uses geometric quality at truth while the estimator uses its
existing plug-in covariance at the measured pose. Ordinary pre-measurement
chi-square innovation claims are therefore not made for the robot data.

Use one numerical thread. Physics pauses during optimization. Record every
physics step and every observation/command update; render only from saved
states. Preserve optimizer rejection, timeout, invalid passage, collision and
poor placement as scientific outcomes, including nominal failures. Do not stop
the evaluation merely because a controller loses or shows no advantage.

Source changes, incomplete/corrupt logs, invalid state reconstruction or other
infrastructure failures stop the batch and preserve the partial ledger.
No scientific failure is retried or replaced. This runner has no automatic
resume: any infrastructure recovery needs an explicit recovery record tied to
the same frozen sources and an unambiguous unfinished case. No silent reruns
or additional seeds are allowed. A partial batch is not reported as a complete
20-pair comparison. Reserve 8 GB beyond an estimated 64 MB per remaining case;
check storage before execution and retain all raw evidence.

## Endpoints and analysis

The preplanned application contrast is **G-A minus G-F strict physical task
success probability in S2**. Strict success requires completion, valid passage,
configured XY/Z/settling placement, no legacy forbidden contact, and no negative
sampled forbidden distance. Report optimizer reliability separately; rejection
does not silently redefine physical success. Preserve the legacy 0.5 mm contact-
tolerance endpoint and the continuous signed-distance measurements alongside it.
The contact exclusions remain those of admission: base/table mount,
object/table support, robot/object grasp, self-collision, floor and table legs.

Report the matched 2-by-2 success counts. Marginal success proportions use
two-sided 95% Clopper–Pearson intervals. The paired difference uses a
conservative 95% interval: form simultaneous 97.5% Clopper–Pearson intervals
for the two discordance probabilities with a Bonferroni union bound, then
subtract their opposite endpoints. This retains uncertainty when every pair
has the same outcome. Also report the one-sided 95% upper failure-probability
bound; twenty zero-failure cases still permit approximately 13.9% failure.
These data cannot validate a 5% episode collision probability.

For continuous outcomes use 10,000 whole paired-seed bootstrap draws with the
frozen bootstrap seed. Each resampled block retains all twelve cases and all
correlated time samples. Recompute nonlinear metrics inside each draw.
G-A–G-F, D-A–D-F and their interaction are secondary descriptive comparisons
across S0/S1/S2. They do not isolate chance margins from the other uncertainty
costs, and do not support an uncorrected collection of significance claims.

Report completion/placement/passages and denominators for every cell. Show
all final placement errors and minimum clearances, but compare placement,
duration and clearance between methods on paired completed tasks. Report
early termination and actual fault-window exposure separately; short failed
trajectories are not credited as faster or safer. Report solver rejection,
mean/p95 computation, build time, hold/reacquisition, Gaussian margins and
constraint activity at the existing 1 mm slack threshold.

Posterior calibration uses held-world position mean and full 3-by-3 P, including
the declared encoder floor. It ends at physical release. Exclude [0,1) s and
retain the fixed baseline [1,4), noise [4,7), outage [5,6.2), and recovery
[7,8.5) windows. A complete window contains every expected capture tick while
the object is held. Preserve partial-window scores and counts descriptively;
paired calibration contrasts require complete windows for both pipelines.
Report the eligible seed denominator and bootstrap draws with nonempty eligible
samples. Incomplete windows are never filled with optimistic values.

Include joint coverage at 50/80/90/95/99%, per-seed absolute 95% coverage error,
RMSE, NEES, ellipsoid volume, log determinant, Gaussian NLL, whitened bias and
second moments. Compute aggregate RMSE as the square root of equal-seed mean
squared error; take absolute coverage error before averaging seeds. Report
world-x passage-normal and world-y/z marginal calibration, phase, observation
age and uncertainty evolution. Posterior P and future planning covariance are
distinct outputs; neither certifies physical collision risk.

Reliability bins are fixed before evaluation from the retired admission data:
five pooled held-world diagonal-variance quintile bins per axis after one
second, using all twelve admission cases. Outer bins are unbounded. Keep empty
bins and flag cells with fewer than ten represented fresh seed blocks. Do not
merge or redefine bins after results. Robot samples and development admission
samples are not pooled with the completed synthetic estimator experiment.

## Media and interpretation

The main video uses the first frozen seed pair in S2 for all four pipelines,
with matched views and playback speed. Mark simulation time, pipeline, fault
state, uncertainty and hold state, synthetic pose sensing and paused physics.
If a case ends early, freeze its last state and label termination. The optional
failure clip is the earliest failure in frozen ledger order. Save stills near
3.9, 5.5 and 6.4 s plus the final or explicitly terminated state. Media selection
does not depend on which controller looks best.

Admission showed inactive object/obstacle constraints and passage exit before
the scheduled outage. Preserve this design and report those sensitivity limits
for every fresh case; do not retune the scene or move faults to seek a winner.
A small or absent task benefit remains a useful limited result. General
robustness, real-time scheduling, real-image perception, mobile robots,
correlated/bias faults and joint belief optimization remain outside this study.
