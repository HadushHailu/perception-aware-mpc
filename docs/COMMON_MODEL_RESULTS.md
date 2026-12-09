# Common-model paired pilot results

The fresh exploratory pilot completed 12 full manipulation trials: three
controllers, two previously unused seed pairs, and nominal/combined sensing
conditions. All three controllers completed all four tasks without forbidden
contacts or optimizer rejections. This scene did not demonstrate a robustness
advantage for either Gaussian or joint belief-space planning.

| Controller | Physical successes | Mean XY placement error | Mean optimizer update | Minimum sampled whole-robot/object clearance |
| --- | ---: | ---: | ---: | ---: |
| Deterministic MPC | 4/4 | 3.717 mm | 14.45 ms | 6.491 mm |
| Frozen Gaussian CC-MPC | 4/4 | 4.842 mm | 18.76 ms | 6.490 mm |
| Joint belief-space MPC | 4/4 | 4.848 mm | 421.98 ms | 6.488 mm |

Runtime is the average of the four episode means over all recorded optimizer
updates, including the common post-release continuation. These are measurements
of this implementation on this machine, not fundamental complexity bounds.
Joint mode used about 22.5 times the mean update time of frozen Gaussian mode.
Its paired placement errors were larger by only 0.0055–0.0071 mm, with essentially
unchanged clearance. This pilot shows no practical outcome improvement from
joint optimization in the tested setup; it does not prove equivalence or that
joint belief planning is generally unhelpful. Deterministic MPC also succeeded
and had smaller placement errors, so the evidence does not establish a need for
Gaussian tightening in this scene.

The experiment is **offline**: physics pauses during each solve. Deterministic
and frozen Gaussian modes satisfied the offline 100 ms compute-budget endpoint
in all four episodes; joint mode did so in none. This is not a wall-paced
real-time admission result. The separate historical deadline admissions must
not be relabeled as tests of these new matched implementations.

## Safety geometry and uncertainty diagnostics

The smallest physical gaps were hand/left-wall approaches during transfer,
not object/obstacle approaches. Transfer object/obstacle gaps remained roughly
54–59 mm. The physical hand gap of about 6.5 mm is smaller than the nominal
10 mm proxy margin: the hand sphere used by the optimizer is an approximate
geometric proxy, not an envelope guaranteeing that margin for every mesh point.
Positive sampled distance is useful evidence, but no whole-arm safety guarantee.
This also shows why object-only clearance or collision counts are insufficient.

All methods used the same current estimator. During noisy-frame arrival windows,
the mean 3D position NEES was about 33.8 and 37.6 for the two fresh seed pairs,
versus an ideal consistent unbiased 3D mean of 3. Nominal held-phase averages
were roughly 1.6–2.2. The high noisy-window values indicate substantial
underrepresentation of estimation error by the reported covariance. Samples are
correlated; these are descriptive diagnostics, not independent-sample hypothesis
tests. The hidden 4x noise-standard-deviation increase is not known to the filter.
Task success therefore does not validate the chance-constraint probability model.

## Matched setup and limits

See [the frozen protocol](COMMON_MODEL_SPEC.md). The modes share the predictor,
current estimator, process/noise assumptions, costs apart from the intended
uncertainty terms, supporting-plane geometry, task, horizon, solver limits and
failure/continuation policies. Numeric tests verify equality of the Gaussian
objective/constraints at the frozen forecast anchor and fixed feedback gains.
The deterministic mode retains the current mean estimator while removing
predictive covariance costs and chance backoffs.

This pilot uses a three-step, 300 ms horizon. Combined faults include 300 ms
camera delay, 4x noise standard deviation for captures in [4,7) s, and dropout
for captures in [5,6.2) s. Both cameras generate synthetic poses: wrist and fixed
overview. There is no image-based detector or occlusion model. Future fault
schedules and simulator truth are not controller inputs. Noise draws are indexed
consistently by capture tick/camera; geometry still changes measured covariance,
visibility and delivered values. No external force disturbance is applied.

With the combined delay equal to the horizon, no new candidate capture arrives
inside the prediction horizon. Already-in-flight captures are not credited by
this prediction model. The combined case therefore cannot demonstrate the value
of optimizing future camera information. Nominal cases do admit future captures,
but the scene provides no explicit route choice for obtaining information.

Two seed pairs across two conditions are exploratory evidence. Paired curves
show individual seed/scenario outcomes; no confidence bands, statistical
superiority or equivalence claims are inferred. All episodes and failures would
have been retained. No controller tuning occurred between development and the
fresh pilot.

## Provenance and verification

- `results/common_model_fresh_pilot_v1`: primary fresh pilot, grasp seeds
  73001/73002 and sensor seeds 83001/83002. A pre-run audit found these absent
  from 755 scanned config/manifest/report/task/sensor JSON files. This is not a
  preregistered confirmatory holdout.
- `results/common_model_pilot_v3`: separate 12-trial development batch using
  1201/1202, previously used in feasibility development. It is not pooled with
  the fresh pilot. All methods also completed 4/4 development tasks.
- Versions 1/2 are preserved harness diagnostics: their gates were too short
  for delayed initialization/reacquisition; neither started full fresh trials.

All 36 recordings across the completed development/fresh batches (24 full trials
and 12 short gates) passed full-state reconstruction and one-step physics replay.
Shared configuration and initial integration states matched in all eight paired
seed/scenario blocks. Fixed feedback values were audited. The final regression
suite passed 146 tests. Source snapshots, manifests, input/state hashes, raw blob
indexes and compressed detailed logs are archived. Posthoc phase-analysis and
rendering sources are preserved separately from execution snapshots.

![Fresh paired results](../results/common_model_fresh_pilot_v1/paired_comparison.png)

[Gaussian combined-fault replay](../results/common_model_fresh_pilot_v1/media/frozen_gaussian/replay.mp4)
and [joint combined-fault replay](../results/common_model_fresh_pilot_v1/media/joint/replay.mp4)
use the same fresh seed. Both are labeled solver-paused simulation replay;
playback follows simulated time, not measured controller throughput.

## Next experiments

First improve and validate covariance calibration under hidden noise changes,
using the same estimator for all methods. Then admit a more demanding geometry
and an information-choice task, with a horizon long enough for delayed captures
to arrive. Audit actual whole-arm gaps and proxy coverage before claiming safety.
Freeze the revised settings and choose new evaluation seeds before a larger
paired study or published-reference comparison. The present results justify
this next step; they do not establish a SOTA ranking.
