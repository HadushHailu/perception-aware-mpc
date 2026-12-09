# Unknown-grasp MPC pilot: improved placement and observed collision outcomes

The integrated motion-informed MPC completed all nine precision-placement trials
without recorded collisions or solver rejections, using either covariance variant.
The existing belief MPC completed two of nine and collided in six. The calibrated
variant reduced mean placement error relative to the fixed allowance, but both
had zero collisions: an additional safety benefit from calibration is not shown.

This is a small simulation pilot under a predeclared
[protocol](GRASP_MPC_SPEC.md), not a proof of robust control or calibrated collision
risk. All three methods use the same optimizer settings and nominal trajectory.
The new fixed/calibrated variants isolate the covariance change. Comparing either
with existing belief MPC also changes the position estimator, grasp model and
candidate object geometry; it does not isolate covariance alone.
Both new variants use the same estimator structure and initial prior; their
realized estimates diverge as closed-loop actions and observations diverge.

## Design and placement outcomes

Three fresh grasp/sensor seed pairs, 10 Hz command period, 18 s timeout, 10 mm XY
placement tolerance, unknown welded grasp translation, and no external force.
Each vision method ran three seeds under nominal sensing, 300 ms delay, and
300 ms delay combined with 4x noise and 1.2 s dropout. Three separate encoder-only
references complete the 30-episode study. No trials or failures were excluded,
and no controller/covariance parameters were tuned after outcomes were observed.

Strict success requires task completion, full object footprint inside the target,
XY/Z placement tolerance, settled motion, no recorded collision, and zero optimizer
rejections. Physical and strict success counts are identical in this pilot.

| Camera condition | Controller | Successes | Collision runs | Mean final XY error |
|---|---|---:|---:|---:|
| Nominal | Existing adaptive belief + pause | 2/3 | 0/3 | 7.86 mm |
| Nominal | Motion-informed, fixed allowance | 3/3 | 0/3 | 5.64 mm |
| Nominal | Motion-informed, calibrated allowance | 3/3 | 0/3 | 4.32 mm |
| 300 ms delay | Existing adaptive belief + pause | 0/3 | 3/3 | 129.72 mm |
| 300 ms delay | Motion-informed, fixed allowance | 3/3 | 0/3 | 5.58 mm |
| 300 ms delay | Motion-informed, calibrated allowance | 3/3 | 0/3 | 4.27 mm |
| Delay + noise + dropout | Existing adaptive belief + pause | 0/3 | 3/3 | 210.00 mm |
| Delay + noise + dropout | Motion-informed, fixed allowance | 3/3 | 0/3 | 4.75 mm |
| Delay + noise + dropout | Motion-informed, calibrated allowance | 3/3 | 0/3 | 3.69 mm |

The three encoder-only references had 1/3 success, no collisions, and mean XY
error 10.33 mm. They are reused as references across camera conditions, not
counted as nine independent encoder episodes. Individual encoder errors were
16.62, 1.35 and 13.04 mm; vision does not improve every possible single trial.

Across the nine paired vision trials, final XY error averaged **5.32 mm fixed**
versus **4.09 mm calibrated**, a reduction of 1.23 mm (23.1%). Calibration had
lower error in every matched pair. These pairs reuse three grasp draws across
three sensing conditions; this is not evidence from nine independent grasps.

### Calibrated variant, individual results

| Grasp seed | Nominal | Delay | Combined |
|---|---:|---:|---:|
| 501 | 5.68 mm | 5.44 mm | 5.21 mm |
| 502 | 4.44 mm | 4.23 mm | 3.49 mm |
| 503 | 2.84 mm | 3.13 mm | 2.36 mm |

All entries represent completed, settled, collision-free placements. Full
per-seed results for every method, including failed existing-controller episodes,
are retained in the compact report and individual result files.

## Safety observations and compute limits

The existing controller's delayed/combined runs recorded obstacle contacts with
the hand, arm and/or object, and some articulated-robot/table contacts. Neither
new variant recorded those collisions. Contact detection was evaluated at each
2 ms physics step, using the inherited 0.5 mm penetration threshold. Self-contact,
image inference, real grasp mechanics and hardware safety are outside this metric.

| Controller, nine vision trials | Rejected solves / 1260 | Mean optimizer time | Missed 100 ms deadlines |
|---|---:|---:|---:|
| Existing adaptive belief + pause | 118 | 77.30 ms | 179 |
| Motion-informed, fixed allowance | 0 | 47.31 ms | 1 |
| Motion-informed, calibrated allowance | 0 | 49.00 ms | 2 |

Per-trial 95th-percentile timings are included in the report. The calibrated
controller finished at 14.0 s nominal, 14.5 s delayed, and 15.9 s combined, with
the additional duration due to camera-loss/reacquisition pauses. Simulation time
does not advance while optimization runs. Occasional missed deadlines remain;
these results do not establish deployment at a guaranteed 10 Hz rate.

## What this supports—and what remains unresolved

The integrated grasp-conditioned controller can improve placement and observed
collision outcomes under these tested sensing failures. The capture-time grasp
estimate avoids relying on world-CV extrapolation to follow an attached object,
and candidate FK lets the optimizer compensate the unknown displacement.

The calibrated buffers changed the selected trajectories and improved final
placement in this pilot. Both buffer variants were collision-free, so this study
cannot establish a safer buffer choice or attribute the safety improvement over
the old controller specifically to learned covariance. The old comparator also
has a different estimator, including adaptive measurement scales.

The [previous calibration experiment](MOTION_CALIBRATION_RESULTS.md) still failed
its 95% coverage target at faster motion. Zero collisions in nine trials does not
repair that calibration, establish a 95% collision bound, or prove recursive
feasibility. The table was trained on scripted motion; its use under MPC remains
an approximate extrapolation. Covariance is frozen during each solve, with no
future camera updates forecast and no new certified stop/release policy.

Noise occurs during [4,7) s and dropout during [5,6.2) s. These tests do not cover
persistent or late sensing failure at release, calibration bias, correlated camera
errors, slip, new obstacle geometries, or fast load-dependent motions. Next, expand
to those held-out conditions and more independent grasps, evaluate covariance
under MPC actions, and add a justified release/recovery policy before making
broader safety claims.

## Verification and reproduction

All **64 tests pass**, including eight new tests covering the rotated grasp
Jacobian, capture-time encoder conversion, hidden-weld isolation, covariance
effects, deferred release modeling, explicit failure holds, short closed-loop
integration and numerical-failure accounting. Historical tests continue to pass.

Frozen [evidence](../results/unknown_grasp_mpc_v1/README.md) contains the report,
per-run metrics/results, manifest, exact motion model and source snapshot.
Raw trajectories, belief estimates, optimizer and camera-delivery logs remain
under `outputs/runs/unknown_grasp_mpc_v1/`. Reproduce with:

```bash
OPENBLAS_NUM_THREADS=1 python -m perception_mpc.experiments.compare_grasp_mpc \
  --output outputs/runs/unknown_grasp_mpc_v1_rerun
```
