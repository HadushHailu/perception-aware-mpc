# Covariance margin mechanism and fault exposure checks v4

The bounded checks pass: increasing only object forecast covariance by a factor
of four moves the predicted payload **4.387 mm away from the limiting wall** at
the selected horizon stage. Both subsequent fixed/adaptive fault episodes
complete, with valid actual noise/outage exposure and no rejected plans.

This is a local causal planning check plus one reused-seed engineering pair.
It establishes that uncertainty margins can affect this controller's planned
motion. It does not establish a population manipulation benefit or calibrated
collision probability. The previous whole-transport gripper-inactivity gate
remains failed; this explicitly documented amendment evaluates a particular
payload-active interval instead.

## Covariance-only intervention

The prospective protocol is `COVARIANCE_MARGIN_CHECK_V4.md`. The source is the
first payload-active nominal update in setup v3, at 4.4 s, selected before the
new solves. The limiting constraint is the left wall at the third prediction
stage (0.3 s ahead); its outward normal is [1,0,0]. Exactly two solves use
covariance factors 1 and 4 with identical state, estimated mean, objective,
starting vector, supporting planes, and all other covariance forecasts.
Four times the covariance means twice the standard deviation, apart from the
unchanged variance floor.

Both solves return `Solve_Succeeded`, finite solutions and zero measured
constraint violation. The objective differs by zero at all shared checked
vectors. Only the intended object covariance parameter block changes; an
independent parameter inspection verifies exact fourfold scaling and equality
of the recorded and supplied supporting planes. The signed displacement at
the selected stage is +4.386577 mm. Minimum gripper-plane slacks are 19.743 mm
and 22.175 mm, so the gripper remains inactive in both solutions. The probe
changes obstacle and table object margins together, as in the existing
controller; it is not a single-wall-margin-only intervention. No robot episode
is used for these two solves.

## Fault checks

The unchanged v3 fixture is the 220 mm passage and 140 x 50 x 60 mm ideal-weld
payload. Use retired grasp/sensor seeds 770000002/770000102, the same Gaussian
MPC, and nominal fixed measurement covariance (G-F) versus paired-camera
adaptive measurement covariance (G-A). Noise standard deviation is multiplied
by four during [1.5,7) s and both cameras are absent during [4.4,5.2) s.

| Endpoint | G-F | G-A |
|---|---:|---:|
| Strict task success / valid passage / placement | All pass | All pass |
| Optimizer calls / rejections | 140 / 0 | 140 / 0 |
| Duration | 15.0 s | 15.0 s |
| Observation-loss/reacquisition holds | 10 | 10 |
| Minimum forbidden native mesh clearance | 11.878 mm | 11.873 mm |
| Placement center XY error | 4.863 mm | 4.842 mm |
| Active payload planning updates | 3 | 8 |
| Noisy-window position RMSE, [1.5,7) | 5.728 mm | 2.010 mm |
| Noisy-window observed 95% coverage | 21.82% | 100% |
| Noisy-window mean NEES | 23.418 | 1.101 |
| Noisy-window mean 95% ellipsoid volume | 149.4 mm³ | 578.2 mm³ |
| Outage position RMSE, [4.4,5.2) | 5.345 mm | 2.152 mm |

At outage onset, both actual payload footprints overlap the passage before
exit and remain below the wall tops. Both receive 29 noisy updates before
center entry and eight noisy updates while their footprints overlap the
passage. The common guard pauses motion through missing observations and
reacquisition; this is not uninterrupted blind traversal. Both cases have
active payload constraints following the outage; adaptation also activates
payload constraints before the outage.

The `schedule_matched_calibration` fields supply the windows above. The reused
analysis helper also emits legacy [4,7) fields under `held_calibration`; those
are retained but are not the noisy-window results of this new protocol.
Within-episode updates are temporally correlated. These percentages and RMSEs
are descriptive for one pair, without independent-sample confidence intervals.
Adaptive coverage is conservative: even its nominal 50% ellipsoid covers 98.18%
of noisy-window updates. Adapting measurement covariance does not make the
posterior covariance exactly calibrated.

Both controllers succeed and placement differs by approximately 0.021 mm.
There is no clear task-outcome advantage in this pair. The useful new evidence
is that covariance margins alter the optimized trajectory and that the sensing
faults now overlap the relevant physical passage. It supports freezing this
fixture for a separately designed evaluation, not claiming improved safety.

## Verification and artifacts

The two probe solutions and input arrays are retained. Each robot recording
passes independent state/physics replay and sensor/posterior consistency checks.
The earlier v3 archive verifies unchanged. Execution starts no new nominal
case and performs exactly 282 optimizer calls: two probes plus 280 closed-loop
calls. The new result does not append samples to the completed 240-case study.
No automatic tuning, replacement seeds or further experiments were performed.

Original files: `outputs/covariance_margin_check_v4/`.
Curated archive: `results/covariance_margin_check_v4/`, including the exact
source snapshot, protocol, results, probe inputs, logs, figure and three-view
videos. Large recording files are compressed losslessly with checksums;
`restore_recording.py` restores their original filenames for replay.
The original 240-case archive and the v3 nominal archive are unchanged.
