# Franka setup for the covariance-calibration study

The dedicated setup command is implemented and its first engineering check
passes. It reuses the existing Franka plant and passage geometry. It does not
run an MPC solve, a full manipulation episode or the proposed statistical
evaluation. The [study execution lock](COVARIANCE_CALIBRATION_STUDY_PLAN.md)
remains in place.

![Franka, held object, passage and placement target](../results/covariance_calibration_setup_v1/overview.png)

## Physical and sensing configuration

| Component | Effective setup |
| --- | --- |
| Robot | Fixed-base Franka Panda, seven arm joints and parallel-jaw gripper |
| Plant | Pinned Menagerie model, MuJoCo 3.2.7, 2 ms physics step |
| Table | 1.6 by 1.1 m tabletop, 0.76 m high |
| Object | 50 by 50 by 60 mm, 0.15 kg; attached at reset using the existing ideal grasp weld |
| Obstacles | Two static walls, 40 mm thick, 100 mm long and 400 mm high |
| Passage | 180 mm inner width, centered at x=0.40 m and y=0.06 m |
| Placement | Existing target centered at x=0.36 m and y=0.24 m |
| Sensing cameras | Wrist RGB-D camera asset and fixed overview camera |
| Display camera | Top view; excluded from estimator observations |
| Observations | Synthetic noisy pose detector; planned calibration analysis uses position only |
| Evaluator | Independent simulator state and geometric-distance queries |

Rendered RGB/depth is for inspection. There is no image-based object detector,
depth reconstruction or occlusion inference in the estimator. Geometric field
of view controls synthetic availability. The rendered object-visibility test
is an additional check at the held pose, not a visibility guarantee along the
trajectory.

The setup check uses a nominal zero grasp offset. Evaluation must later sample
the declared hidden offsets, keeping them out of controller inputs. Grasp
acquisition and contact-rich grasping remain outside this study.

## Explicit fault conditions

| Condition | Hidden increase in position/rotation noise standard deviation | Both cameras absent | Delay |
| --- | --- | --- | --- |
| S0 | None | Never | 0 |
| S1 | Four times nominal during [4,7) s | Never | 0 |
| S2 | Four times nominal during [4,7) s | [5,6.2) s | 0 |

The standard-deviation increase means sixteen times the variance. There are no
external force disturbances. The existing geometric noise shape is retained.
Each condition uses the same random seed and consumes the same per-camera
draws, including during missing observations. The old `combined` alias is not
used because it also introduces a camera delay.

The command saves evaluator schedules separately from public settings and
observations. The public predictor settings are explicitly whitelisted; old
scenario lists, noise/dropout schedules and hidden multipliers are excluded.
The preparation receipt maps D-F, D-A, G-F and G-A to their declared modes and
adaptation switches. It does not construct or admit those controllers.

## Engineering result

The [saved receipt](../results/covariance_calibration_setup_v1/report.json)
records one stationary physics check and three frozen-pose sensor-wiring
streams, using retired sensor seed 1001. No fresh evaluation seeds were used.

| Check | Result |
| --- | --- |
| Stationary actuator hold | 1 simulated second; fixed base and grasp weld remain active |
| MuJoCo warnings | None |
| Maximum arm drift from reset | 0.00807 rad |
| Maximum change of gripper-relative object offset | 0.0334 mm |
| Minimum queried forbidden clearance | 79.41 mm at the held fixture; 70 geometry pairs, sampled every 100 ms including reset |
| Rendered object pixels | Overview 173; wrist 79,770 at 640 by 480 resolution |
| S0/S1 sensor wiring | 120 capture ticks and 240 observations per condition |
| S2 sensor wiring | 120 capture ticks; 12 outage ticks; 216 observations |
| Matched noise scaling and recovery | Maximum position discrepancy 2.61e-15 m |
| Reload saved model/state | Fixed base, active weld and 180 mm passage independently checked |
| Targeted tests | Five passed |

The clearance evaluator excludes base/table mounting, object/table support,
robot/object grasp contact, self-collision, floor and table legs. Its sampled
held-pose distances do not validate passage motion or continuous-time safety.
The ideal weld and synthetic observation assumptions remain explicit.

The sensor check spans capture timestamps 0 through 11.9 s at a frozen robot
pose. Physics does not advance during those streams. They validate camera
availability, exact fault boundaries, zero delay and matched random draws;
they are not calibration trials or twelve-second robot trajectories.

## Reproduce and inspect

Run from the repository root, choosing a new output directory:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.prepare_covariance_setup \
  --output outputs/covariance_calibration_setup_recheck
```

Add `--skip-render` for physics/sensor checks without OpenGL. This leaves image
validation explicitly unperformed. Existing output directories are never
overwritten. A failed check writes a failure receipt and exits with an error.

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m unittest tests.test_covariance_setup -v
```

The original local output is `outputs/covariance_calibration_setup_v1/`:

- `setup_views.png` and camera PNGs show the fixed fixture.
- `wrist_depth_m.npy` contains rendered metric axial depth.
- `model.mjb` and `held_state.npz` preserve the compiled plant and held state.
- `effective_public_settings.json` contains prepared task/controller assumptions.
- `evaluator_sensor_settings.json` contains hidden fault schedules.
- `sensor_wiring/` separates public observation streams from evaluator metadata.
- `provenance.json` records model/state hashes and 241 source/config/asset hashes.
- `report.json` records checks, exclusions and zero manipulation/MPC counts.

The small [curated result directory](../results/covariance_calibration_setup_v1/README.md)
preserves the receipt, configuration, observations, held state and views. The
compiled MJB and raw depth stay in ignored local outputs. Source hashes describe
the setup generation, not a frozen statistical protocol.

## Next implementation boundary

The plant and fault wiring are ready for estimator integration. The subsequent
[four-estimator implementation and engineering qualification](COVARIANCE_ESTIMATOR_QUALIFICATION.md)
now passes, including replay of this setup's saved camera streams. Before
freezing the study, audit estimator covariance,
predictive innovation timing, exposure and controller logs before freezing the
analysis. Full-task MPC admission and evaluation remain unperformed; this setup
check does not consume or satisfy the twelve-episode admission protocol.
