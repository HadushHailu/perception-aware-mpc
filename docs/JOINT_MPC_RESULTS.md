# Joint motion/covariance optimization: implementation results

Future covariance is now recomputed inside every optimizer candidate, with
analytical sensitivities through geometry, camera information, process noise,
Kalman gains, tracking/estimation cross covariance, perception cost, and clearance.
The tested model and its limits are specified in `JOINT_MPC_SPEC.md`.

## Verification

- All 32 checks passed.
- Complete objective-gradient finite-difference error: maximum 1.71e-8 in the
  recorded diagnostic. Complete constraint-Jacobian error: maximum 2.79e-10.
- The augmented covariance agrees with the previous matrix recursion, including
  cross covariance and the correct feedback delay.
- Candidate evaluation does not mutate the actual estimator belief.
- A perception-cost test changes the selected motion and lowers predicted
  covariance; its large test weight is a mechanism check, not a tuned controller.
- A separate same-belief probe with default weights changes the first joint
  position command by a 0.000303 rad vector norm. The predicted covariance
  reduction at that starting state is very small; this is evidence of active
  coupling, not a meaningful performance gain.

## Matched-model MuJoCo comparison

Both methods use identical current filtering, covariance/noise models, weights,
smooth visibility, 10 Hz control, and observation-loss pause. The ablation freezes
future covariance during each solve; the joint version differentiates through it.

| Condition | Seed | Frozen placement error | Joint placement error | Collisions / solver failures |
|---|---:|---:|---:|---|
| Nominal sensing | 7 | 4.96 mm | 5.13 mm | 0 / 0 for both |
| 6× noise and 1.2 s outage | 7 | 5.22 mm | 5.31 mm | 0 / 0 for both |
| 6× noise and 1.2 s outage | 10 | 8.29 mm | 8.36 mm | 0 / 0 for both |

All six episodes met the strict success criteria. Nominal episodes lasted 14.0 s;
outage episodes lasted 15.4 s with 14 intentional hold updates. Seed 10 is new
relative to the earlier camera-failure/pause development study.

Mean joint-mode solve times were approximately 192–203 ms. Every update exceeded
the 100 ms comparison budget. The matched frozen implementation also computes
the same rollout machinery and is similarly expensive; this ablation is not an
optimized solver-speed comparison.

## Conclusion

Joint optimization is implemented and verified within the chosen model; future
uncertainty is no longer held fixed inside the solve. This pilot does not show a
placement-accuracy advantage, improved collision probability, or real-time
feasibility. The new mode should not be treated as a validated full robot/vision
belief controller or a PAS-MPC reproduction.

The surrogate feedback gain, process/noise calibration, known-grasp task, smooth
visibility approximation, partial collision geometry, and position-only horizon
covariance remain limitations. Full pose/robot-state belief dynamics and online
learning of process-noise laws are not implemented by this change.

Reproducible files:

- `outputs/joint_mpc_v1/manifest.json`: source/configuration identity.
- `outputs/joint_mpc_v1/results.json`: six matched outcomes.
- Per-run `belief.json`: covariances used in optimization and evaluated along the
  selected path, camera information, and visibility weights.
- `outputs/joint_mpc_v1/same_belief_probe.json`: candidate comparison, reproduced
  with `OPENBLAS_NUM_THREADS=1 .venv/bin/python probe_joint_mpc.py`.

No weights were retuned after observing these episodes. The regular launch keeps
the prior pause controller; the new explicit mode is `belief-joint`.
