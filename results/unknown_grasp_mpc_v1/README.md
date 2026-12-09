# Frozen unknown-grasp MPC pilot

Thirty episodes: three encoder references and nine trials each for existing
belief MPC, motion-informed MPC with fixed buffers, and motion-informed MPC with
archived calibrated buffers. Both new variants achieved 9/9 completed, settled,
collision-free placements within 10 mm, with no optimizer rejections.

The calibrated variant's mean placement error was 4.09 mm versus 5.32 mm fixed.
Both had zero collisions; an additional safety benefit from calibration is not
established. Three grasp draws, an ideal weld and synthetic poses limit the claim.
See [full findings](../../docs/GRASP_MPC_RESULTS.md).

- `report.json`, `runs.csv`, `summary.csv`: all outcomes, precision errors,
  collision counts, solver failures, timings, deadlines, holds and source paths.
- `episodes/`: exact individual result files for all 30 episodes, including
  failed trials and collision events; paths mirror the local raw study directory.
- `manifest.json`: task/seed/settings, exact model hash and source hashes.
- `motion_covariance_model.json`: the frozen input model, unchanged from the
  preceding calibration study; it was not fitted to this pilot.
- `source_snapshot/`: exact runtime sources, configuration, protocol, declared
  tests and model input before execution.

Complete raw trajectories, optimizer logs, belief estimates, camera delivery
and configurations remain local at `outputs/runs/unknown_grasp_mpc_v1/`.
The compact report's result paths refer to those original local runs.

Reproduce from the repository root, with a fresh destination:

```bash
OPENBLAS_NUM_THREADS=1 python -m perception_mpc.experiments.compare_grasp_mpc \
  --output outputs/runs/unknown_grasp_mpc_v1_rerun
```

The runner can resume partial studies only with `--resume` and an identical
manifest/source set. Current sources may later change; this snapshot preserves
the experiment inputs. Do not overwrite frozen evidence with changed-source runs.
