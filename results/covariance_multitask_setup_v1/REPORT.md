# Three-task setup validation results

The existing passage task is retained, and precision placement and stacking are now implemented. This stage ran exactly four nominal episodes on one shared development seed; all four passed. No fault-condition comparison or statistical efficacy study was run.

| Task | Method | XY error (mm) | Minimum forbidden clearance (mm) | Rejected optimizer updates | Outcome |
|---|---|---:|---:|---:|---|
| precision | G-F | 4.599 | 11.798 | 0 | passed |
| precision | G-A | 4.680 | 11.817 | 0 | passed |
| stack | G-F | 4.903 | 11.877 | 0 | passed |
| stack | G-A | 4.961 | 11.868 | 0 | passed |

G-F uses fixed measurement covariance; G-A enables online adaptation. Precision placement requires center error at most 5 mm plus full-footprint containment, height and settling checks. Its nominal results are close to that threshold, so broad nominal reliability remains untested. Stacking retains the original 10 mm center tolerance, and adds support-relative footprint/contact/height checks, base displacement and tilt limits, and final-second stability.

Both stack runs passed all 500 physics samples in the final one-second stability window. Final base displacements were 0.360 mm (G-F) and 0.354 mm (G-A). Both blocks are physically free after payload release; the lower block is never welded.

All three kinematic preflights passed at 20 ms sampling: minimum forbidden clearance 21.682 mm for passage, 22.747 mm for precision, and 22.743 mm for stacking. These are zero-offset reference checks, not closed-loop guarantees. The four new recordings each passed exact reconstruction and 7,000 one-step physics checks: 28,000 transitions total, with zero measured state/contact discrepancies. Twelve focused unit/regression tests passed.

## Interpretation and remaining evidence

The added setups are executable under the declared nominal development condition. These four runs do not establish that adaptive covariance improves precision or stacking. The paper conclusions are unchanged.

The precision target is currently an evaluation region, not a chance-constrained terminal region. The shared controller can respond to uncertainty through its vertical support margin in these open-workspace tasks; the stack uses the nominal block-top plane as a conservative payload floor. Robot/base collision is audited physically, but there is no dynamic base-state estimator or general robot/base avoidance planner. The ideal initial grasp remains in all tasks.

Before any evaluation batch, perform a bounded fault-overlap validation and covariance-only probe at the relevant support constraint. Verify that changed covariance actually affects applied commands and executed motion near lowering/release. If this coupling is ineffective for precision, report that limitation and revise the hypothesis or controller explicitly before freezing evaluation; do not add episodes until a preferred result appears. Assess nominal reliability on prespecified additional seeds before attributing faults to sensing.

## Reproduction and artifacts

Protocol: `docs/COVARIANCE_MULTITASK_PROTOCOL_V1.md`. Configuration: `configs/covariance_multitask_setup_v1.json`. Runner: `perception_mpc/experiments/run_covariance_multitask_setup.py`. The runner has separate `prepare` and `run` modes; supply a fresh output directory. Existing execution directories cannot be resumed or overwritten.

Runtime: `.venv-franka-benchmark/bin/python`, MuJoCo 3.2.7, with `PYTHONPATH` unset and `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl`. Full local recordings: `outputs/covariance_multitask_setup_v1/episodes`. Portable summaries, frozen sources, configuration and raw-file checksums: `results/covariance_multitask_setup_v1`. Large raw recordings remain local and are identified by manifest hashes.
