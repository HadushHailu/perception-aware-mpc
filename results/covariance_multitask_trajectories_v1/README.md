# All 480 recorded trajectories

The figures show world-XY projections of actual saved execution from the frozen independent multitask study. No new episodes, controller solves, or physics steps were performed. MuJoCo forward kinematics reconstructs and verifies the grasp-site position at phase boundaries and endpoints; payload positions come directly from recorded body poses.

- `all_tasks_480_trajectories`: eight panels covering every task/condition cell, 30 trials per method per panel.
- `passage_all_trajectories`: nominal, noise-only, outage-only, combined; 240 episodes.
- `precision_all_trajectories`: nominal and combined; 120 episodes.
- `stack_all_trajectories`: nominal and combined; 120 episodes.

Each figure is saved as PDF, PNG and SVG. Orange is fixed measurement-noise scaling; blue is adaptive scaling. Solid paths denote payload centers, dashed paths denote grasp sites. Crosses indicate final payload positions of strict-protocol failures; red open squares identify early termination. Successful endpoints use small dots. Each detailed task figure includes placement zooms; remote endpoints outside these zooms remain in the full views. Green geometry is the target or nominal support footprint; the dotted circle is only the center-error tolerance and does not represent all success requirements.

All 76 failures and 8 early stops remain included. XY projections hide height, orientation, and contacts, and cannot establish collision or stacking success. Path overlap is not statistical equivalence. The line drawing uses every tenth recorded sample plus phase boundaries and the final state; all native recorded trajectory samples are retained losslessly in trajectories.npz. There is no averaging or smoothing of trajectories.

Full-view bounds x=[235,590] mm, y=[-235,380] mm contain all native payload and grasp-site positions. The four distant stacking paths in block 9 are intentionally retained. Trajectory archive and source recording hashes were checked during collection. See manifest.json and figure_validation.json for case-level provenance and counts.

Reproduce from the repository root with the existing MuJoCo environment:

    OPENBLAS_NUM_THREADS=1 .venv-franka-benchmark/bin/python paper/collect_multitask_motion.py
    MPLCONFIGDIR=/tmp/mpl-multitask python3 paper/make_multitask_trajectory_figures.py

These commands read existing recordings and generate derived artifacts only.
