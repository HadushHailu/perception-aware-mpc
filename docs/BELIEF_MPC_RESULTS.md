# Integrated trajectory pilot

One paired sensor seed (7), the same force sequence, default task, and 700 control
updates per method. Actual camera measurements depend on each generated path.

| Metric | Deterministic MPC | Adaptive belief MPC | Geometry-conditioned belief MPC |
|---|---:|---:|---:|
| Completed and placed | Yes | Yes | Yes |
| Recorded disallowed collision | No | No | No |
| Optimizer failures | 0 | 0 | 0 |
| Placement XY error | 12.77 mm | 13.70 mm | 13.67 mm |
| Maximum covariance clearance addition | — | 71.15 mm | 70.24 mm |
| Maximum path displacement from deterministic | — | 8.56 mm | 8.16 mm |
| Mean filtering/preparation/solve time | 58.92 ms | 60.18 ms | 59.75 ms |
| Missed 20 ms deadlines | 700 | 700 | 700 |

The estimator now changes MPC's object-center prediction and trajectory objective.
The tracking-covariance forecast changes its object-clearance inequalities. The
comparison plot shows different trajectories and an increase in clearance margins
during degradation/dropout. It does not mean the physical trajectory moved by the
full margin value; that value is added to a planned constraint.

This demonstrates functional integration, not superior accuracy or robust control.
Both belief methods have slightly worse placement in this single trial. No
probabilistic collision-rate conclusion is supported. The predictor and feedback
covariance model are approximate, covariance is frozen within each nonlinear
solve, and the ideal known grasp limits the task's need for visual information.
All methods exceed their control-period budget and remain offline pilots.

Outputs:

- `outputs/nmpc_transport_uncertain`
- `outputs/belief-adaptive_transport`
- `outputs/belief-predictive_transport`
- `outputs/mpc_comparison.png` and `.svg`

See `BELIEF_MPC_SPEC.md` for assumptions, risk allocation, and run commands.
