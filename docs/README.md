# Research documentation

Start with [architecture](ARCHITECTURE.md) and [reproduction](REPRODUCING.md) for
the current layout. Historical documents retain their original filenames and
command examples.

| Topic | Protocol | Findings |
|---|---|---|
| Scene and task | [Task](TASK_SPEC.md) | [Pilot](PILOT_RESULTS.md) |
| Kinematic NMPC | [NMPC](NMPC_SPEC.md) | See original controller documents |
| Estimation | [Uncertainty](UNCERTAINTY_SPEC.md) | [Results](UNCERTAINTY_RESULTS.md) |
| Belief MPC | [Protocol](BELIEF_MPC_SPEC.md) | [Results](BELIEF_MPC_RESULTS.md) |
| Noise and dropout | [Comparison](CAMERA_COMPARISON_SPEC.md) | [Results](CAMERA_COMPARISON_RESULTS.md) |
| Observation-loss pause | [Protocol](DROPOUT_PAUSE_SPEC.md) | [Results](DROPOUT_PAUSE_RESULTS.md) |
| Joint motion and covariance | [Protocol](JOINT_MPC_SPEC.md) | [Results](JOINT_MPC_RESULTS.md) |
| Timestamped delay | [Protocol](CAMERA_DELAY_SPEC.md) | [Results](CAMERA_DELAY_RESULTS.md) |
| Delayed future covariance | [Protocol](DELAY_COVARIANCE_SPEC.md) | [Results](DELAY_COVARIANCE_RESULTS.md) |

These development pilots use synthetic poses and an ideal known grasp. Delay
studies had collisions in every tested episode. Joint optimization has not
established task superiority; PAS-MPC itself has not been reproduced.
