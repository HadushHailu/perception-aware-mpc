# Deterministic kinematic NMPC pilot

This controller tracks the same nominal transport reference as the scripted pilot.
It is an outer-loop kinematic NMPC formulation, not full rigid-body dynamic NMPC.
The MuJoCo plant retains position servos, inertia, gravity, contact, and the ideal
grasp assumption described in `TASK_SPEC.md`.

## Prediction and optimization

At each 20 ms control tick, encoder joint position initializes the prediction:

`q[k+1] = q[k] + dt * u[k]`.

Six prediction intervals of 100 ms give a 600 ms horizon. Decisions are seven
joint velocities per interval. The position command applied to the plant is
`q_measured + control_period * u[0]`; only this first decision is executed before
replanning. This ignores servo lag, gravity offsets, acceleration, and torque
limits in the predictor. Encoder velocity is available through the observation
interface but is not a state of this first predictor.

The objective penalizes nonlinear grasp-position error, rotation-matrix error,
joint-reference error, and deviation from reference joint velocity. Reference
joint positions come from the scripted pilot; this is a reference-tracking
controller, not a global motion planner.

Constraints enforce joint ranges, bounded joint velocity, grasp height above
the tabletop, and clearance of object/hand sphere proxies from known obstacle
boxes at the prediction nodes. These are partial collision constraints: they
do not cover every arm link, the entire gripper/camera, or the continuous paths
between nodes. Full MuJoCo plant contacts are evaluated independently at 500 Hz.

The object sphere is centered on the grasp site under the ideal grasp assumption.
After release, that proxy continues to constrain tool motion, not the released
object. No object truth or simulator contact information reaches the controller.
A copied nominal robot model supplies forward kinematics and analytical Jacobians.

## Solver and fallback

The implementation uses SciPy SLSQP with analytical objective and constraint
derivatives. The initial guess blends the previous decision sequence and current
reference velocities. `nmpc_config.json` records weights, tolerances, and limits.

An action is accepted only when the solver reports success, the decision is finite,
and constraint violation is within tolerance. Otherwise, the controller commands
the measured joint positions and logs a failed solve. This hold command is not a
certified safe fallback. Phase timing and gripper release remain scheduled.

`optimizer.json` logs every solve, status message, iteration count, feasibility
residual, objective, and elapsed solve time including reference preparation.
`task_success` records physical task outcome; NMPC `success` additionally requires
zero optimizer failures. `controller_valid` means zero optimizer failures, not a
formal safety or model-validity guarantee.

Solve-time mean/max and the number of 20 ms deadline misses are reported. Simulation
pauses while optimizing, so successful simulation does not establish real-time
feasibility. Viewer execution also slows down if computation exceeds the period.

## Run and validate

```bash
OPENBLAS_NUM_THREADS=1 ./.venv/bin/python experiment.py --controller nmpc
OPENBLAS_NUM_THREADS=1 ./.venv/bin/python experiment.py --controller nmpc --viewer
OPENBLAS_NUM_THREADS=1 ./.venv/bin/python -m unittest -v test_nmpc test_experiment
```

Limiting BLAS to one thread avoids excessive overhead for these small matrices.
Default results are saved separately under `outputs/nmpc_transport`. The tests
check analytical derivatives against finite differences, measured-state dependence,
explicit solver failure behavior, and the existing task metric regression checks.

This nominal pilot is implementation validation. It does not establish a benefit
over the scripted reference or support stochastic/perception-aware control claims.

Solver documentation:
https://docs.scipy.org/doc/scipy/reference/optimize.minimize-slsqp.html
