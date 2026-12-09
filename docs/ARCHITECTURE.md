# Architecture

simulation.experiment creates episodes, initializes the ideal grasp, selects the
controller and evaluates contacts, placement and solver outcomes. build_scene
assembles the pinned Panda model and configured scene.

simulation.simulation_sensors owns true state, hidden sensor schedules and
external disturbance generation. PoseObservation carries capture-time extrinsics
and timestamps to the controller.

controllers.nmpc predicts kinematic motion. belief_mpc uses filtering and frozen
within-solve covariance forecasts. joint_mpc adds candidate-dependent camera
information and covariance sensitivities. dropout_pause holds commands and task
progress during observation loss and reacquisition.

grasp_mpc adds an opt-in position-only unknown-grasp controller. Camera positions
are transformed with capture-time encoder FK and replayed in the local grasp
frame. Candidate object centers include the estimated displacement and its
rotation Jacobian; reference targets remain nominal. Clearance buffers use
fixed or archived empirical tool-motion covariance, frozen during optimization.
Neither option is a calibrated collision-risk guarantee. A separate CV filter
handles post-release pose evaluation. Private nominal model copies erase plant
weld displacement; hidden reset offsets are not policy inputs.

Its optional directional mode uses n^T C n for object clearance constraints,
with candidate-dependent box normals and their piecewise Hessians. C remains
frozen during a solve. Spectral mode retains lambda_max(C); hand constraints,
estimator and risk allocation are shared. estimation.directional_constraints
contains the projection and normal derivative. The comparison runner records
actual per-constraint margins and a counterfactual spectral envelope.

simulation.passage_scene constructs width-specific public fixtures and shared
references, and checks evaluator-only reset geometry before any motion.
passage_evaluation scores full-footprint traversal and signed object/wall
distance at physics frequency. Both projection modes support the same optional
workspace ceiling and log per-constraint slacks; passage study activity
statistics include accepted held-object plans only. The evaluator never sends
true clearance or hidden grasp values to the controller.

`controllers.feasible_grasp_mpc` adds opt-in shifted position warm starts,
bounded restoration/retry stages, intermediate constraints, and preview-checked
recovery with per-candidate covariance forecasts. Rejected final solves freeze
task progress and release. A release interlock checks estimated placement and
measured speed. If recovery cannot be validated, the offline episode terminates
before applying an unvalidated command; this does not model certified braking.
`controllers.arm_envelope` supplies support planes for all robot collision
geometries against walls/table, using private nominal-model encoder FK.
Full-arm mode replaces the old coarse hand sphere, retaining the object proxy.
The runner records failed stages, final rejects, recovery and early termination
separately. Default legacy controllers retain their original behavior.

estimation.uncertainty implements filtering and output-feedback covariance.
delayed_estimator replays bounded timestamp history. delayed_covariance correlates
captured estimation errors with future errors until delivery.

grasp_prediction and motion_covariance implement the position predictors and
empirical horizon/displacement covariance table. The offline calibration runner
separates fit, calibration and validation; compare_grasp_mpc then evaluates the
frozen model under closed-loop actions without fitting to those outcomes.

experiments contains matched study runners; analysis handles post-processing.
paths.py centralizes checkout-relative paths. provenance.py resolves historical
filenames for new studies and snapshots all hashed code and configuration inputs.

The initial organization changed imports, paths, entry points and provenance;
it preserved the then-current controller equations and experimental outcomes.
Subsequent controllers are opt-in; frozen historical outcomes and raw files are
preserved. Historical documents retain old
filenames and command examples; use the current README for execution.

`benchmarks.messerer` isolates an optional CasADi benchmark from the MuJoCo
controller. It loads verified original author modules and appends explicitly
documented projection constraints to the original output-feedback NLP.
`experiments.compare_messerer` manages matched noise, versioned provenance and
completed-versus-partial outcome accounting. Author sources and licensing are
kept in vendor/ofsmpc; this adapter does not imply a full robot-controller port.

`benchmarks.franka_output_feedback` adapts that published planner to the shared
Franka transport problem. It shares the current grasp filter, pause wrapper and
post-release continuation with directional MPC. `franka_kinematics` supplies
differentiable public-model FK. `author_symbolics`, `exact_encoder_covariance`
and `conditional_transcription` retain the author equations in an equivalent
matrix-graph/conditional representation, verified against the pinned full
transcription. Every future feedback gain remains free. This optional CasADi
backend uses a sequential compiled-function cache; episode priors and warm starts
reset. `compare_franka_literature` records matched physical outcomes, numerical
failures and runtime with explicit soft/hard constraint and sensor-model
differences. See [protocol](FRANKA_LITERATURE_SPEC.md).

`controllers.joint_directional_model` builds the opt-in motion/feedback/belief
NLP. A delayed estimation-error window propagates physical and estimation
cross-covariances, and a public smooth camera model supplies future information
only after delivery. `joint_directional_mpc` handles solver construction,
task-space or full joint-feedback decisions, residual checks and separate
candidate/selected-policy logs. Supporting box planes are fixed within each
solve while covariance remains candidate dependent. The common estimator,
observation pause wrapper and post-release controller are reused.
`experiments.compare_joint_directional` runs short numerical gates followed by
matched complete retired-seed episodes. See [specification](JOINT_DIRECTIONAL_SPEC.md).
