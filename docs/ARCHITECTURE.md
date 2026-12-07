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

estimation.uncertainty implements filtering and output-feedback covariance.
delayed_estimator replays bounded timestamp history. delayed_covariance correlates
captured estimation errors with future errors until delivery.

experiments contains matched study runners; analysis handles post-processing.
paths.py centralizes checkout-relative paths. provenance.py resolves historical
filenames for new studies and snapshots all hashed code and configuration inputs.

Organization changes imports, paths, entry points and new-run provenance.
Controller equations, sensor generation, configuration values, historical trial
outcomes and raw output files are preserved. Historical documents retain old
filenames and command examples; use the current README for execution.
