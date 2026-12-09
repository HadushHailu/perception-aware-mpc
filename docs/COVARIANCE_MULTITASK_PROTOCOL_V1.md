# Three-task covariance study: setup protocol v1

## Objective and scope
Test when online measurement covariance adaptation yields calibrated payload position uncertainty, changes executed motion, and improves task outcomes. Compare G-F and G-A with identical controller, references, sensor realizations and hidden grasp displacement. The existing 120 trials and their exploratory mechanism audit remain historical evidence. New task validation is engineering development, not a confirmatory comparison.

Use one fixed-base Franka, one payload, the existing MuJoCo runtime, ideal initial rigid attachment, and the same release policy. There is no grasp acquisition. Do not add pushing or insertion in this study. No base-block uncertainty or contact dynamics is inferred by the estimator.

## Tasks and endpoints

| Task | Physical demand | Prespecified application endpoints |
|---|---|---|
| Passage transport and placement | Carry the payload through the existing narrow passage | Minimum carried-payload/wall clearance during traversal; forbidden contacts; completion; placement error |
| Precision placement | Transport and release inside a 152 by 62 mm target; 140 by 50 mm payload | Entire oriented footprint inside target, center error at most 5 mm, height error and settled speed; completion and forbidden contacts |
| Stacking | Place payload on a free, unwelded 180 by 120 by 60 mm base block | Payload supported on the actual block, full footprint on block, height agreement, settled velocities, base translation at most 5 mm and tilt at most 3 degrees; robot/base contacts forbidden |

The two added tasks use an open workspace. The stack controller knows only nominal base geometry. A conservative payload floor at the nominal block top is applied throughout the horizon; robot/table constraints retain the actual table height. This is a limited known-support stacking task, not general uncertain contact planning. Independent geometry auditing includes robot/base pairs. Base motion is evaluation truth only. Physical replay requires the support, contact and settled-speed checks to pass at every physics sample over the final one second; final-frame checks alone are insufficient.

## Sensing conditions and analysis
Keep task and sensing condition as separate factors. Prepare nominal, noise-only, outage-only and combined conditions. For passage retain the original [1.5,7.0] s noise window and [4.4,5.2] s outage. For the added tasks use [6.0,10.5] s noise and [7.2,8.0] s outage, intended to overlap lowering. Noise multiplies standard deviation by four. Both cameras drop out together. Do not give fault schedules or simulator truth to the controller.

Before any fault batch, verify actual fault overlap with executed phase and held state, and perform a covariance-only margin-response probe at the task-relevant constraint. A planned time window is not evidence of exposure. Use held [6,9) s as the proposed added-task calibration window, checking completeness and phase per episode. Evaluate recovery separately, separating held and released objects. Do not pool task-specific windows or reinterpret post-release filter errors as grasp-offset calibration.

Primary estimation endpoint: paired absolute 95% position coverage error; also report coverage curves, NEES, RMSE, uncertainty volume, adaptation/recovery lag and missing data. Application endpoints are task-specific above, with paired seed-level intervals, all-case success denominators, failure timing and solver rejection rates. Trace estimated covariance -> constraint margin -> planned target -> executed payload -> local clearance/placement/stability. Preserve negative findings; tighter covariance does not imply improved manipulation.

## Bounded admission stage
Freeze configuration, source hashes, runtime, four-case order and seeds before running. First check all reference trajectories against native collision geometry at 20 ms sampling, requiring 3 mm forbidden-pair clearance; this is kinematics only. Then run at most four nominal episodes: precision G-F/G-A, stack G-F/G-A, one shared development seed. Stop the remaining cases for a task after any nominal, numerical, clearance, or execution failure; retain failed cases. No retries, seed replacement, geometry search or comparative fault batch in this stage.

A nominal admission pass requires completed placement, no rejected optimizer update, no forbidden contact and nonnegative independent full-physics minimum clearance. Stack additionally requires the support checks. A passed single seed establishes setup viability only. Before evaluation, freeze a separate sample-size plan using a practically meaningful endpoint effect and paired variance; account for task multiplicity. Do not choose sample size by repeatedly checking significance.

## Evidence and media
Save full physics states, commands, estimates, solver logs, configuration and checksums for every case. Record representative videos from a prespecified seed and camera, synchronized with uncertainty and control traces; retain failures as well. Show task geometry, phase-colored trajectories, all-seed paths, coverage/sharpness curves, task-specific paired outcomes and representative failure frames. Videos are qualitative evidence; tables and paired analyses support claims.
