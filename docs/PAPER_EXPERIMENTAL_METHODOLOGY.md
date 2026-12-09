## IV. EXPERIMENTAL METHODOLOGY

The experiment evaluates two distinct questions: whether online measurement-noise adaptation improves position uncertainty under sensing disturbances, and whether those changes improve manipulation within a common controller. The primary comparison concerns posterior coverage accuracy; manipulation provides a separate application endpoint. Setup development, local mechanism checks, and fresh comparative trials are kept separate. The earlier estimator-only and manipulation studies are not pooled with the evaluation described here.

### A. Manipulation Task and Controlled Sensing Disturbances

The task is simulated in MuJoCo 3.2.7 using a fixed-base, seven-degree-of-freedom Franka manipulator. The robot lifts an attached rectangular payload, transports it between two walls, and releases it into a target region on a table. The 0.15 kg payload measures 140 × 50 × 60 mm. The table is 760 mm high; the walls extend 400 mm above its surface and define a passage with 220 mm internal width and 100 mm length. The nominal transport height places the payload center 345 mm above the table, while a 365 mm center-height ceiling prevents bypassing the passage over the walls. The target region measures 200 × 140 mm.

Attachment is implemented by an ideal weld with an initially uncertain tool-frame displacement. Independent seed blocks generate hidden displacement samples from the declared zero-mean Gaussian prior, with standard deviations of 12, 12, and 3 mm along the tool-frame axes. The realized displacement is unavailable to the controller. This setup evaluates localization and transport with an uncertain attachment transform, rather than physical grasp acquisition or slip estimation.

The controller receives encoder information and synthetic object-pose observations associated with wrist-mounted and overview cameras. The nominal position-noise model has a 3 mm base standard deviation with geometry-dependent scaling for distance, camera speed, and image location. Rendered images are used for visualization, not as inputs to a learned or geometric pose detector. Simulator truth is used to generate observations and independently evaluate errors; the controller receives the resulting noisy observations and public sensor parameters, not the hidden object state or fault schedule.

Two sensing conditions are evaluated. The nominal condition, S0, contains no scheduled degradation. In S2, observation-noise standard deviation is multiplied by four during simulation time \([1.5,7.0)\) s, corresponding to a sixteenfold variance increase wherever the noise multiplier applies. Both cameras are suppressed during \([4.4,5.2)\) s. Geometric visibility can additionally affect observation availability. No camera delay, external force disturbance, or mobile-base motion is imposed. S2 tests the combined disturbance; it does not isolate the individual causal effects of increased noise and observation loss.

Both methods use the same observation-loss guard. When neither camera supplies an observation, the controller pauses reference progress and holds the previous servo position target while continuing estimator prediction. Reference motion resumes after three consecutive control updates with an available observation. The fault clock follows simulation time rather than the paused reference clock. Consequently, the experiment concerns uncertainty-aware transport with a shared hold-and-reacquisition policy, not uninterrupted traversal without vision or a certified emergency stop.

The common controller uses a three-step horizon with a 100 ms prediction interval and control period. Physics is integrated at 2 ms intervals. Gaussian object/table and input constraints use separate horizon risk budgets of 0.05; these are modeling parameters rather than validated episode-risk levels. The deterministic obstacle clearance is 10 mm. Both methods share the objective, reference, geometry, forecast model, solver settings, and acceptance rules. The held-object nonlinear program uses an exact Hessian, a maximum of 400 iterations, and a 5 s CPU-time limit. Simulation pauses during optimization, and rendering is disabled during collection. Reported computation times therefore do not establish real-time execution at the configured control period.

### B. Setup Validation and Paired Evaluation

A meaningful application comparison requires nominal execution, uncertainty-sensitive planning, and actual disturbance exposure. These prerequisites were examined before freezing the fresh trials. A retired-seed nominal episode verified task completion on the wider-passage fixture. A saved-state intervention then compared two optimizations with identical initial state, estimated mean, objective, initialization, and supporting planes, while multiplying only the object-position covariance supplied to the constraint margins by four. This intervention changed both object/obstacle and object/table margins, not one wall margin in isolation. Its local motion response is supporting mechanism evidence rather than an additional independent evaluation sample.

The setup does not isolate payload constraints over the entire transport: gripper constraints can bind during earlier approach. Instead, the documented validation targets a payload-active interval with positive gripper-constraint slack at the selected probe. Two retired-seed fault episodes additionally checked the feasibility of passage-overlapping disturbances. Neither these episodes nor the saved-state optimizations contributes to the fresh paired estimates.

The frozen evaluation contains 30 independent seed blocks. Each block is executed with fixed noise scaling (G-F) and adaptive noise scaling (G-A), under both S0 and S2, giving 120 prescribed episodes. Within a block, all four cases share the initial grasp and sensor random seeds. Sensor draws are consumed even when frames are unavailable, preserving the alignment of underlying random innovations. Nevertheless, actual observations need not be identical between methods: their trajectories, camera geometry, and visibility can differ. This is a paired closed-loop comparison, not a replay comparison on identical observation streams.

Blocks are executed in increasing index, with S0 preceding S2. Method order alternates by block and condition parity, giving each method the first position 15 times per condition. The order is counterbalanced deterministically, not randomized. The case list, sources, configuration, and analysis rules were frozen before collection. No scientific failure is retried, replaced, or used to trigger parameter tuning. Scientific failures remain outcomes and do not cancel later cases; infrastructure or data-integrity errors instead stop collection for explicit recovery. Thirty blocks constitute a fixed resource-limited design, not a powered equivalence or rare-collision study.

Fault exposure is checked against the recorded trajectory rather than inferred from the prescribed schedule. S2 requires received noisy observations before center entry and during payload-footprint occupancy, footprint overlap at outage onset with the center before the exit and below the wall top, and all eight scheduled outage updates lacking both observations. Episodes ending before outage onset cannot satisfy exposure. All cases remain in the task-success analysis regardless of exposure. A separate sensitivity analysis uses pairs for which both methods satisfy exposure, recognizing that this subset can be selected by controller behavior. At least 24 such pairs are required for the prespecified interpretation concerning passage-overlapping outages.

### C. Endpoints, Statistical Analysis, and Verification

For seed block \(i\), method \(m\), and held-object update \(k\), let \(e_{imk}=\hat p_{imk}-p_{imk}^{\mathrm{true}}\). Calibration is evaluated using the recorded world-position posterior covariance, including the common encoder-position covariance floor. Define

\[
\eta_{imk}=e_{imk}^{\top}(P_{imk}^{p})^{-1}e_{imk},\qquad
\hat c_{im}(\gamma)=\frac{1}{T_{im}}
\sum_{k\in\mathcal W}\mathbf 1\{\eta_{imk}\leq\chi^2_{3,\gamma}\}. \tag{16}
\]

The primary window is \(\mathcal W=[1.5,7.0)\) s, containing 55 scheduled posterior updates. An update during an outage is still included: it reports the propagated estimate without a measurement correction. The primary per-seed outcome is \(a_{im}=|\hat c_{im}(0.95)-0.95|\), and the adaptive-minus-fixed contrast is

\[
\hat\Delta_{\mathrm{cal}}
=\frac{1}{|\mathcal I|}\sum_{i\in\mathcal I}
\left(a_{i,\mathrm{G-A}}-a_{i,\mathrm{G-F}}\right), \tag{17}
\]

where \(\mathcal I\) contains pairs with complete windows for both methods. Negative values favor adaptation on this endpoint. This is the mean of paired absolute coverage errors, not the absolute error of pooled coverage. Even a correctly calibrated process can have nonzero per-seed absolute error because each window is finite and temporally dependent; the endpoint measures empirical coverage agreement at the declared window scale.

A complete window requires every expected timestamp and the held-object phase throughout the window. Partial trajectories are not substituted for the full window. The prespecified primary interpretation requires at least 24 complete pairs. Alongside the complete-pair estimate, full-30-pair identification bounds retain observed outcomes and allow each missing coverage-error value to vary over \([0,0.95]\). These bounds describe missing-outcome uncertainty and are distinct from sampling confidence intervals.

Confidence intervals for continuous endpoints use 10,000 percentile bootstrap resamples of whole seed blocks, with a frozen resampling seed. Each resample preserves method, condition, and within-episode temporal dependence; complete pairs are reweighted within the resample. Control updates are never counted as independent experimental replicates. The number of eligible pairs and usable bootstrap draws accompanies each estimate. Secondary windows are baseline \([1.0,1.5)\), outage \([4.4,5.2)\), and recovery \([7.0,8.5)\) s, containing 5, 8, and 15 updates, respectively. Matching windows are evaluated under S0. These windows are descriptive, and the outage window is nested within the primary window.

Complementary estimator metrics include coverage at 50%, 80%, 90%, 95%, and 99%; mean NEES; directional normalized errors; Gaussian negative log-likelihood; and uncertainty volume. The nominal 95% ellipsoid volume is \(V_{95}=(4\pi/3)(\chi^2_{3,0.95})^{3/2}\sqrt{\det P^p}\). Position RMSE is computed as

\[
\operatorname{RMSE}_m
=\sqrt{\frac{1}{|\mathcal I|}\sum_{i\in\mathcal I}
\left(\frac{1}{T_{im}}\sum_{k\in\mathcal W}\|e_{imk}\|_2^2\right)}. \tag{18}
\]

Thus, seeds receive equal weight before the square root; per-seed RMSE values are not averaged. RMSE and its adaptive-minus-fixed contrast are recomputed inside each bootstrap replicate. Coverage and sharpness are interpreted together, and Gaussian likelihood values are diagnostic scores rather than evidence that adaptive errors are exactly Gaussian.

The application endpoint is strict manipulation success. Success requires completion of the reference sequence, valid passage traversal, no forbidden contact under the existing contact criterion, successful settled placement, and nonnegative minimum independently measured forbidden-geometry clearance. Placement requires the full oriented payload footprint inside the target, center error no greater than 10 mm horizontally and 8 mm vertically, and final linear and angular speeds no greater than 0.03 m/s and 0.15 rad/s. Completion alone is not success. The additional nonnegative-distance condition prevents the existing contact penetration tolerance from admitting a negative sampled clearance as a strict success. The 3 mm engineering admission threshold is not substituted for this evaluation endpoint.

For binary outcomes \(Y_{im}\), the S2 application contrast uses all 30 pairs:

\[
\hat\Delta_{\mathrm{task}}
=\frac{1}{30}\sum_{i=1}^{30}
\left(Y_{i,\mathrm{G-A}}-Y_{i,\mathrm{G-F}}\right). \tag{19}
\]

Let \(p_+\) denote the probability of adaptive-only success and \(p_-\) the probability of fixed-only success. Since \(\Delta_{\mathrm{task}}=p_+-p_-\), a conservative 95% interval is constructed from Bonferroni-simultaneous 97.5% Clopper–Pearson intervals for the two discordance probabilities. If these intervals are \([L_+,U_+]\) and \([L_-,U_-]\), the resulting interval is \([L_+-U_-,U_+-L_-]\). This retains nonzero uncertainty even when no discordant pairs occur. Matching success counts are therefore not interpreted as equivalence. Marginal success proportions additionally receive exact binomial intervals.

Placement error, duration, clearance, solver reliability, observation holds, and constraint activity are secondary outcomes. Paired continuous task contrasts use jointly completed episodes, with denominators reported and all individual final outcomes retained. An accepted plan is classified as near-active for an object/obstacle constraint when its minimum corresponding slack is at most 1 mm; this diagnostic is not an exclusion rule. Secondary intervals are descriptive and do not support unadjusted multiple-endpoint superiority claims.

Every episode records physics states, observations, posterior moments, plans, margins, solver decisions, and source identity. Independent checks reconstruct sensor random draws, verify posterior scoring, and replay recorded physics transitions. Native geometry distances are evaluated at the 2 ms physics samples for robot/obstacle, distal robot/table, and payload/obstacle pairs. Intended object/table support, robot/object attachment, base/table mounting, self-collision, floor, and table-leg pairs are excluded. Positive sampled clearance does not establish continuous swept-volume separation or a calibrated collision probability.

The reproducibility archive retains all case summaries and posterior logs, frozen sources and analysis inputs, and selected full replay recordings; the remaining full recordings are retained locally. Media selection is fixed in advance: the first block's two S2 cases and the earliest strict failure in execution order, if any, with snapshots at specified fault-related times and the final state. This preserves representative protocol-selected examples without choosing only successful or visually favorable outcomes.
