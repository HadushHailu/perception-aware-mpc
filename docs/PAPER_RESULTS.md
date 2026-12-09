## V. RESULTS

All 120 prescribed episodes were collected and retained without seed replacement or scientific retries. Every episode completed its reference sequence, and all four analysis windows were complete for both methods in every seed block. Consequently, each paired window contrast uses all 30 blocks, and all 10,000 bootstrap draws are usable. All 60 S2 episodes satisfied the actual fault-exposure criteria, including payload-footprint overlap at outage onset and the eight scheduled missing-observation updates. The exposed-pair sensitivity analysis therefore contains the same 30 pairs as the full S2 comparison. These checks establish that the comparison was not restricted to episodes that avoided the sensing disturbance.

### A. Calibration Accuracy and Uncertainty Sharpness

In S2, the mean per-seed absolute error in nominal 95% coverage was 71.42 percentage points for fixed covariance and 6.00 percentage points for adaptive covariance. The primary adaptive-minus-fixed contrast was −65.42 percentage points, with a paired-bootstrap 95% confidence interval of [−71.33, −58.76]. Thus, adaptation substantially reduced the prespecified empirical coverage-error endpoint. With no missing windows, the full-pair missing-outcome identification bounds collapse to the observed contrast; they do not replace its sampling confidence interval.

Table I reports complementary diagnostics over the same noisy interval. Position RMSE decreased from 5.535 to 2.693 mm, with a paired difference of −2.842 mm [−3.179, −2.466]. Observed coverage of the nominal 95% ellipsoid increased from 23.58% to 98.18%, while mean NEES decreased from 21.240 to 2.290. The error reduction therefore accompanied the improvement in coverage; the result was not solely an increase in uncertainty-region size. Nevertheless, mean 95% ellipsoid volume increased from 170.1 to 554.0 mm³, and calibration remained imperfect.

**TABLE I. ESTIMATION AND UNCERTAINTY DURING THE S2 NOISY INTERVAL, [1.5, 7.0) s**

| Endpoint | Fixed covariance, G-F | Adaptive covariance, G-A |
|---|---:|---:|
| Mean per-seed absolute 95% coverage error (pp) | 71.42 [66.39, 76.27] | 6.00 [4.52, 8.61] |
| Position RMSE (mm) | 5.535 [5.154, 5.915] | 2.693 [2.414, 2.989] |
| Observed 95% coverage (%) | 23.58 [18.73, 28.61] | 98.18 [94.91, 99.94] |
| Observed 50% coverage (%) | 6.91 [4.12, 10.00] | 63.58 [52.73, 74.00] |
| Mean NEES | 21.240 [18.319, 24.307] | 2.290 [1.843, 2.836] |
| Mean 95% ellipsoid volume (mm³) | 170.1 [156.4, 194.5] | 554.0 [541.6, 567.0] |

*Values in brackets are whole-seed-block percentile 95% bootstrap intervals. Each method has 30 complete blocks and 55 updates per block. RMSE is the square root of the equal-seed mean squared error. “pp” denotes percentage points. Intervals for endpoints other than the primary coverage-error contrast are descriptive.*

The multilevel coverage curve in Fig. 3 distinguishes reduced undercoverage from exact calibration. Adaptive 50% ellipsoids contained the true position in 63.58% of updates, and adaptive 95% ellipsoids achieved 98.18% coverage. These aggregate results indicate residual conservatism. In addition, the adaptive mean absolute per-seed coverage error of 6.00 percentage points differs from the 3.18 percentage-point discrepancy obtained by subtracting 95% from aggregate coverage. The prespecified per-seed endpoint retains variation between episodes that aggregate coverage can conceal.

Nominal sensing provides a useful contrast. Over the same [1.5, 7.0) s interval under S0, both methods attained 100% observed 95% coverage and the same 5.00 percentage-point absolute coverage error. Their RMSE values were 1.285 and 1.271 mm, respectively. The descriptive paired RMSE difference was −0.015 mm [−0.029, −0.001], substantially smaller than the S2 effect. Mean ellipsoid volume increased from 147.0 to 158.2 mm³, while observed 50% coverage was already high at 86.85% and 89.39%. Adaptation therefore did not improve the nominal 95% coverage-error endpoint, and both nominal estimates were conservative at the evaluated levels. A degenerate bootstrap interval at 100% coverage reflects the observed sample and does not establish population certainty.

![Calibration and sharpness under sensing faults](/home/hadush/Desktop/Diagnosing_RL_Simulator_Faults/perception_mpc/results/covariance_payload_evaluation_complete_v1/figures/calibration_and_sharpness.png)

*Fig. 3. S2 multilevel coverage, position RMSE, and uncertainty volume. The dotted line in the left panel denotes nominal coverage. Error bars in the remaining panels show descriptive 95% seed-block bootstrap intervals. The outage interval is contained within the noisy interval; the windows are not independent experiments.*

### B. Behavior Through Noise Change, Outage, and Recovery

The time-aligned results in Fig. 4 show similar estimation error before the disturbance, followed by divergence after the noise increase at 1.5 s. In the baseline window, fixed and adaptive RMSE were 1.789 and 1.790 mm. During the noisy interval, fixed-covariance errors increased without a corresponding increase in reported uncertainty sufficient to maintain coverage. Adaptive uncertainty grew more strongly, while estimation error remained lower.

During the [4.4, 5.2) s outage, fixed and adaptive RMSE were 5.940 and 2.828 mm, and nominal 95% coverage was 18.33% and 96.67%, respectively. Both methods propagated uncertainty without receiving observations. Since the adaptive noise multiplier is held during missing observations, these results do not demonstrate noise learning during the outage. They characterize the combined effect of the pre-outage estimates and subsequent prediction under the common hold policy. Mean ellipsoid volume during this interval was 222.0 mm³ for fixed covariance and 662.8 mm³ for adaptive covariance.

In the recovery window [7.0, 8.5) s, after the scheduled noise increase had ended, RMSE was 3.336 mm for fixed covariance and 2.354 mm for adaptive covariance. Corresponding 95% coverage values were 65.11% and 99.56%. Adaptive ellipsoid volume remained elevated at 589.1 mm³, compared with 149.6 mm³ for the fixed variant. The short recovery window therefore shows lower adaptive estimation error alongside persistent conservatism; it does not establish complete recovery to nominal calibration.

All 30 blocks contribute at every displayed held-object update. Actual passage timing and outage exposure are retained in the supplementary timing plot. Because the guard pauses reference progress during missing observations and reacquisition, the fault-condition results describe a controlled interruption of traversal rather than sustained motion without visual updates.

![Estimation error and covariance through sensing disturbances](/home/hadush/Desktop/Diagnosing_RL_Simulator_Faults/perception_mpc/results/covariance_payload_evaluation_complete_v1/figures/sensing_evolution.png)

*Fig. 4. S2 time evolution of position RMSE, square root of the mean covariance trace, empirical 95% coverage, and available seed-block count. Gray shading indicates increased observation noise and purple shading indicates the outage. The dotted coverage reference is 0.95. Curves are descriptive across-block summaries without pointwise confidence bands; neighboring updates are temporally dependent.*

### C. Manipulation Outcomes and Retained Failures

The estimation improvement did not produce a demonstrated manipulation-success advantage. Under S2, each method succeeded in 28 of 30 episodes, with the same 28 paired successes and two paired failures. The adaptive-minus-fixed success difference was 0.00 percentage points, with a conservative paired 95% interval of [−13.59, 13.59]. Under S0, each method succeeded in 27 of 30 episodes, again with no discordant method outcomes. The marginal exact 95% success intervals were [77.93%, 99.18%] for each S2 method and [73.47%, 97.89%] for each S0 method. The width of the paired interval precludes an equivalence conclusion.

Table II reports continuous task contrasts. Under S2, mean final horizontal placement error was 7.436 mm for fixed covariance and 7.430 mm for adaptive covariance, yielding a difference of −0.006 mm [−0.073, 0.058]. The minimum-clearance contrast was likewise small, at +0.002 mm [−0.007, 0.014]. Both intervals include zero. Under S0, the clearance contrast was positive but only 0.007 mm, and the placement contrast was 0.025 mm. These descriptive differences do not establish a general manipulation benefit. Every nominal episode lasted 14.0 s, and every S2 episode lasted 15.0 s, with no between-method duration difference.

**TABLE II. ADAPTIVE-MINUS-FIXED CONTINUOUS MANIPULATION CONTRASTS**

| Endpoint | Nominal sensing, S0 | Combined faults, S2 |
|---|---:|---:|
| Final horizontal placement error (mm) | +0.025 [−0.001, +0.051] | −0.006 [−0.073, +0.058] |
| Minimum forbidden-geometry clearance (mm) | +0.007 [+0.00015, +0.019] | +0.002 [−0.007, +0.014] |
| Episode duration (s) | 0.000 [0.000, 0.000] | 0.000 [0.000, 0.000] |

*All contrasts use 30 jointly completed pairs and descriptive 95% whole-block bootstrap intervals. Completed pairs include placement failures; this is not a successful-trial-only analysis. Positive clearance differences favor adaptation, whereas negative placement-error and duration differences favor adaptation. Additional digits preserve the sign of the small nominal-clearance lower bound.*

Across all conditions and methods, 110 episodes satisfied strict success and ten failed placement. There were no incomplete episodes or negative sampled forbidden-geometry clearances. The smallest such clearance across the evaluation was 7.375 mm. Two seed blocks produced placement failures for both methods in both conditions, with final horizontal errors of approximately 46.7 and 53.4 mm. A third block failed only under nominal sensing, for both methods, with a 10.125 mm error just beyond the 10 mm threshold. All ten failures are retained in the task statistics. Their underlying physical cause has not been independently isolated, so the results do not attribute them to a particular grasp, release, or estimation mechanism.

The application outcomes are summarized in Fig. 5. Nearly coincident paired placement and clearance values contrast with the larger estimation differences in Fig. 3. The earlier saved-state mechanism check nevertheless showed that a fourfold increase in object covariance could move the planned payload 4.387 mm outward at the selected horizon stage. That result establishes one local covariance-to-motion response; it is separate development evidence and does not establish a population-level task advantage in these fresh trials.

![Paired manipulation outcomes](/home/hadush/Desktop/Diagnosing_RL_Simulator_Faults/perception_mpc/results/covariance_payload_evaluation_complete_v1/figures/application_outcomes.png)

*Fig. 5. Strict manipulation success with marginal exact 95% binomial intervals, and paired final placement error and minimum clearance. F and A denote fixed and adaptive covariance. Each scatter point represents a completed seed pair, including failed placements; dotted lines denote equal outcomes. Paired success-difference uncertainty is reported in the text and is not inferred from overlap of the marginal intervals.*

Collection required 16,800 optimizer calls, with no rejected plans. Recorded state and physics replay, sensor reconstruction, posterior checks, and source-integrity checks passed. The final audit covered 17,400 posterior records and 870,000 recorded physics transitions; independently recomputed NEES matched the saved values to the reported numerical precision. These checks support the integrity of the comparison while leaving its simulation, sampled-clearance, and offline-execution scope unchanged.
