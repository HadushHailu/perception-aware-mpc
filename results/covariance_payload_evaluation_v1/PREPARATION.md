# Fresh paired evaluation preparation

The evaluation design is frozen and no experiments have started. The
[protocol](COVARIANCE_PAYLOAD_EVALUATION_V1.md) and
[configuration](../configs/covariance_payload_evaluation_v1.json) specify 30
fresh paired seed blocks and 120 total episodes. Compare G-F and G-A under
nominal sensing and combined noise/outage on the unchanged wider-passage setup.

The primary endpoint is the S2 adaptive-minus-fixed difference in mean per-seed
absolute 95% coverage error over [1.5,7) s. Negative values favour adaptation
on this endpoint; coverage, covariance volume and multilevel reliability must
be interpreted together. The all-case strict task-success difference is the
application endpoint, with clearance, placement, duration and runtime as
secondary outcomes.

The freeze fixes method order, windows, complete-window eligibility, worst-case
missing-outcome bounds, whole-pair bootstrap settings, paired binary intervals,
actual fault-exposure checks and media selection. At least 24 of 30 complete
pairs are required for the primary interpretation. At least 24 pairs with
verified exposure in both methods are required to generalize the comparison
to passage-overlapping outages. Failures and missed exposure never cause seed
replacement or exclusion from all-case task success.

This is a resource-limited comparison, not a powered rare-failure or equivalence
trial. If all 30 pairs have matching success outcomes, the frozen conservative
95% interval for the success difference is still approximately
[−13.59, +13.59] percentage points.

Preparation checks pass:

- 120 unique case IDs, 30 shared seed pairs, and 15 first-method appearances per
  method per condition.
- Three targeted tests cover pairing/order, missing-outcome bounds and
  nondegenerate uncertainty when no success outcomes disagree.
- All 61 proposed grasp, sensor and bootstrap seeds pass the recorded
  JSON/JSON.gz seed-field history check. Implicit ranges and external/unrecorded
  runs are not proven fresh by this check.
- Approximately 29.77 GB free disk space at preparation versus 17.6 GB estimated
  requirement including reserve; execution must recheck available capacity.
- The completed mechanism/fault admission archive verifies unchanged.

The frozen input SHA-256 is
`bffebbc3f632dba8d4ad6dc89c6a8e9727a75d7e0b96fa7d84ceb48e3027fe01`.
`outputs/covariance_payload_evaluation_v1/` contains the effective settings,
explicit cases, all-pending ledger, dependencies and source snapshot. The
matching preparation archive is `results/covariance_payload_evaluation_v1/`.
Its status is `prepared_not_executed`: zero robot episodes and zero optimizer
calls. It is a historical preparation receipt, not an evaluation result.

The next implementation step is to qualify the collection and analysis runners
against this manifest, especially source-integrity checks, one-shot execution,
failure retention, early-termination exposure handling and missing-window
analysis. This preparation utility intentionally exposes no robot execution
action. Qualification must precede collection of the frozen 120 cases.
