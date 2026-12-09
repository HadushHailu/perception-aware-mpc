# Passage-width comparison results

Directional projection reduced optimizer rejections and recorded collisions in
the narrowest opening, but did not produce reliably valid control. At 140 mm,
strict success was **1/6 directional versus 0/6 spectral**; rejected solves remain
failures under the predeclared criterion. The 180 and 220 mm openings passed all
six episodes per method. This is a small empirical pilot, not a safety guarantee.

## Matched design and outcomes

36 episodes, 18 pairs: three widths, three fresh grasp/sensor seed pairs, nominal
sensing and combined 300 ms delay + 4x noise [4,7) s + dropout [5,6.2) s. Both
methods use the same frozen empirical covariance, risk parameter 0.05, estimator,
weights, common waypoints and workspace ceiling. All 36 traversed the opening
without bypass and achieved the 10 mm placement criterion. Strict success also
requires completion, no recorded collision and zero rejected optimizer solves.
Physical task success excludes solver validity but still requires no collision.

Counts below are **spectral / directional**. Rejections count solves, not episodes.

| Width | Sensing | Strict success | Physical task success | Collision episodes | Rejected solves |
|---|---|---|---|---|---|
| 220 mm | nominal | 3/3 / 3/3 | 3/3 / 3/3 | 0 / 0 | 0 / 0 |
| 220 mm | combined | 3/3 / 3/3 | 3/3 / 3/3 | 0 / 0 | 0 / 0 |
| 180 mm | nominal | 3/3 / 3/3 | 3/3 / 3/3 | 0 / 0 | 0 / 0 |
| 180 mm | combined | 3/3 / 3/3 | 3/3 / 3/3 | 0 / 0 | 0 / 0 |
| 140 mm | nominal | 0/3 / 0/3 | 1/3 / 3/3 | 2 / 0 | 44 / 3 |
| 140 mm | combined | 0/3 / 1/3 | 2/3 / 3/3 | 1 / 0 | 44 / 4 |

At 140 mm the totals are 88 versus 7 rejected solves (92% fewer), and 3/6 versus
0/6 recorded collision episodes. All three collisions involved left wall/link6,
with maximum recorded penetration 0.59–0.74 mm, above the fixed 0.5 mm collision
threshold. The object itself passed the opening. The controller constrains object
and hand proxies, not every arm link; object clearance cannot establish arm safety.

Across the six 140 mm trials per method, mean XY error was 4.086 versus 4.068 mm;
that difference is negligible. Mean path length was 1.107 versus 1.033 m. Mean
solve time was 69.1 versus 69.6 ms, with 109 versus 54 missed 100 ms deadlines out
of 840 solves per method. Offline physics does not advance during optimization;
these runs do not establish real-time operation. At the two wider openings,
directional solves were slower on average despite the same task outcomes.

## Constraint activity and clearance

Activity is accepted held-plan nodes with slack <=1 mm. Rejected hold plans are
excluded, and per-run eligible counts are retained in the report. These are
optimizer activity rates, not physical collision probabilities. Table/ceiling
activity is retained in the report as well.

| Width | Sensing | Active object/wall nodes (%) S / D | Active hand/wall nodes (%) S / D | Worst aperture footprint clearance (mm) S / D |
|---|---|---|---|---|
| 220 | nominal | 0.00 / 0.00 | 0.00 / 0.00 | 73.52 / 73.51 |
| 220 | combined | 0.00 / 0.00 | 0.00 / 0.00 | 73.93 / 73.94 |
| 180 | nominal | 0.28 / 0.00 | 0.00 / 0.00 | 53.51 / 53.51 |
| 180 | combined | 0.37 / 0.00 | 0.00 / 0.00 | 53.92 / 53.94 |
| 140 | nominal | 4.83 / 3.03 | 0.22 / 1.47 | 20.78 / 36.79 |
| 140 | combined | 4.46 / 2.85 | 0.22 / 1.44 | 19.77 / 37.18 |

At 140 mm, mean recorded object margins were approximately 16.23 versus 12.42 mm.
Both methods encounter active wall constraints. Directional projection reduces
the object constraint's conservatism, while deterministic hand constraints become
more active. Different accepted-plan denominators matter because spectral rejects
more solves. This supports an empirical feasibility benefit in this fixture;
it does not prove robustness under other motions, geometries or uncertainty.

![Passage comparison](../results/passage_width_v2/figures/passage_comparison.png)

## Clearance metric diagnostic

The protocol called `mj_geomDistance` an exact geometry distance. A post-run
controlled check found that wording unjustified for this MuJoCo 3.2.7 setup:
at the center of the 140 mm opening, an identity-oriented box gives 45.000 mm
both analytically and through the API. With a small rotation, the independently
computed lateral gap is 44.811 mm while the API reports 22.405 mm. These are the
same separated boxes. The diagnostic is saved in `distance_diagnostic.json`.

Raw API distances are preserved, labeled as engine-reported values, and are not
used here as exact physical clearance. The table instead uses the independently
computed minimum opening clearance `width/2 - abs(x-center_x) - (abs(R)@half_size)[0]`
while the object overlaps the wall span. Passage/bypass scoring already used
this footprint measure. Contact events, placement, solver outcomes, optimization
constraints and trial counts are unaffected by this reporting diagnostic. The
engine discrepancy also means the reset distance magnitudes are engine values;
the selected fixture passed the same predeclared reset criterion at every width.

## Setup provenance and validation

The v1 fixture intersected link5 at reset. It was stopped after eight completed
episodes and excluded from every table above; its original source and partial
outcomes remain in `results/passage_width_setup_diagnostic_v1`. A reset-only scan
selected x=0.40 m by the predefined minimum-clearance rule; no corrected controller
outcomes selected that location. The shifted exit waypoint needed a 20 mm y
adjustment to be reachable. Both corrections were documented before v2 ran.

Nine actual width/seed resets passed preflight before either policy moved.
All 81 unit tests passed before the run. The archive audit reconstructed every
report row from raw logs, checked 59 source hashes and their saved snapshots,
checked 58,320 recorded margins and covariance finiteness/positive semidefiniteness,
and verified identical initial beliefs, covariance forecasts and hidden offsets
within all 18 controller pairs. Minimum accepted-plan slack was -0.000654 mm,
consistent with numerical constraint tolerances. Current editorial clarifications
of distance wording postdate the frozen as-run snapshot.

## Interpretation and next step

The result supports keeping directional projection as an experimental option
for constrained passages. It does not justify changing the default or claiming
a calibrated 5% collision bound: five of six narrow directional trials still
had rejected solves, the empirical covariance previously failed faster-motion
coverage tests, and the physical sensors are synthetic poses with no occlusion.
Grasp and object dynamics still use the ideal weld until release.

Next, improve feasibility handling and include the arm links implicated in the
contacts, then validate on a new fixed seed set. Risk-budget sweeps should follow
coverage validation; changing a nominal risk parameter alone cannot establish
chance-constraint calibration. Keep this benchmark frozen for comparison.

Evidence: [report](../results/passage_width_v2/report.json),
[per-seed pairs](../results/passage_width_v2/pairs.csv),
[audit](../results/passage_width_v2/audit.json), and
[protocol](PASSAGE_WIDTH_SPEC.md). Raw logs remain in
`outputs/runs/passage_width_v2`; the compact archive includes individual results,
reset checks, covariance model and as-run source/configuration snapshots.
