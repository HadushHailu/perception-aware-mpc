# Nominal implementation check

One deterministic episode per method, using the default scene/task configuration.
These are engineering checks, not independent statistical trials or paper results.

| Metric | Scripted reference | Kinematic NMPC |
|---|---:|---:|
| Task completed and placed | Yes | Yes |
| Disallowed environment collision | No | No |
| Placement XY error | 2.41 mm | 12.79 mm |
| Simulated duration | 14 s | 14 s |
| Object path length | 0.871 m | 0.798 m |
| Optimizer solves | N/A | 700 |
| Optimizer failures | N/A | 0 |
| Mean solve time | N/A | 57.29 ms |
| Maximum solve time | N/A | 114.61 ms |
| Missed 20 ms solve deadlines | N/A | 700 of 700 |

The NMPC pilot passes the nominal task criteria but has poorer placement accuracy
than the scripted reference, and exceeds its control-period budget. The kinematic
predictor omits servo dynamics; model mismatch is a hypothesis to investigate,
not an established explanation for the error. Timing includes optimization setup
and was measured on this host with one BLAS thread; it is hardware/load dependent.

Raw results and optimizer logs are under `outputs/nominal_transport` and
`outputs/nmpc_transport`. Both runs use an ideal initial grasp. No claims of
robustness, perception awareness, or stochastic constraint satisfaction follow.

Validation completed: six checks covering task success/repeatability, timeout,
collision failure, NMPC derivatives, encoder-state dependence, and solver fallback.

Next: measure predictor/servo tracking mismatch and reduce optimization overhead
before choosing the final control rate and adding uncertainty.
