# Contributing

Use Python 3.12 and the setup in README.md. Run:

```bash
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -t . -v
```

Keep simulator truth in reset, synthetic sensing and evaluation. Controllers
receive public assumptions, encoders and delivered observations. Preserve the
distinction between estimation, tracking and cross covariance.

Specify scenarios, seeds, metrics and settings before running a study. Use a new
output version when sources or settings change. Keep historical manifests and
snapshots unchanged. Include failed trials and numerical failures; final placement
error alone does not establish success.

Raw logs, generated models, environments and credentials are ignored. Commit
reviewed summaries to results/ with protocol and provenance. Active tests live in
tests/; historical source snapshots are evidence, not active code.
