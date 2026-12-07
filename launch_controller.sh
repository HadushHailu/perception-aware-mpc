#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
# Small dense optimizer matrices run efficiently with one BLAS thread.
export OPENBLAS_NUM_THREADS=1
exec ./.venv/bin/python -m perception_mpc --viewer "$@"
