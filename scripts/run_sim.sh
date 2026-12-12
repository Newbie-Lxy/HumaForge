#!/usr/bin/env bash
set -euo pipefail
export OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-1}
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-1}
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
python=${HUMAFORGE_SIM_PYTHON:-$root/.venvs/simulation/bin/python}
[[ -x "$python" ]] || { echo 'Set HUMAFORGE_SIM_PYTHON.' >&2; exit 1; }
export PYTHONPATH="$root/src:$root/third_party/robolab${PYTHONPATH:+:$PYTHONPATH}"
cd "$root"
exec "$python" "$root/humadojo/run.py" "$@"
