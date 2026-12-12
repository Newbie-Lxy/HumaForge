#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
cd "$root"
mode=${1:-default}
case "$mode" in
 --generation)
  echo 'The integrated generation backends are scheduled for phase 2. This phase-1 release provides their interfaces.' >&2; exit 2;;
 default|--download-only|--robots-all) ;;
 *) echo 'Usage: bash setup.sh [--download-only|--robots-all|--generation]' >&2; exit 2;;
esac
command -v python3 >/dev/null || { echo 'Python 3.11+ is required.' >&2; exit 1; }
args=(--groups benchmark assets)
[[ "$mode" == --robots-all ]] && args+=(robots)
[[ -n "${HUMAFORGE_RESOURCE_SOURCE:-}" ]] && args+=(--source "$HUMAFORGE_RESOURCE_SOURCE")
python3 scripts/fetch_resources.py "${args[@]}"
if [[ "$mode" == default ]]; then
 python3 -m venv .venvs/core
 .venvs/core/bin/python -m pip install -e '.[robots,test]'
 # The scoring driver converts actions to tensors even during CPU tests.
 .venvs/core/bin/python -m pip install --index-url https://download.pytorch.org/whl/cpu 'torch>=2.4'
 .venvs/core/bin/python scripts/configure.py
 echo 'HumaForge framework and resources are ready. Native simulation requires your compatible runtime; bundled runtime installation arrives in phase 2.'
fi
