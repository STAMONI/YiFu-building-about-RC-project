#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
exec /usr/bin/python3 -B "$ROOT/scripts/observe.py" "${@:-slam}"
