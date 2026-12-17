#!/usr/bin/env bash
set -euo pipefail
driver_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$driver_dir/../piper_shared/build-local.sh" "$driver_dir" "${1:-agilex-piper-dual:local}" "${@:2}"
