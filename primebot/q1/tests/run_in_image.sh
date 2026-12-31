#!/usr/bin/env bash
# Run in a disposable Q1 test container with this checkout mounted.
set -eo pipefail
source /opt/ros/humble/setup.bash
source /ros_ws/install/setup.bash
source /q1_ws/install/setup.bash
tests_dir="$(cd "$(dirname "$0")" && pwd)"
cd "$tests_dir/../../.."
export PYTHONPATH="$PWD:${PYTHONPATH:-}"
# Keep test-only packages out of the released driver and use the system ROS ABI.
deps="$(mktemp -d)"
trap 'rm -rf "$deps"' EXIT
if ! /usr/bin/python3 -c 'import pytest; from jsonschema import Draft202012Validator'; then
    if ! /usr/bin/python3 -m pip --version >/dev/null 2>&1; then
        apt-get update
        apt-get install -y --no-install-recommends python3-pip
    fi
    /usr/bin/python3 -m pip install --target "$deps" -r "$tests_dir/requirements.txt" 'pytest>=7,<9'
    export PYTHONPATH="$deps:$PYTHONPATH"
fi
/usr/bin/python3 -m pytest -q "$tests_dir" "$@"
