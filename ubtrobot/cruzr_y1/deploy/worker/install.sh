#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DEST="/opt/phanthy-motus/ubtrobot/cruzr_y1/worker"

command -v uv >/dev/null || {
  echo "uv is required on the navigation board; install it using the Cruzr Y1 developer guide." >&2
  exit 1
}

sudo install -d -o "$(id -un)" -g "$(id -gn)" "$DEST"
sudo install -m 0644 "$SCRIPT_DIR/main.py" "$DEST/main.py"
sudo install -m 0644 "$SCRIPT_DIR/behavior.py" "$DEST/behavior.py"
sudo install -m 0644 "$SCRIPT_DIR/pyproject.toml" "$DEST/pyproject.toml"
cd "$DEST"
uv sync
sudo install -m 0644 "$SCRIPT_DIR/cruzr-y1-rosa-worker.service" /etc/systemd/system/cruzr-y1-rosa-worker.service
sudo systemctl daemon-reload
sudo systemctl enable --now cruzr-y1-rosa-worker.service
curl --fail --silent http://127.0.0.1:15741/health
printf '\n'
