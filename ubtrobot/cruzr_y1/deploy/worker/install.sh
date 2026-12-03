#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DEST="/opt/phanthy-motus/ubtrobot/cruzr_y1/worker"
WORKER_USER="${WORKER_USER:-${SUDO_USER:-$(id -un)}}"
WORKER_PYTHON="${WORKER_PYTHON:-$(command -v python3 || true)}"
CHECK_ONLY=false
if [[ "${1:-}" == "--check" && $# -eq 1 ]]; then
  CHECK_ONLY=true
elif [[ $# -ne 0 ]]; then
  echo "Usage: WORKER_USER=<account> WORKER_PYTHON=/absolute/sdk-env/bin/python bash install.sh [--check]" >&2
  exit 2
fi

# Restrict substitutions to values that are unambiguous in systemd unit files.
if [[ ! "$WORKER_USER" =~ ^[a-zA-Z0-9_][a-zA-Z0-9_.-]*\$?$ ]]; then
  echo "Invalid WORKER_USER" >&2
  exit 1
fi
if [[ ! "$WORKER_PYTHON" =~ ^/[a-zA-Z0-9_./-]+$ || ! -x "$WORKER_PYTHON" ]]; then
  echo "WORKER_PYTHON must name an executable absolute Python path (without spaces)." >&2
  exit 1
fi
id "$WORKER_USER" >/dev/null

# Container deploy bundles carry common beside the worker. Repository checkouts
# use the canonical shared source; no maintained copy is introduced here.
LOGSAFE_SOURCE="$SCRIPT_DIR/common/logsafe.py"
if [[ ! -f "$LOGSAFE_SOURCE" ]]; then
  LOGSAFE_SOURCE="$SCRIPT_DIR/../../../../common/logsafe.py"
fi
if [[ ! -f "$LOGSAFE_SOURCE" ]]; then
  echo "Missing common/logsafe.py: copy it to deploy/worker/common/ with the worker bundle." >&2
  exit 1
fi

PRIVILEGED=()
if [[ "$EUID" -ne 0 ]]; then
  PRIVILEGED=(sudo)
fi
AS_WORKER=()
if [[ "$(id -un)" != "$WORKER_USER" ]]; then
  AS_WORKER=(sudo -H -u "$WORKER_USER" --)
fi

# Use the board's vendor-provisioned SDK environment. Never fetch or change it.
# Validation runs as the final service account, before installing any files.
${AS_WORKER[@]+"${AS_WORKER[@]}"} "$WORKER_PYTHON" "$SCRIPT_DIR/check_sdk.py"

render_service() {
  sed -e "s|@WORKER_USER@|$WORKER_USER|g" \
      -e "s|@WORKER_PYTHON@|$WORKER_PYTHON|g" \
      "$SCRIPT_DIR/cruzr-y1-rosa-worker.service"
}

if $CHECK_ONLY; then
  render_service
  exit 0
fi

# Sources belong to root, independently of the selected runtime account.
${PRIVILEGED[@]+"${PRIVILEGED[@]}"} install -d -o root -g root -m 0755 "$DEST"
${PRIVILEGED[@]+"${PRIVILEGED[@]}"} install -d -o root -g root -m 0755 "$DEST/common"
${PRIVILEGED[@]+"${PRIVILEGED[@]}"} install -o root -g root -m 0644 "$LOGSAFE_SOURCE" "$DEST/common/logsafe.py"
for source in main.py behavior.py check_sdk.py; do
  ${PRIVILEGED[@]+"${PRIVILEGED[@]}"} install -o root -g root -m 0644 "$SCRIPT_DIR/$source" "$DEST/$source"
done
SERVICE_FILE="$(mktemp)"
trap 'rm -f "$SERVICE_FILE"' EXIT
render_service > "$SERVICE_FILE"
${PRIVILEGED[@]+"${PRIVILEGED[@]}"} install -o root -g root -m 0644 "$SERVICE_FILE" /etc/systemd/system/cruzr-y1-rosa-worker.service
${PRIVILEGED[@]+"${PRIVILEGED[@]}"} systemctl daemon-reload
${PRIVILEGED[@]+"${PRIVILEGED[@]}"} systemctl enable cruzr-y1-rosa-worker.service
# restart starts a new install and reloads an already running worker on upgrade.
${PRIVILEGED[@]+"${PRIVILEGED[@]}"} systemctl restart cruzr-y1-rosa-worker.service
curl --fail --silent --retry 10 --retry-delay 1 --retry-connrefused http://127.0.0.1:18748/health
printf '\n'
