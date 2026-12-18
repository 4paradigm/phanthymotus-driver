#!/usr/bin/env bash
set -euo pipefail
ROOT=/opt/phanthy-motus/data/a3-relay
PIDFILE=$ROOT/relay.pid
CHILD_PIDFILE=$ROOT/relay.child.pid
SOURCE=/work/agibot/A3/jazzy_relay.py
HOST_SOURCE=/proc/1/root/tmp/a3-jazzy-relay.py
HOST_LOGSAFE=/proc/1/root/tmp/logsafe.py
HOST_PROFILE=$ROOT/dds-profile.xml
mkdir -p "$ROOT"
case "${1:-start}" in
start)
  if [[ -f "$PIDFILE" ]] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null \
      && grep -q "Jazzy input ready" "$ROOT/relay.log" 2>/dev/null \
      && cmp -s "$SOURCE" "$HOST_SOURCE" \
      && cmp -s /work/agibot/A3/spatial_cloud.py /proc/1/root/tmp/spatial_cloud.py \
      && cmp -s /work/agibot/A3/depth_image.py /proc/1/root/tmp/depth_image.py; then exit 0; fi
  if [[ -f "$CHILD_PIDFILE" ]]; then kill "$(cat "$CHILD_PIDFILE")" 2>/dev/null || true; fi
  if [[ -f "$PIDFILE" ]]; then kill "$(cat "$PIDFILE")" 2>/dev/null || true; fi
  rm -f "$PIDFILE" "$CHILD_PIDFILE"
  # Keep the host-side log bounded; Docker's rotation does not cover this
  # file because the relay lives in the host mount namespace.
  if [[ -f "$ROOT/relay.log" ]] && [[ $(stat -c %s "$ROOT/relay.log" 2>/dev/null || echo 0) -gt 10485760 ]]; then
    mv -f "$ROOT/relay.log" "$ROOT/relay.log.1" || true
  fi
  : > "$ROOT/relay.log"
  # Files created in the container's mount namespace are invisible after a
  # mount-namespace switch.  Write the relay into the host root via /proc/1/root
  # instead, then enter the host root (without -m) so the host Jazzy install and
  # /tmp path are visible.  PID/network namespaces are still entered for DDS.
  cp "$SOURCE" "$HOST_SOURCE"
  cp /work/agibot/A3/spatial_cloud.py /proc/1/root/tmp/spatial_cloud.py
  cp /work/agibot/A3/depth_image.py /proc/1/root/tmp/depth_image.py
  # The relay runs with the host Python, outside /work. Ship the same atomic,
  # control-character-safe log writer as a single module beside the entrypoint.
  cp /work/common/logsafe.py "$HOST_LOGSAFE"
  # The container-generated profile lives under /work and is invisible after
  # nsenter switches to the host root. Materialize a host-visible copy so the
  # Jazzy participant keeps the same robot-NIC/loopback whitelist.
  if [[ -f /work/agibot/A3/dds-profile.xml ]]; then
    cp /work/agibot/A3/dds-profile.xml "$HOST_PROFILE"
  fi
  # Do not let nsenter inherit a removed container cwd.  Also avoid a login
  # shell: host profiles can re-source the container's Humble environment.
  cd /tmp
  # Run the host Jazzy relay under a lightweight watchdog with exponential
  # backoff so an unexpected crash recovers automatically without spinning.
  (
    backoff=1
    child_pid=""
    cleanup() {
      if [[ -n "$child_pid" ]]; then
        kill "$child_pid" 2>/dev/null || true
        wait "$child_pid" 2>/dev/null || true
      fi
      rm -f "$CHILD_PIDFILE"
      exit 0
    }
    trap cleanup TERM INT
    while true; do
      started_at=$(date +%s)
      nsenter -t 1 -r -u -n -p -- /usr/bin/bash --noprofile --norc -c \
        'set -e
         cd /tmp
         # The launcher inherits the Humble process environment.  Jazzy setup
         # rejects a preselected ROS_DISTRO and its setup files use optional
         # variables that are not compatible with bash -u.
         unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION AMENT_PREFIX_PATH
         unset COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
         unset AMENT_TRACE_SETUP_FILES AMENT_TRACE_SETUP
         if [ -f /opt/phanthy-motus/data/a3-relay/dds-profile.xml ]; then
           export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/phanthy-motus/data/a3-relay/dds-profile.xml
         else
           echo "[relay] ERROR: constrained FastDDS profile not found" >&2; exit 40
         fi
         export ROS_HOME=/opt/phanthy-motus/data/a3-relay/ros-home
         export ROS_LOG_DIR=/opt/phanthy-motus/data/a3-relay/ros-log
         mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
         if [ -f /opt/ros/jazzy/setup.sh ]; then
           . /opt/ros/jazzy/setup.sh
         elif [ -f /opt/ros/jazzy/setup.bash ]; then
           . /opt/ros/jazzy/setup.bash
         else
           echo "[relay] ERROR: host Jazzy setup not found" >&2; exit 41
         fi
         python3 -c "import rclpy, sensor_msgs" || {
           echo "[relay] ERROR: host Jazzy rclpy/sensor_msgs unavailable" >&2; exit 42;
         }
         exec python3 /tmp/a3-jazzy-relay.py' &
      child_pid=$!
      echo "$child_pid" > "$CHILD_PIDFILE"
      set +e
      wait "$child_pid"
      rc=$?
      set -e
      child_pid=""
      rm -f "$CHILD_PIDFILE"
      # Fatal host environment errors must exit immediately so start fails fast.
      if [[ "$rc" -eq 40 || "$rc" -eq 41 || "$rc" -eq 42 ]]; then
        exit "$rc"
      fi
      ran_for=$(( $(date +%s) - started_at ))
      if [[ "$ran_for" -ge 30 ]]; then
        backoff=1
      fi
      echo "[relay] watchdog: relay exited rc=$rc after ${ran_for}s; restarting in ${backoff}s" >&2
      sleep "$backoff"
      backoff=$(( backoff < 10 ? backoff * 2 : 10 ))
      if [[ "$backoff" -gt 10 ]]; then backoff=10; fi
    done
  ) >>"$ROOT/relay.log" 2>&1 &
  echo $! > "$PIDFILE"
  for _ in {1..100}; do
    if grep -q "Jazzy input ready" "$ROOT/relay.log" 2>/dev/null; then
      echo "[relay] host Jazzy relay ready pid=$(cat "$PIDFILE") domain=232"
      exit 0
    fi
    if ! kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
      echo "[relay] ERROR: host Jazzy relay exited; see $ROOT/relay.log" >&2
      tail -20 "$ROOT/relay.log" >&2 || true
      exit 43
    fi
    sleep 0.1
  done
  echo "[relay] ERROR: host Jazzy relay did not become ready; see $ROOT/relay.log" >&2
  exit 44
  ;;
stop)
  if [[ -f "$PIDFILE" ]]; then kill "$(cat "$PIDFILE")" 2>/dev/null || true; fi
  if [[ -f "$CHILD_PIDFILE" ]]; then kill "$(cat "$CHILD_PIDFILE")" 2>/dev/null || true; fi
  rm -f "$PIDFILE" "$CHILD_PIDFILE"
  ;;
*) echo "usage: $0 {start|stop}" >&2; exit 2;;
esac
