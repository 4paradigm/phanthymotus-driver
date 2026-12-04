#!/bin/bash
set -eu

child=
stop() {
    if [[ -n $child ]]; then
        kill -TERM "$child" 2>/dev/null || true
        wait "$child" 2>/dev/null || true
    fi
    exit 143
}
trap stop TERM INT

run_child() {
    local status=0
    "$@" &
    child=$!
    wait "$child" || status=$?
    child=
    return "$status"
}

# Without NET_ADMIN, direct docker runs retain the preconfigured-network path.
net_admin=$((1 << 12))
net_raw=$((1 << 13))
setpcap=$((1 << 8))
effective=$(awk '/^CapEff:/ { print $2 }' "/proc/$$/status")
if [[ -n ${Q1_ROBOT_IP:-} && -z ${Q1_FASTDDS_PROFILE:-} ]] && (( 16#$effective & net_admin )); then
    until run_child /usr/bin/python3 /work/primebot/q1/ethernet_setup.py; do
        status=$?
        if (( status != 75 )); then exit "$status"; fi
        run_child sleep 5
    done
fi

# setpriv execs the ROS process with an empty capability set on the standard service.
# For unprivileged direct runs, clearing ambient/inheritable caps and no_new_privs
# also prevent a later exec from acquiring network capabilities.
drop=(--no-new-privs --inh-caps=-all --ambient-caps=-all)
bounding=$(awk '/^CapBnd:/ { print $2 }' "/proc/$$/status")
if (( (16#$effective & setpcap) || (EUID == 0 && (16#$bounding & (net_admin | net_raw))) )); then
    drop+=(--bounding-set=-all)
fi
exec /usr/bin/setpriv "${drop[@]}" -- /bin/bash -ec '
    source /opt/ros/humble/setup.bash
    source /q1_ws/install/setup.bash
    exec /usr/bin/python3 /work/primebot/q1/main.py
'
