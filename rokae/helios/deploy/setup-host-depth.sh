#!/usr/bin/env bash
set -euo pipefail

if [[ $EUID != 0 || $# != 5 ]]; then
    echo "Usage: sudo bash $0 IMAGE SDK_DIR HEAD_SERIAL CHEST_SERIAL CAPTURE_USER" >&2
    exit 2
fi
image=$1
sdk_dir=$(realpath -e -- "$2")
head_serial=$3
chest_serial=$4
capture_user=$5
if [[ ! $sdk_dir =~ ^/[A-Za-z0-9_./+-]+$ ||
      ! $head_serial =~ ^[A-Za-z0-9_-]{1,64}$ ||
      ! $chest_serial =~ ^[A-Za-z0-9_-]{1,64}$ ||
      $head_serial == "$chest_serial" ||
      ! $capture_user =~ ^[A-Za-z_][A-Za-z0-9_-]*$ ]]; then
    echo "Check the SDK path, two distinct camera serial numbers, and capture user." >&2
    exit 2
fi
if [[ $(id -u "$capture_user") == 0 ]]; then
    echo "Choose a non-root camera capture user." >&2
    exit 2
fi
getent group video >/dev/null
runuser -u "$capture_user" -g video -- test -r "$sdk_dir/libOrbbecSDK.so.2.9.3"
runuser -u "$capture_user" -g video -- test -r "$sdk_dir/OrbbecSDKConfig.xml"
runuser -u "$capture_user" -g video -- /usr/bin/python3 -B -c 'import numpy'

temp=$(mktemp -d)
container=
cleanup() {
    if [[ -n $container ]]; then docker rm "$container" >/dev/null || true; fi
    rm -rf -- "$temp"
}
trap cleanup EXIT
container=$(docker create --entrypoint /bin/true "$image")
docker cp "$container:/driver/common" "$temp/common"
for module in __init__ depth_socket orbbec; do
    docker cp "$container:/driver/rokae/helios/$module.py" "$temp/$module.py"
done
docker cp "$container:/deploy/motus-helios-depth-driver@.service" "$temp/service"

app=/opt/phanthy-motus/helios-depth-host
cfg=/etc/phanthy-motus/helios-depth
unit=/etc/systemd/system/motus-helios-depth-driver@.service
install -d -m 0755 "$app/common" "$app/rokae/helios" "$unit.d"
install -m 0644 "$temp/common/__init__.py" "$temp/common/logsafe.py" "$app/common/"
install -m 0644 "$temp/"{__init__,depth_socket,orbbec}.py "$app/rokae/helios/"
install -m 0644 "$temp/service" "$unit"
printf '[Service]\nUser=%s\n' "$capture_user" > "$temp/user.conf"
install -m 0644 "$temp/user.conf" "$unit.d/10-user.conf"

install -d -m 0750 "$cfg"
for role in head chest; do
    serial=$head_serial
    if [[ $role == chest ]]; then serial=$chest_serial; fi
    printf 'ORBBEC_SDK_DIR=%s\nLD_LIBRARY_PATH=%s\nCAMERA_SERIAL=%s\n' \
        "$sdk_dir" "$sdk_dir" "$serial" > "$temp/$role.env"
    install -m 0600 "$temp/$role.env" "$cfg/$role.env"
done

systemctl daemon-reload
units=(motus-helios-depth-driver@head.service motus-helios-depth-driver@chest.service)
systemctl enable "${units[@]}"
systemctl restart "${units[@]}"
for role in head chest; do
    path=/run/motus-helios-depth-driver/$role.sock
    for ((i=0; i<40; i++)); do
        if [[ -S $path ]]; then break; fi
        sleep .15
    done
    if [[ ! -S $path ]]; then
        echo "Depth socket missing. Check journalctl -u motus-helios-depth-driver@$role.service." >&2
        exit 1
    fi
done
echo "Head and chest depth sources are ready."
