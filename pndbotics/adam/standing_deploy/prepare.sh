#!/bin/bash
# Mac only. This script distributes files. It does not replace containers or run ROS.
set -euo pipefail
umask 077
cd "$(dirname "$0")"
shasum -a 256 -c SHA256SUMS
if [[ -x /opt/homebrew/opt/openssl@3/bin/openssl ]]; then
    export PATH="/opt/homebrew/opt/openssl@3/bin:$PATH"
fi
if [[ ! -d .keys ]]; then
    bash keys.sh .keys
fi
upload() {
    local role="$1" address="$2"
    shift 2
    test -s ".keys/$role/$role.key"
    test -s ".keys/$role/$role.crt"
    mkdir -p "$role/tls"
    cp ".keys/$role/ca.crt" ".keys/$role/$role.key" ".keys/$role/$role.crt" "$role/tls/"
    COPYFILE_DISABLE=1 tar -C "$role" -czf - "$@" | ssh -o StrictHostKeyChecking=yes "pnd-humanoid@$address" \
      'set -e; umask 077; cd "$HOME"; mkdir -p adam-standing-canvas; cd adam-standing-canvas; tar -xzf -; chmod 600 tls/*.key'
}
upload nuc 10.10.20.127 run.sh adam-standing.pyz tls/ca.crt tls/nuc.crt tls/nuc.key
upload jetson 10.10.20.126 deploy.sh compose.yaml tls/ca.crt tls/jetson.crt tls/jetson.key
echo 'Files copied. Keep this directory private. No service was started.'
