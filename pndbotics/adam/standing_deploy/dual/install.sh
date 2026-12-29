#!/bin/bash
# Operator-run from macOS. Use the two existing SSH identities and TLS directories.
set -euo pipefail
umask 077
cd "$(dirname "$0")"
case "${1:-}" in
    legacy|dual_small|dual|rollback|check) mode=$1 ;;
    *) echo "Usage: bash install.sh check|legacy|dual_small|dual|rollback"; exit 2 ;;
esac
shasum -a 256 -c SHA256SUMS
folder=$(mktemp -d /tmp/adam-dual.XXXXXXXX)
jet=pnd-humanoid@10.10.20.126
pc=pnd-humanoid@10.10.20.127
cleanup() {
    ssh -S "$folder/pc" -O exit "$pc" 2>/dev/null || true
    ssh -S "$folder/jet" -O exit "$jet" 2>/dev/null || true
    rmdir "$folder" || true
}
trap cleanup EXIT
ssh -MNf -o StrictHostKeyChecking=yes -S "$folder/jet" "$jet"
ssh -MNf -o StrictHostKeyChecking=yes -S "$folder/pc" -o "ProxyCommand=ssh -S $folder/jet -W %h:%p $jet" "$pc"
jetson() { ssh -o ProxyCommand=false -S "$folder/jet" "$jet" "$@"; }
nuc() { ssh -o ProxyCommand=false -S "$folder/pc" "$pc" "$@"; }
stage() {
    local endpoint="$1" role="$2"
    shift 2
    COPYFILE_DISABLE=1 tar -czf - "$role.sha256" "$@" | "$endpoint" "set -eu
        umask 077
        cd ~/adam-standing-canvas
        if test -d dual-follow; then
            cat >/dev/null
            cd dual-follow
            test \"\$(sha256sum $role.sha256 | cut -d' ' -f1)\" = $(shasum -a 256 "$role.sha256" | cut -d' ' -f1)
            sha256sum -c $role.sha256
        else
            tmp=\$(mktemp -d .dual-XXXXXXXX)
            (cd \"\$tmp\" && tar -xzf - && sha256sum -c $role.sha256)
            mv \"\$tmp\" dual-follow
        fi"
}
stage jetson jetson jetson.sh override.yaml jetson
stage nuc nuc update.py new.sha256 nuc
jetson 'bash ~/adam-standing-canvas/dual-follow/jetson.sh check'
nuc 'python3 -B ~/adam-standing-canvas/dual-follow/update.py check'
if [[ "$mode" != check ]]; then
    nuc "python3 -B ~/adam-standing-canvas/dual-follow/update.py $mode"
    action=apply
    if [[ "$mode" == rollback ]]; then action=rollback; fi
    jetson "bash ~/adam-standing-canvas/dual-follow/jetson.sh $action" || {
        if [[ "$action" == apply ]]; then
            nuc 'python3 -B ~/adam-standing-canvas/dual-follow/update.py rollback'
        fi
        echo "Check Jetson. Run bash install.sh rollback before using the canvas." >&2
        exit 1
    }
fi
