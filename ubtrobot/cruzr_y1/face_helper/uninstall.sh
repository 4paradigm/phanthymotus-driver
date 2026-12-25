#!/bin/bash
# Remove the face-file helper that was installed by hand from the Cruzr Y1 motion board.
# Expression files it installed on the head screen are left in place, and so
# is its record of them: the helper the driver starts uses the same record, so
# those expressions can still be deleted through the card.
# Run on the motion board as the maintenance user: sudo bash uninstall.sh
set -euo pipefail
SERVICE=/etc/systemd/system/face-file-helper.service
ACCOUNT="$(getent passwd 3rbadm | cut -d: -f6 || true)"
if [ -z "$ACCOUNT" ]; then
    # Without the home directory the path below would be /face-helper.
    echo "account 3rbadm not found on this board; nothing to remove" >&2
    systemctl disable --now face-file-helper 2>/dev/null || true
    rm -f "$SERVICE"
    systemctl daemon-reload
    exit 0
fi
systemctl disable --now face-file-helper 2>/dev/null || true
rm -f "$SERVICE"
systemctl daemon-reload
# Only the copy of the program this service ran. The token and the record of
# installed files next to it stay.
rm -f -- "$ACCOUNT/face-helper/face_file_helper.py"
echo "face-file-helper removed; its token and its record of installed files were kept"
