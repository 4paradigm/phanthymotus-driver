#!/bin/bash
# Operator-run only. Original Adam container is kept intact for rollback.
set -euo pipefail
cd "$(dirname "$0")"
name=embodied-pndbotics-adam
backup="$name-before-standing"
compose() { docker compose -p adam-standing-exp -f compose.yaml "$@"; }
exists() { docker container inspect "$1" >/dev/null 2>&1; }
restore() {
    exists "$backup" || { echo "No preserved Adam container" >&2; return 1; }
    compose down
    docker rename "$backup" "$name"
    docker update --restart=always "$name" >/dev/null
    docker start "$name"
}
case "${1:-}" in
    up)
        if exists "$backup"; then echo "Backup container already exists." >&2; exit 1; fi
        test -s tls/jetson.key && test -s tls/jetson.crt || exit 1
        test -s tls/ca.crt
        test "$(docker inspect -f '{{.HostConfig.RestartPolicy.Name}}' "$name")" = always
        compose config --quiet
        # Download the pinned CI build before disturbing the original container.
        image=$(compose config --images)
        docker pull "$image"
        docker update --restart=no "$name" >/dev/null
        if ! docker stop "$name" || ! docker rename "$name" "$backup"; then
            docker update --restart=always "$name" >/dev/null
            docker start "$name"
            exit 1
        fi
        if ! compose up -d --no-build --wait; then restore; exit 1; fi
        docker logs --tail 30 "$name"
        ;;
    rollback) restore ;;
    *) echo "Usage: bash deploy.sh up|rollback" >&2; exit 2 ;;
esac
