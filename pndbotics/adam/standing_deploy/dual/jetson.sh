#!/bin/bash
# For the installed Standing Compose project only. Never touch the pre-Standing backup.
set -euo pipefail
cd "$HOME/adam-standing-canvas"
base=(docker compose -p adam-standing-exp -f compose.yaml)
dual=("${base[@]}" -f dual-follow/override.yaml)
echo "67324603d227f723c9c434862696a2a951cd2a8b62d8fa7b797385709d96a779  compose.yaml" | sha256sum -c -
test "$(docker image inspect -f '{{.Id}}' "$("${base[@]}" config --images)")" = sha256:10759389da7f8ae92a983c8fdee42d43b65af8c920fd6ec91a5abbd3f70f4aa4
"${dual[@]}" config --quiet
test -s tls/ca.crt && test -s tls/jetson.key && test -s tls/jetson.crt || exit 1
name=embodied-pndbotics-adam
verify() {
    sleep 3
    test "$(docker inspect -f '{{.State.Status}}' "$name")" = running || return 1
    docker logs --tail 10 "$name"
}
mounted_files_match() {
    local expected actual
    expected=$(cd dual-follow/jetson && sha256sum head_servo.py standing_servo.py | cut -d' ' -f1)
    actual=$(docker exec "$name" sha256sum /work/head_servo.py /work/standing_servo.py | cut -d' ' -f1)
    test "$expected" = "$actual"
}
restore() {
    "${base[@]}" up -d --no-build --pull never --force-recreate --wait
    verify
}
case "$1" in
    check) "${base[@]}" ps ;;
    rollback) restore ;;
    apply)
        if ! "${dual[@]}" up -d --no-build --pull never --wait || ! verify || ! mounted_files_match; then
            echo "Jetson startup failed, restoring the original Standing container" >&2
            restore
            exit 1
        fi
        echo "Verified Standing overlay modules"
        ;;
    *) exit 2 ;;
esac
