#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
CONFIG_DIR=/home/unix_ai/config
UNIT_DIR=/etc/systemd/system
DROPIN_DIR="${UNIT_DIR}/slam.service.d"
LAUNCHER_DROPIN="${DROPIN_DIR}/20-panther-launcher.conf"
MANAGER_DIR=/usr/local/libexec
MAP_ROOT=/opt/phanthy-motus/data/maps
STAMP=$(date +%Y%m%d_%H%M%S)
MAP_NAME=
LIDAR_MODE=front
INSTALL_SLAM_START=true

usage() {
    cat <<'EOF'
Usage:
  sudo ./install_host_localization.sh --map-name <map_name> [--lidar-mode front|dual]
  sudo ./install_host_localization.sh --map-name <map_name> [--lidar-mode front|dual] --skip-slam-start

The map must already exist at:
  /opt/phanthy-motus/data/maps/<map_name>/<map_name>.yaml
EOF
}

fail() {
    echo "[panther-localization] ERROR: $*" >&2
    exit 1
}

backup_file() {
    local path=$1
    if [[ -e "$path" && ! -e "${path}.bak.${STAMP}" ]]; then
        cp -a "$path" "${path}.bak.${STAMP}"
    fi
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --map-name)
            [[ $# -ge 2 ]] || fail "--map-name requires a value"
            MAP_NAME=$2
            shift 2
            ;;
        --skip-slam-start)
            INSTALL_SLAM_START=false
            shift
            ;;
        --lidar-mode)
            [[ $# -ge 2 ]] || fail "--lidar-mode requires front or dual"
            LIDAR_MODE=$2
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            fail "unknown argument: $1"
            ;;
    esac
done

[[ "${EUID}" -eq 0 ]] || fail "run this installer as root"
[[ -n "$MAP_NAME" ]] || fail "--map-name is required"
[[ "$MAP_NAME" =~ ^[A-Za-z0-9_.-]+$ ]] || \
    fail "map name contains unsupported characters"
[[ "$LIDAR_MODE" == "front" || "$LIDAR_MODE" == "dual" ]] || \
    fail "--lidar-mode must be front or dual"
[[ -f "${MAP_ROOT}/${MAP_NAME}/${MAP_NAME}.yaml" ]] || \
    fail "map manifest not found: ${MAP_ROOT}/${MAP_NAME}/${MAP_NAME}.yaml"

if [[ "$INSTALL_SLAM_START" == false ]]; then
    [[ -f /opt/unix/scripts/slam_start.sh ]] || \
        fail "--skip-slam-start requires an existing vendor launcher to inspect"
    grep -Eq 'slam:=false' /opt/unix/scripts/slam_start.sh || \
        fail "vendor slam_start.sh may start vendor SLAM; refusing to enable static AMCL without a mutually exclusive launcher"
fi

for file in \
    ekf_mh3.yaml \
    amcl_formal.yaml \
    localization_mode_manager.py \
    start_static_localization.sh \
    panther-ekf.service \
    panther-static-localization.service \
    panther-mapping-slam.service \
    panther-localization-mode-manager.service \
    slam-ekf-order.conf \
    panther-slam-launcher.conf \
    slam_start.sh; do
    [[ -f "${SCRIPT_DIR}/${file}" ]] || fail "missing installer asset: ${file}"
done

install -d -m 0755 "$CONFIG_DIR" "$MANAGER_DIR" "$DROPIN_DIR"

backup_file "${CONFIG_DIR}/ekf_mh3.yaml"
backup_file "${CONFIG_DIR}/amcl_formal.yaml"
backup_file "${CONFIG_DIR}/start_static_localization.sh"
backup_file "${CONFIG_DIR}/ros_domain_id.env"
backup_file "${CONFIG_DIR}/static_map.path"
backup_file "${CONFIG_DIR}/panther_lidar_mode"
backup_file "${MANAGER_DIR}/panther_localization_mode_manager.py"
backup_file "${UNIT_DIR}/panther-ekf.service"
backup_file "${UNIT_DIR}/panther-static-localization.service"
backup_file "${UNIT_DIR}/panther-mapping-slam.service"
backup_file "${UNIT_DIR}/panther-localization-mode-manager.service"
backup_file "${DROPIN_DIR}/10-imu-ekf.conf"
if [[ "$INSTALL_SLAM_START" == true ]]; then
    backup_file /opt/unix/scripts/slam_start.sh
    backup_file "$LAUNCHER_DROPIN"
fi

install -m 0644 "${SCRIPT_DIR}/ekf_mh3.yaml" "${CONFIG_DIR}/ekf_mh3.yaml"
install -m 0644 "${SCRIPT_DIR}/amcl_formal.yaml" "${CONFIG_DIR}/amcl_formal.yaml"
install -m 0755 "${SCRIPT_DIR}/start_static_localization.sh" \
    "${CONFIG_DIR}/start_static_localization.sh"
install -m 0755 "${SCRIPT_DIR}/localization_mode_manager.py" \
    "${MANAGER_DIR}/panther_localization_mode_manager.py"

if [[ ! -f "${CONFIG_DIR}/ros_domain_id.env" ]]; then
    printf 'ROS_DOMAIN_ID=0\n' > "${CONFIG_DIR}/ros_domain_id.env"
fi
printf '%s\n' "${MAP_ROOT}/${MAP_NAME}/${MAP_NAME}.yaml" \
    > "${CONFIG_DIR}/static_map.path"
printf '%s\n' "${LIDAR_MODE}" > "${CONFIG_DIR}/panther_lidar_mode"
chmod 0644 "${CONFIG_DIR}/panther_lidar_mode"

install -m 0644 "${SCRIPT_DIR}/panther-ekf.service" \
    "${UNIT_DIR}/panther-ekf.service"
install -m 0644 "${SCRIPT_DIR}/panther-static-localization.service" \
    "${UNIT_DIR}/panther-static-localization.service"
install -m 0644 "${SCRIPT_DIR}/panther-mapping-slam.service" \
    "${UNIT_DIR}/panther-mapping-slam.service"
install -m 0644 "${SCRIPT_DIR}/panther-localization-mode-manager.service" \
    "${UNIT_DIR}/panther-localization-mode-manager.service"
install -m 0644 "${SCRIPT_DIR}/slam-ekf-order.conf" \
    "${DROPIN_DIR}/10-imu-ekf.conf"

if [[ "$INSTALL_SLAM_START" == true ]]; then
    install -m 0755 "${SCRIPT_DIR}/slam_start.sh" \
        /opt/unix/scripts/slam_start.sh
    install -m 0644 "${SCRIPT_DIR}/panther-slam-launcher.conf" \
        "$LAUNCHER_DROPIN"
else
    backup_file "$LAUNCHER_DROPIN"
    rm -f "$LAUNCHER_DROPIN"
fi

systemctl daemon-reload
systemctl enable panther-ekf.service
systemctl enable panther-localization-mode-manager.service
systemctl enable panther-static-localization.service

echo "[panther-localization] Installed host localization assets."
echo "[panther-localization] Static map: ${MAP_ROOT}/${MAP_NAME}/${MAP_NAME}.yaml"
echo "[panther-localization] Lidar mode: ${LIDAR_MODE}"
echo "[panther-localization] Services were enabled but not started."
echo "[panther-localization] Review the unit files, then start them explicitly."
