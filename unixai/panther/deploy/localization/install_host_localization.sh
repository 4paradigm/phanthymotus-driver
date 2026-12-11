#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
CONFIG_DIR=/home/unix_ai/config
LOCALIZATION_CONTROL_DIR=/opt/phanthy-motus/data/localization_control
LOCALIZATION_STATE_FILE="${LOCALIZATION_CONTROL_DIR}/state.json"
UNIT_DIR=/etc/systemd/system
DROPIN_DIR="${UNIT_DIR}/slam.service.d"
LAUNCHER_DROPIN="${DROPIN_DIR}/20-panther-launcher.conf"
MANAGER_DIR=/usr/local/libexec
MAP_ROOT=/opt/phanthy-motus/data/maps
STAMP=$(date +%Y%m%d_%H%M%S)
MAP_NAME=
LIDAR_MODE=front
INSTALL_SLAM_START=true
NAV2_POLICY_ACTION=
NAV2_PARAMS_FILE=/opt/ros/humble/share/unix_nav_bringup/params/mh3_nav2_params_scan.yaml
NAV2_BEHAVIOR_TREE=/opt/ros/humble/share/unix_nav2_bt_navigator/behavior_trees/navigate_w_recovery_and_replanning_only_if_path_becomes_invalid_undock.xml
NAV2_POLICY_SCRIPT="${SCRIPT_DIR}/../nav2/apply_no_reverse_policy.py"
NAV2_BACKUP_ROOT=/home/unix_ai/panther_runtime_backups

usage() {
    cat <<'EOF'
Usage:
  sudo ./install_host_localization.sh --map-name <map_name> [--lidar-mode front|dual] \
    (--apply-nav2-policy | --skip-nav2-policy) [--skip-slam-start]

Options:
  --apply-nav2-policy       Apply and back up the required Nav2 policy files.
  --skip-nav2-policy        Explicitly leave vendor Nav2 policy unchanged.
  --nav2-params-file PATH   Override the Nav2 parameter file.
  --nav2-behavior-tree PATH Override the Nav2 behavior tree.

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
        --apply-nav2-policy)
            NAV2_POLICY_ACTION=apply
            shift
            ;;
        --skip-nav2-policy)
            NAV2_POLICY_ACTION=skip
            shift
            ;;
        --nav2-params-file)
            [[ $# -ge 2 ]] || fail "--nav2-params-file requires a path"
            NAV2_PARAMS_FILE=$2
            shift 2
            ;;
        --nav2-behavior-tree)
            [[ $# -ge 2 ]] || fail "--nav2-behavior-tree requires a path"
            NAV2_BEHAVIOR_TREE=$2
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
[[ "$NAV2_POLICY_ACTION" == "apply" || "$NAV2_POLICY_ACTION" == "skip" ]] || \
    fail "choose --apply-nav2-policy or --skip-nav2-policy explicitly"
[[ -f "${MAP_ROOT}/${MAP_NAME}/${MAP_NAME}.yaml" ]] || \
    fail "map manifest not found: ${MAP_ROOT}/${MAP_NAME}/${MAP_NAME}.yaml"

if [[ "$NAV2_POLICY_ACTION" == apply ]]; then
    [[ -f "$NAV2_POLICY_SCRIPT" ]] || \
        fail "Nav2 policy script not found: ${NAV2_POLICY_SCRIPT}"
    [[ -f "$NAV2_PARAMS_FILE" ]] || \
        fail "Nav2 parameters not found: ${NAV2_PARAMS_FILE}"
    [[ -f "$NAV2_BEHAVIOR_TREE" ]] || \
        fail "Nav2 behavior tree not found: ${NAV2_BEHAVIOR_TREE}"
    python3 "$NAV2_POLICY_SCRIPT" \
        --params-file "$NAV2_PARAMS_FILE" \
        --behavior-tree "$NAV2_BEHAVIOR_TREE" >/dev/null
fi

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
install -d -m 0755 -o root -g root "$LOCALIZATION_CONTROL_DIR"
chown root:root "$LOCALIZATION_CONTROL_DIR"
chmod 0755 "$LOCALIZATION_CONTROL_DIR"

backup_file "${CONFIG_DIR}/ekf_mh3.yaml"
backup_file "${CONFIG_DIR}/amcl_formal.yaml"
backup_file "${CONFIG_DIR}/start_static_localization.sh"
backup_file "${CONFIG_DIR}/ros_domain_id.env"
backup_file "${CONFIG_DIR}/static_map.path"
backup_file "${CONFIG_DIR}/panther_lidar_mode"
backup_file "$LOCALIZATION_STATE_FILE"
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
trap 'rm -f "${STATE_TMP:-}"' EXIT
STATE_TMP=$(mktemp "${LOCALIZATION_STATE_FILE}.tmp.XXXXXX")
printf '{"mode":"static","map_name":"%s"}\n' "$MAP_NAME" > "$STATE_TMP"
chmod 0644 "$STATE_TMP"
chown root:root "$STATE_TMP"
mv -f "$STATE_TMP" "$LOCALIZATION_STATE_FILE"
trap - EXIT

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
systemctl disable panther-mapping-slam.service

if [[ "$NAV2_POLICY_ACTION" == apply ]]; then
    NAV2_BACKUP_DIR="${NAV2_BACKUP_ROOT}/nav2_policy_${STAMP}"
    python3 "$NAV2_POLICY_SCRIPT" \
        --params-file "$NAV2_PARAMS_FILE" \
        --behavior-tree "$NAV2_BEHAVIOR_TREE" \
        --backup-dir "$NAV2_BACKUP_DIR" \
        --apply
fi

echo "[panther-localization] Installed host localization assets."
echo "[panther-localization] Static map: ${MAP_ROOT}/${MAP_NAME}/${MAP_NAME}.yaml"
echo "[panther-localization] Lidar mode: ${LIDAR_MODE}"
echo "[panther-localization] Mapping SLAM is installed but disabled; the mode manager starts it on demand."
if [[ "$NAV2_POLICY_ACTION" == apply ]]; then
    echo "[panther-localization] Nav2 policy applied; backup: ${NAV2_BACKUP_DIR}"
    echo "[panther-localization] Restart the vendor Nav2 launch before relying on the policy."
else
    echo "[panther-localization] Nav2 policy was explicitly skipped; vendor settings remain unchanged."
fi
echo "[panther-localization] Services were enabled but not started."
echo "[panther-localization] Review the unit files, then start them explicitly."
