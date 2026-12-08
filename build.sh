#!/usr/bin/env bash
# build.sh — 构建硬件驱动镜像并推送到镜像仓库
#
# 用法：bash build.sh [--mirror tuna|tencent|none] [--no-cache] [--arch arm64|amd64] [driver_dir...]
#   不传参数时显示交互式多选框
#   直接传目录名时跳过选择（CI 用）
#
# 依赖：
#   - 每个驱动目录下需有 driver.yaml 和 Dockerfile
#   - python3（解析 YAML）或 yq（可选）
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ENV_FILE="${SCRIPT_DIR}/.env"

# Side-effect-free capability handshake for a newer PR Review Agent.
if [[ $# -eq 1 && "$1" == "--arch-protocol-version" ]]; then
    echo "driver-build-arch-v1"
    exit 0
fi

# ── 加载 .env ──────────────────────────────────────────────────────────────
if [ -f "${ENV_FILE}" ]; then
    source "${ENV_FILE}"
fi

# ── 解析参数 ──────────────────────────────────────────────────────────────
MIRROR="${MIRROR:-}"
NO_CACHE=""
CPU_ARCH="arm64"
ARCH_SPECIFIED=false
REMAINING_ARGS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --mirror) MIRROR="$2"; shift 2 ;;
        --no-cache) NO_CACHE="--no-cache"; shift ;;
        --arch)
            if [[ $# -lt 2 ]]; then echo "Missing --arch value (arm64|amd64)" >&2; exit 1; fi
            if ${ARCH_SPECIFIED}; then echo "Specify --arch only once" >&2; exit 1; fi
            ARCH_SPECIFIED=true; CPU_ARCH="$2"; shift 2 ;;
        --arch=*)
            if ${ARCH_SPECIFIED}; then echo "Specify --arch only once" >&2; exit 1; fi
            ARCH_SPECIFIED=true; CPU_ARCH="${1#--arch=}"; shift ;;
        *) REMAINING_ARGS+=("$1"); shift ;;
    esac
done
set -- "${REMAINING_ARGS[@]+"${REMAINING_ARGS[@]}"}"
case "${CPU_ARCH}" in
    arm64) ;;
    amd64)
        if [[ $# -ne 1 || "$1" != "agilex/piper" ]]; then
            echo "amd64 is currently supported only for the explicit target agilex/piper" >&2
            exit 1
        fi ;;
    *) echo "Unsupported CPU architecture: ${CPU_ARCH} (arm64|amd64)" >&2; exit 1 ;;
esac

# ── 镜像源选择 ────────────────────────────────────────────────────────────
select_mirror() {
    if [ -z "${MIRROR}" ]; then
        echo ""
        echo "Select mirror / 选择镜像源:"
        echo "  1) tencent  — 腾讯云（VPC 内网）"
        echo "  2) tuna     — 清华 TUNA（公网）"
        echo "  3) none     — 官方源（海外 / 裸连）"
        printf "Choice [1/2/3] (default: 2): "
        read -r choice </dev/tty || choice=""
        case "${choice}" in
            1) MIRROR="tencent" ;;
            3) MIRROR="none" ;;
            *) MIRROR="tuna" ;;
        esac
    fi

    case "${MIRROR}" in
        tencent)
            PYPI_MIRROR="https://mirrors.tencentyun.com/pypi/simple/"
            BINFMT_IMAGE="mirror.ccs.tencentyun.com/tonistiigi/binfmt"
            ;;
        tuna)
            PYPI_MIRROR="https://pypi.tuna.tsinghua.edu.cn/simple/"
            BINFMT_IMAGE="docker.io/tonistiigi/binfmt"
            ;;
        none|*)
            PYPI_MIRROR="https://pypi.org/simple/"
            BINFMT_IMAGE="docker.io/tonistiigi/binfmt"
            ;;
    esac

    echo "Mirror: ${MIRROR} | PyPI: ${PYPI_MIRROR}"
    echo ""
}

# If registry not configured, build locally only
PUSH_ENABLED="${PUSH_ENABLED:-true}"
case "${PUSH_ENABLED}" in true|false) ;; *) echo "Invalid PUSH_ENABLED" >&2; exit 1;; esac
if ! ${PUSH_ENABLED} || [ -z "${REGISTRY:-}" ] || [ -z "${REGISTRY_USER:-}" ] || [ -z "${REGISTRY_PASSWORD:-}" ] || [ -z "${IMAGE_NAMESPACE:-}" ]; then
    echo "[info] Registry publication disabled or not configured — building locally only (no push)."
    PUSH_ENABLED=false
    REGISTRY="${REGISTRY:-local}"
    IMAGE_NAMESPACE="${IMAGE_NAMESPACE:-phanthy-motus/drivers}"
fi

RESOURCE_CENTER_URL="${RESOURCE_CENTER_URL:-https://motus.phanthy.com}"

# ── 发现可构建的驱动 ────────────────────────────────────────────────────────
declare -a DRIVER_DIRS
declare -a DRIVER_NAMES
declare -a DRIVER_IMAGES
declare -a DRIVER_IDS
declare -a DRIVER_PORTS
declare -a DRIVER_MCPS
declare -a DRIVER_DESCS
declare -a DRIVER_CATS
declare -a DRIVER_PROVIDERS
declare -a DRIVER_MODELS
declare -a DRIVER_BUILDABLE   # "yes" / "no (no Dockerfile)"
declare -a DRIVER_CARDS       # JSON array, e.g. [{"name":"base_drive","type":"actuator"}]

_parse_yaml_field() {
    local file="$1" field="$2" val
    val=$(grep -m1 "^${field}:" "${file}" | cut -d: -f2- | xargs 2>/dev/null) || true
    val="${val#[\"\']}"
    val="${val%[\"\']}"
    echo "${val}"
}

_parse_yaml_list() {
    # Extract items under a YAML list key (simple single-level list)
    local file="$1" field="$2"
    awk "/^${field}:/{found=1; next} found && /^  - /{print \$2; next} found && !/^  /{exit}" "${file}" 2>/dev/null || true
}

_parse_yaml_cards_json() {
    # Extract the optional `cards:` list into a compact JSON array for
    # resource-center's driver marketplace listing. Entries must be flow-style,
    # one per line: `- { name: base_drive, type: actuator }` — no PyYAML
    # dependency, kept in the same bash-parsing style as the helpers above.
    # Absent/empty field -> "[]".
    local file="$1" items
    items=$(awk '
        /^cards:/ { found=1; next }
        found && /^[[:space:]]*-/ {
            line=$0
            name=""; type=""
            if (match(line, /name:[[:space:]]*[A-Za-z0-9_]+/)) {
                name=substr(line, RSTART, RLENGTH); sub(/^name:[[:space:]]*/, "", name)
            }
            if (match(line, /type:[[:space:]]*[A-Za-z0-9_]+/)) {
                type=substr(line, RSTART, RLENGTH); sub(/^type:[[:space:]]*/, "", type)
            }
            if (name != "") {
                printf "%s{\"name\":\"%s\",\"type\":\"%s\"}", (n++ ? "," : ""), name, type
            }
            next
        }
        found && !/^[[:space:]]*-/ { exit }
    ' "${file}" 2>/dev/null) || true
    echo "[${items}]"
}

for yaml_file in "${SCRIPT_DIR}"/*/*/driver.yaml "${SCRIPT_DIR}"/*/driver.yaml; do
    [ -f "${yaml_file}" ] || continue
    dir="$(dirname "${yaml_file}")/"
    has_dockerfile="yes"
    [ -f "${dir}Dockerfile" ] || has_dockerfile="no (no Dockerfile)"

    DRIVER_DIRS+=("${dir}")
    DRIVER_NAMES+=("$(_parse_yaml_field "${yaml_file}" name)")
    DRIVER_IMAGES+=("$(_parse_yaml_field "${yaml_file}" image_name)")
    DRIVER_IDS+=("$(_parse_yaml_field "${yaml_file}" id)")
    DRIVER_PORTS+=("$(_parse_yaml_field "${yaml_file}" port)")
    DRIVER_MCPS+=("$(_parse_yaml_field "${yaml_file}" mcp_url)")
    DRIVER_DESCS+=("$(_parse_yaml_field "${yaml_file}" description)")
    DRIVER_CATS+=("$(_parse_yaml_field "${yaml_file}" category)")
    DRIVER_PROVIDERS+=("$(_parse_yaml_field "${yaml_file}" hardware_provider)")
    DRIVER_MODELS+=("$(_parse_yaml_field "${yaml_file}" hardware_model)")
    DRIVER_BUILDABLE+=("${has_dockerfile}")
    DRIVER_CARDS+=("$(_parse_yaml_cards_json "${yaml_file}")")
done

if [ ${#DRIVER_DIRS[@]} -eq 0 ]; then
    echo "错误：未找到任何 driver.yaml 文件"
    exit 1
fi

# ── 选择要构建的驱动 ────────────────────────────────────────────────────────
SELECTED_INDICES=()

if [ $# -gt 0 ]; then
    # 直接传目录参数（CI 模式）
    for arg in "$@"; do
        for i in "${!DRIVER_DIRS[@]}"; do
            if [[ "${CPU_ARCH}" == "amd64" && "${DRIVER_DIRS[$i]}" == "${SCRIPT_DIR}/${arg}/" ]]; then
                SELECTED_INDICES+=("$i")
            elif [[ "${CPU_ARCH}" == "arm64" && "${DRIVER_DIRS[$i]}" == *"${arg}"* ]]; then
                SELECTED_INDICES+=("$i")
            fi
        done
    done
else
    # 交互式选择（InquirerPy）——写入临时文件以便从 /dev/tty 读取键盘输入
    _PY_SEL=$(mktemp /tmp/build_select_XXXXXX.py)
    cat > "${_PY_SEL}" <<'PYEOF'
import sys, os
try:
    from InquirerPy import inquirer
except ImportError:
    sys.stderr.write("请先安装 InquirerPy: pip install InquirerPy\n")
    sys.exit(1)

total       = int(sys.argv[1])
names       = sys.argv[2:2+total]
buildables  = sys.argv[2+total:2+2*total]
providers   = sys.argv[2+2*total:2+3*total]
models      = sys.argv[2+3*total:2+4*total]

choices = []
for i in range(total):
    label = f"{providers[i]}/{models[i]}  ({names[i]})"
    enabled = buildables[i] == "yes"
    if not enabled:
        label += f"  [{buildables[i]}]"
    choices.append({"name": label, "value": str(i), "enabled": False})

# 把 stdout 重定向到 /dev/tty，让 UI 渲染到终端而不被 $() 吞掉
real_stdout_fd = os.dup(1)
tty = open("/dev/tty", "w")
os.dup2(tty.fileno(), 1)

results = inquirer.checkbox(
    message="选择要构建的驱动（空格选中，回车确认，a 全选）：",
    choices=choices,
).execute()

# 恢复真实 stdout，只输出结果
os.dup2(real_stdout_fd, 1)
os.close(real_stdout_fd)
tty.close()

print(" ".join(results))
PYEOF
    SELECTED_INDICES_STR=$(python3 "${_PY_SEL}" \
        "${#DRIVER_DIRS[@]}" \
        "${DRIVER_NAMES[@]}" \
        "${DRIVER_BUILDABLE[@]}" \
        "${DRIVER_PROVIDERS[@]}" \
        "${DRIVER_MODELS[@]}" </dev/tty)
    rm -f "${_PY_SEL}"

    if [ -z "${SELECTED_INDICES_STR}" ]; then
        echo "未选择任何驱动，退出。"
        exit 0
    fi

    for idx in ${SELECTED_INDICES_STR}; do
        SELECTED_INDICES+=("${idx}")
    done
fi

if [ ${#SELECTED_INDICES[@]} -eq 0 ]; then
    echo "未选择任何驱动，退出。"
    if [[ "${CPU_ARCH}" == "amd64" ]]; then exit 1; fi
    exit 0
fi

# ── 检查选中 driver 是否可构建 ────────────────────────────────────────────
for idx in "${SELECTED_INDICES[@]}"; do
    buildable="${DRIVER_BUILDABLE[$idx]}"
    if [ "${buildable}" != "yes" ]; then
        echo "错误：${DRIVER_NAMES[$idx]} ${buildable}"
        exit 1
    fi
done

# ── 生成版本号 ─────────────────────────────────────────────────────────────
DATE="$(date +%y%m%d)"
COMMIT="$(git -C "${SCRIPT_DIR}" rev-parse --short=7 HEAD 2>/dev/null || echo "local")"
TAG="release.${DATE}.${COMMIT}"
if [[ "${CPU_ARCH}" == "amd64" ]]; then
    TAG="${TAG}-amd64"
    if ${PUSH_ENABLED} && [[ -z "${RESOURCE_CENTER_API_KEY:-}" ]]; then
        echo "AMD64 publication requires RESOURCE_CENTER_API_KEY for registration" >&2
        exit 1
    fi
fi

echo ""
echo "版本 tag：${TAG}"
echo "目标仓库：${REGISTRY}/${IMAGE_NAMESPACE}/"
echo ""

# ── 登录 & QEMU ───────────────────────────────────────────────────────────
if ${PUSH_ENABLED}; then
    echo "${REGISTRY_PASSWORD}" | docker login "${REGISTRY}" -u "${REGISTRY_USER}" --password-stdin
fi

select_mirror

# Register emulation only when the selected target is not native.
HOST_ARCH="$(uname -m)"
case "${HOST_ARCH}" in
    aarch64|arm64) HOST_CPU="arm64" ;;
    x86_64|amd64) HOST_CPU="amd64" ;;
    *) HOST_CPU="" ;;
esac
if [[ "${HOST_CPU}" != "${CPU_ARCH}" ]]; then
    docker run --privileged --rm "${BINFMT_IMAGE}" --install "${CPU_ARCH}"
else
    echo "[info] Native ${HOST_ARCH} host — skipping ${CPU_ARCH} binfmt setup."
fi

# ── 构建 ──────────────────────────────────────────────────────────────────
declare -a BUILT_INDICES
CLEANUP_CTX=""
RC_RESPONSE=""
PUSH_LOG_FILE=""
cleanup_build() {
    if [[ -n "${CLEANUP_CTX}" ]]; then rm -rf -- "${CLEANUP_CTX}"; fi
    if [[ -n "${RC_RESPONSE}" ]]; then rm -f -- "${RC_RESPONSE}"; fi
    if [[ -n "${PUSH_LOG_FILE}" ]]; then rm -f -- "${PUSH_LOG_FILE}"; fi
}
trap cleanup_build EXIT

for idx in "${SELECTED_INDICES[@]}"; do
    dir="${DRIVER_DIRS[$idx]}"
    name="${DRIVER_NAMES[$idx]}"
    provider="${DRIVER_PROVIDERS[$idx]}"
    model="${DRIVER_MODELS[$idx]}"
    FULL_IMAGE="${REGISTRY}/${IMAGE_NAMESPACE}/${provider}/${model}:${TAG}"

    echo ""
    echo "============================================"
    echo "构建 ${name}  →  ${FULL_IMAGE}"
    echo "============================================"

    # If driver.yaml has build_context_extras, create a temp context with those dirs copied in
    yaml_file="${dir}driver.yaml"
    extras=()
    while IFS= read -r extra; do
        [ -n "${extra}" ] && extras+=("${extra}")
    done < <(_parse_yaml_list "${yaml_file}" "build_context_extras")

    BUILD_CTX="${dir}"
    CLEANUP_CTX=""
    if [ ${#extras[@]} -gt 0 ]; then
        BUILD_CTX=$(mktemp -d)
        CLEANUP_CTX="${BUILD_CTX}"
        cp -r "${dir}." "${BUILD_CTX}/"
        for extra in "${extras[@]}"; do
            src="${dir}${extra}"
            if [ -d "${src}" ]; then
                # Extras may live above the driver directory (for example ../../common).
                # Always copy them under their basename so the temporary Docker context
                # cannot escape through a ../ destination.
                extra_dest="$(basename "${extra%/}")"
                cp -r "${src}" "${BUILD_CTX}/${extra_dest}"
            else
                echo "警告：build_context_extras 中的 ${extra} 不存在，跳过"
            fi
        done
    fi

    # Use the builder selected by the active Docker context. Docker Desktop
    # commonly names it desktop-linux; forcing `default` crosses contexts and
    # fails before the build starts.
    BUILD_ARGS=()
    OUTPUT_ARG="$(${PUSH_ENABLED} && echo "--push" || echo "--output=type=docker")"
    if [[ "${CPU_ARCH}" == "amd64" ]]; then
        # Reuse the pinned base selection from the PiPER local-build path.
        ROS_BASE_IMAGE="$(PIPER_BUILD_PLATFORM=linux/amd64 bash "${dir}build-local.sh" --print-base-image)"
        BUILD_ARGS+=(--build-arg "ROS_BASE_IMAGE=${ROS_BASE_IMAGE}")
        PIPER_APT_HOST="${PIPER_APT_MIRROR:-}"
        if [[ -z "${PIPER_APT_HOST}" && "${MIRROR}" == "tuna" ]]; then PIPER_APT_HOST="mirrors.tuna.tsinghua.edu.cn"; fi
        if [[ -n "${PIPER_APT_HOST}" ]]; then BUILD_ARGS+=(--build-arg "PIPER_APT_MIRROR=${PIPER_APT_HOST}"); fi
        if [[ -n "${PIPER_ROS_APT_MIRROR:-}" ]]; then BUILD_ARGS+=(--build-arg "PIPER_ROS_APT_MIRROR=${PIPER_ROS_APT_MIRROR}"); fi
        if [[ -n "${PIPER_SDK_URL:-}" ]]; then
            if [[ "${PIPER_SDK_URL}" != https://* || "${PIPER_SDK_URL}" == *"#"* ]]; then echo "PiPER SDK override requires HTTPS without a fragment" >&2; exit 1; fi
            BUILD_ARGS+=(--build-arg "PIPER_SDK_URL=${PIPER_SDK_URL}")
        fi
        OUTPUT_ARG="--output=type=docker"
    fi
    docker buildx build \
        --platform "linux/${CPU_ARCH}" \
        ${NO_CACHE} \
        --build-arg "PYPI_MIRROR=${PYPI_MIRROR}" \
        "${BUILD_ARGS[@]}" \
        --file "${dir}Dockerfile" \
        --tag "${FULL_IMAGE}" \
        "${OUTPUT_ARG}" \
        "${BUILD_CTX}"

    if [[ "${CPU_ARCH}" == "amd64" ]]; then
        ACTUAL_PLATFORM="$(docker image inspect "${FULL_IMAGE}" --format '{{.Os}}/{{.Architecture}}')"
        if [[ "${ACTUAL_PLATFORM}" != "linux/amd64" ]]; then
            echo "Refusing to publish ${FULL_IMAGE}: expected linux/amd64, got ${ACTUAL_PLATFORM}" >&2
            exit 1
        fi
        if ${PUSH_ENABLED}; then
            PUSH_LOG_FILE="$(mktemp)"
            docker push "${FULL_IMAGE}" | tee "${PUSH_LOG_FILE}"
            PUSH_DIGEST="$(sed -nE 's/.*digest: (sha256:[0-9a-f]{64}).*/\1/p' "${PUSH_LOG_FILE}" | tail -1)"
            rm -f -- "${PUSH_LOG_FILE}"; PUSH_LOG_FILE=""
            if [[ -z "${PUSH_DIGEST}" ]]; then echo "No published digest returned; refusing registration" >&2; exit 1; fi
            REMOTE_DIGEST="$(docker buildx imagetools inspect "${FULL_IMAGE}" | awk '$1 == "Digest:" && !seen {print $2; seen=1}')"
            if [[ "${REMOTE_DIGEST}" != "${PUSH_DIGEST}" ]]; then echo "Published digest mismatch; refusing registration" >&2; exit 1; fi
            echo "Verified registry digest: ${REMOTE_DIGEST}"
        fi
    fi

    if [[ -n "${CLEANUP_CTX}" ]]; then rm -rf -- "${CLEANUP_CTX}"; CLEANUP_CTX=""; fi

    BUILT_INDICES+=("${idx}")
    echo "完成：${FULL_IMAGE}"
done

echo ""
echo "全部完成。"

# ── 注册到 Resource Center ──────────────────────────────────────────────────
if ${PUSH_ENABLED} && [ -n "${RESOURCE_CENTER_API_KEY:-}" ]; then
    # Ask only if there is a terminal to ask on; otherwise sync (the key being
    # set is the opt-in). Test by opening /dev/tty, not with `[ -e ]`: the device
    # node exists in any container, but opening it without a controlling
    # terminal fails with ENXIO — which under `set -e` aborted the whole script
    # here, reporting a successful build as failed.
    SYNC_CONFIRM="y"
    if { : >/dev/tty; } 2>/dev/null; then
        printf "\nSync to resource-center (%s)? [Y/n]: " "${RESOURCE_CENTER_URL}" >/dev/tty
        read -r SYNC_CONFIRM </dev/tty || SYNC_CONFIRM="y"
    fi
    if [[ ! "${SYNC_CONFIRM}" =~ ^[Nn] ]]; then
        echo ""
        echo "注册镜像到 Resource Center (${RESOURCE_CENTER_URL})..."
        for idx in "${BUILT_INDICES[@]}"; do
            name="${DRIVER_NAMES[$idx]}"
            img="${DRIVER_IMAGES[$idx]}"
            driver_id="${DRIVER_IDS[$idx]}"
            cat="${DRIVER_CATS[$idx]}"
            port="${DRIVER_PORTS[$idx]}"
            desc="${DRIVER_DESCS[$idx]}"
            hw_provider="${DRIVER_PROVIDERS[$idx]:-}"
            hw_model="${DRIVER_MODELS[$idx]:-}"
            cards="${DRIVER_CARDS[$idx]:-[]}"
            FULL_IMAGE="${REGISTRY}/${IMAGE_NAMESPACE}/${hw_provider}/${hw_model}:${TAG}"

            # 架构 facet（resource-center 据此过滤目录，见 resource-center/lib/arch.ts）。
            # driver 是普通 ROS 容器，没有 L4T / CUDA base，所以不绑定加速器；镜像使用所选 CPU 架构构建。
            # 将来某个 driver 真需要 Jetson，从它的
            # driver.yaml 读一个 acc_arch 覆盖这里即可。
            payload="{
  \"imageRef\": \"${FULL_IMAGE}\",
  \"registryImage\": \"${img}\",
  \"tag\": \"${TAG}\",
  \"category\": \"${cat}\",
  \"acc_arch\": \"agnostic\",
  \"cpu_arch\": \"${CPU_ARCH}\",
  \"hardware_provider\": \"${hw_provider}\",
  \"hardware_model\": \"${hw_model}\",
  \"name\": \"${name}\",
  \"description\": \"${desc}\",
  \"port\": ${port:-null},
  \"cards\": ${cards}
}"

            RC_RESPONSE="$(mktemp)"
            http_code=$(curl -s -o "${RC_RESPONSE}" -w "%{http_code}" \
                -X POST "${RESOURCE_CENTER_URL}/api/admin/register" \
                -H "x-api-key: ${RESOURCE_CENTER_API_KEY}" \
                -H "Content-Type: application/json" \
                -d "${payload}")

            resp="$(cat "${RC_RESPONSE}")"
            rm -f -- "${RC_RESPONSE}"
            RC_RESPONSE=""
            if [ "${http_code}" = "200" ] || [ "${http_code}" = "201" ]; then
                echo "  ✓ ${name}"
                echo "    imageRef : ${FULL_IMAGE}"
                echo "    category : ${cat}"
                [ -n "${hw_provider}" ] && echo "    provider : ${hw_provider}"
                [ -n "${hw_model}" ]    && echo "    model    : ${hw_model}"
                echo "    response : ${resp}"
            else
                echo "  ✗ ${name} 注册失败 (HTTP ${http_code}): ${resp}"
                if [[ "${CPU_ARCH}" == "amd64" ]]; then exit 1; fi
            fi
        done
    else
        echo "跳过同步。"
        if [[ "${CPU_ARCH}" == "amd64" ]]; then
            echo "AMD64 image pushed but not registered" >&2
            exit 1
        fi
    fi
fi
