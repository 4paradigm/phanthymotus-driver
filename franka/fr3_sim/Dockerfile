# Build context: this directory plus common/ staged by the repo build script.
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ${ROS_BASE_IMAGE}

ARG APT_MIRROR=http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports
ARG ROS_APT_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu
ARG PYPI_MIRROR=https://pypi.tuna.tsinghua.edu.cn/simple/
ARG UV_PYTHON_INSTALL_MIRROR=https://registry.npmmirror.com/-/binary/python-build-standalone
ARG MENAGERIE_GIT_URL=https://ghfast.top/https://github.com/google-deepmind/mujoco_menagerie.git
ENV UV_PYTHON_INSTALL_DIR=/opt/uv-python \
    UV_CACHE_DIR=/tmp/fr3-uv-cache \
    PYTHONPATH=/work \
    PYTHONUNBUFFERED=1 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ROS_LOCALHOST_ONLY=0 \
    RCUTILS_COLORIZED_OUTPUT=0 \
    MUJOCO_GL=egl \
    PYOPENGL_PLATFORM=egl
RUN if [ -f /etc/apt/sources.list ]; then \
        sed -i -E "s@https?://(mirrors\.tencentyun\.com|ports\.ubuntu\.com)/ubuntu-ports@${APT_MIRROR}@g" /etc/apt/sources.list; \
    fi \
    && find -L /etc/apt/sources.list.d -type f \( -name '*.list' -o -name '*.sources' \) \
        -exec sed -i --follow-symlinks -E "s|https?://packages\.ros\.org/ros2/ubuntu|${ROS_APT_MIRROR}|g" {} + \
    && if [ -e /usr/sbin/ldconfig ]; then \
        cp -a /usr/sbin/ldconfig /tmp/ldconfig.masked-orig && ln -sf /bin/true /usr/sbin/ldconfig; \
    fi \
    && apt-get update \
    && apt-get install -y --no-install-recommends ca-certificates curl git python3-pip libegl1 libgl1 libopengl0 \
    && rm -rf /var/lib/apt/lists/* \
    && if [ -e /tmp/ldconfig.masked-orig ]; then \
        mv /tmp/ldconfig.masked-orig /usr/sbin/ldconfig; \
    fi \
    && test -x /usr/sbin/ldconfig && test -x /usr/sbin/ldconfig.real \
    && test "$(stat -c %s /usr/sbin/ldconfig.real)" -gt 100000
RUN pip3 install --no-cache-dir -i "${PYPI_MIRROR}" uv==0.9.18 \
    && UV_PYTHON_INSTALL_MIRROR="${UV_PYTHON_INSTALL_MIRROR}" uv python install 3.11.14 \
    && uv venv /opt/fr3-engine --python 3.11.14 \
    && uv pip install --default-index "${PYPI_MIRROR}" --only-binary=:all: \
        --python /opt/fr3-engine/bin/python 'mujoco==4.1.0' 'Pillow==13.0.0' \
    && uv cache clean \
    && /usr/bin/python3 -c 'import sys; assert sys.version_info[:2] == (3, 10)'

RUN <<'SH'
set -eu
pin=98a70c569c4c1b6da467a20012f766ee1f8dc521
tmp=$(mktemp -d)
(
    cd "$tmp"
    git init
    git remote add origin "${MENAGERIE_GIT_URL}"
    git sparse-checkout init --cone
    git sparse-checkout set franka_fr3 franka_emika_panda
    git fetch --depth=1 --filter=blob:none origin "$pin"
    git checkout FETCH_HEAD
    test "$(git rev-parse HEAD)" = "$pin"
    sha256sum -c <<'SUMS'
8f17f883872d6c95b63239bd82ca4374771deca9949b8fc9577356209f662ebe  franka_fr3/scene.xml
8a2d8fdc9dd73b1226ca34de5517e7c7eb08b850b68c3d36d9e93b1b183b9b86  franka_fr3/fr3.xml
d2a6539d0fd7c55c75c14f11c78f04505ee33f31d93e6112e3ad7120e5ee786a  franka_emika_panda/hand.xml
SUMS
)
mkdir -p /opt/fr3-model
mv "$tmp/franka_fr3" /opt/fr3-model/arm
cp "$tmp/franka_emika_panda/LICENSE" /opt/fr3-model/PANDA-HAND-LICENSE
PANDA_HAND="$tmp/franka_emika_panda" /opt/fr3-engine/bin/python - <<'PY'
import os
from pathlib import Path
from shutil import copyfile

import mujoco

arm_dir = Path('/opt/fr3-model/arm')
hand_dir = Path(os.environ['PANDA_HAND'])
arm = mujoco.MjSpec.from_file(str(arm_dir / 'scene.xml'))
hand = mujoco.MjSpec.from_file(str(hand_dir / 'hand.xml'))
arm.attach(hand, prefix='hand_', site=arm.site('attachment_site'))
for mesh in hand.meshes:
    name = Path(mesh.file).name
    target = arm_dir / 'assets' / name
    if target.exists():
        raise ValueError(f'FR3 and hand assets collide: {name}')
    copyfile(hand_dir / 'assets' / name, target)
scene = arm_dir / 'fr3-with-hand.xml'
scene.write_text(arm.to_xml())
model = mujoco.MjModel.from_xml_path(str(scene))
assert (model.nq, model.nu) == (9, 8)
PY
rm -rf "$tmp"
SH

WORKDIR /work
COPY common/ /work/common/
COPY __init__.py ipc.py engine.py bridge.py driver.yaml /work/franka/fr3_sim/
COPY deploy/ /deploy/
ENV FR3_SIM_SCENE=/opt/fr3-model/arm/fr3-with-hand.xml
EXPOSE 15712

# Don't open a probe connection: the bridge is the engine's only client.
CMD ["/bin/bash", "-c", "set -e; source /opt/ros/humble/setup.bash; umask 077; dir=$(mktemp -d /dev/shm/fr3-sim.XXXXXX); sock=$dir/engine.sock; bridge=; /opt/fr3-engine/bin/python -m franka.fr3_sim.engine --socket \"$sock\" --scene-path \"$FR3_SIM_SCENE\" --width 320 --height 240 & engine=$!; trap 'kill $engine ${bridge:+$bridge} 2>/dev/null || :; wait' EXIT; trap 'exit 143' TERM INT; for i in {1..200}; do [[ -S $sock ]] && break; kill -0 $engine; sleep 0.1; done; [[ -S $sock ]]; /usr/bin/python3 -m franka.fr3_sim.bridge --socket \"$sock\" --clock-mode realtime --mcp-port \"${FR3_SIM_MCP_PORT:-15712}\" & bridge=$!; wait -n \"$engine\" \"$bridge\""]
