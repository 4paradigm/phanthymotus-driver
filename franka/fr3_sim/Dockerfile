# Build context: this directory plus common/ staged by the repo build script.
ARG ROS_BASE_IMAGE=bj-warehouse.tencentcloudcr.com/phanthy-motus/ros-base:latest
FROM ghcr.io/astral-sh/uv:0.9.18 AS uv
FROM ${ROS_BASE_IMAGE}

ARG UV_INDEX_URL=""
COPY --from=uv /uv /usr/local/bin/uv
ENV UV_PYTHON_INSTALL_DIR=/opt/uv-python \
    UV_CACHE_DIR=/tmp/fr3-uv-cache \
    PYTHONPATH=/work \
    PYTHONUNBUFFERED=1 \
    MUJOCO_GL=egl \
    PYOPENGL_PLATFORM=egl
RUN apt-get update \
    && apt-get install -y --no-install-recommends libegl1 libgl1 libopengl0 \
    && rm -rf /var/lib/apt/lists/*
RUN uv python install 3.11.14 \
    && uv venv /opt/fr3-engine --python 3.11.14 \
    && uv pip install ${UV_INDEX_URL:+--default-index "$UV_INDEX_URL"} --python /opt/fr3-engine/bin/python 'mujoco==4.1.0' 'Pillow==13.0.0' \
    && uv cache clean \
    && /usr/bin/python3 -c 'import sys; assert sys.version_info[:2] == (3, 10)'

RUN <<'SH'
set -eu
pin=98a70c569c4c1b6da467a20012f766ee1f8dc521
prefix=mujoco_menagerie-$pin
tmp=$(mktemp -d)
curl -fsSL --retry 3 --connect-timeout 20 --max-time 300 \
    "https://codeload.github.com/google-deepmind/mujoco_menagerie/tar.gz/$pin" -o "$tmp/menagerie.tar.gz"
echo "1e47bf05840f983af33eb4dbd05955d0e82c2673107ea679660edf7bbb8c68aa  $tmp/menagerie.tar.gz" | sha256sum -c -
tar -xzf "$tmp/menagerie.tar.gz" -C "$tmp" "$prefix/franka_fr3" "$prefix/franka_emika_panda"
mkdir -p /opt/fr3-model
mv "$tmp/$prefix/franka_fr3" /opt/fr3-model/arm
cp "$tmp/$prefix/franka_emika_panda/LICENSE" /opt/fr3-model/PANDA-HAND-LICENSE
PANDA_HAND="$tmp/$prefix/franka_emika_panda" /opt/fr3-engine/bin/python - <<'PY'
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
ENV FR3_SIM_SCENE=/opt/fr3-model/arm/fr3-with-hand.xml

# Don't open a probe connection: the bridge is the engine's only client.
CMD ["/bin/bash", "-c", "set -e; source /opt/ros/humble/setup.bash; umask 077; dir=$(mktemp -d /dev/shm/fr3-sim.XXXXXX); sock=$dir/engine.sock; bridge=; /opt/fr3-engine/bin/python -m franka.fr3_sim.engine --socket \"$sock\" --scene-path \"$FR3_SIM_SCENE\" --width 320 --height 240 & engine=$!; trap 'kill $engine ${bridge:+$bridge} 2>/dev/null || :; wait' EXIT; trap 'exit 143' TERM INT; for i in {1..200}; do [[ -S $sock ]] && break; kill -0 $engine; sleep 0.1; done; [[ -S $sock ]]; /usr/bin/python3 -m franka.fr3_sim.bridge --socket \"$sock\" --clock-mode realtime & bridge=$!; wait -n \"$engine\" \"$bridge\""]
