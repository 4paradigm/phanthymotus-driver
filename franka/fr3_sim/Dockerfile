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
import numpy as np
from PIL import Image, ImageDraw

arm_dir = Path('/opt/fr3-model/arm')
hand_dir = Path(os.environ['PANDA_HAND'])
wrist = dict(name='wrist', pos=(.06264, -.00702, .03804),
             xyaxes=(-.02477, .99968, .00454, .89490, .02015, .44582), fovy=43.42)
contact = dict(friction=(2.0, .05, .01), condim=6,
               solref=(.004, 1), solimp=(.95, .99, .001, .5, 2))
q_right = [.8335, -.1098, -.6333, -2.6542, -1.8377, 2.2846, .0972]
q_left = [-.7911, .0514, .6714, -2.5971, 1.9253, 2.1545, -.0989]
ball_pos = (.249, .405, .020)

rng = np.random.default_rng(42)
rows = np.arange(256)[:, None]
grain = rng.normal(0, 2.4, (256, 256)) + 2.5 * np.sin(rows * np.pi / 4)
texture = Image.fromarray(np.uint8(np.clip(np.array([186, 140, 88]) + grain[..., None], 0, 255)))
draw = ImageDraw.Draw(texture, 'RGBA')
draw.rectangle((0, 106, 255, 133), fill=(229, 197, 140, 62))
for y in (3, 104, 135, 252):
    draw.line((0, y, 255, y), fill=(97, 60, 27, 80), width=1)
texture.save(arm_dir / 'assets/cardboard_tex.png')

def arm_with_hand():
    arm = mujoco.MjSpec.from_file(str(arm_dir / 'fr3.xml'))
    hand = mujoco.MjSpec.from_file(str(hand_dir / 'hand.xml'))
    site = arm.site('attachment_site')
    site.quat = (.9238795, 0, 0, -.3826834)
    hand.body('hand').quat = (1, 0, 0, 0)
    for key in list(arm.keys):
        arm.delete(key)
    arm.attach(hand, prefix='hand_', site=site)
    return arm

right = arm_with_hand()
arm_kv = (150., 150., 120., 120., 40., 40., 40.)
for i, kv in enumerate(arm_kv, 1):
    right.actuator(f'fr3_joint{i}').biasprm[2] = -kv
right.body('hand_hand').add_camera(**wrist)
for pad in right.geoms:
    if pad.classname.name.startswith('hand_fingertip_pad_collision_'):
        for field, value in contact.items():
            setattr(pad, field, value)

left = arm_with_hand()
box = mujoco.mjtGeom.mjGEOM_BOX
z_cv = np.array([-.44558, -.01511, .89511])
for arm, side in ((right, 1), (left, -1)):
    for name, pos, size in (
        ('d435i_housing', (side*.076, -.007, .010), (.0125, .045, .0125)),
        ('d435i_bracket', (side*.052, -.007, -.008), (.024, .022, .006)),
    ):
        tilt = -side * .462 if name == 'd435i_housing' or arm is left else 0.
        quat = np.empty(4)
        mujoco.mju_axisAngle2Quat(quat, np.array([0., 1., 0.]), tilt)
        if arm is right:
            rotation = np.empty(9)
            mujoco.mju_quat2Mat(rotation, quat)
            signs = np.array(list(np.ndindex(2, 2, 2))) * 2 - 1
            corners = np.array(pos) + (signs * size) @ rotation.reshape(3, 3).T
            assert np.all((corners - wrist['pos']) @ z_cv <= -.006), name
            if name == 'd435i_housing':
                assert rotation.reshape(3, 3)[0, 2] < 0
        arm.body('hand_hand').add_geom(name=name, type=box, pos=pos, size=size, quat=quat,
                                       rgba=(.90, .91, .92, 1), contype=0, conaffinity=0, mass=0)
left_model = left.compile()
left_data = mujoco.MjData(left_model)
left_data.qpos[:] = [*q_left, .04, .04]
mujoco.mj_forward(left_model, left_data)
for joint in list(left.joints):
    body = joint.parent
    bid = left_model.body(body.name).id
    parent = left_model.body_parentid[bid]
    inverse = np.empty(4)
    local_pos, local_quat = np.empty(3), np.empty(4)
    mujoco.mju_negQuat(inverse, left_data.xquat[parent])
    mujoco.mju_rotVecQuat(local_pos, left_data.xpos[bid] - left_data.xpos[parent], inverse)
    mujoco.mju_mulQuat(local_quat, inverse, left_data.xquat[bid])
    body.pos, body.quat = local_pos, local_quat
for entries in (left.keys, left.actuators, left.equalities, left.tendons, left.joints):
    for entry in list(entries):
        left.delete(entry)

# Attach the right arm before adding the ball so qpos keeps the calibrated order.
workcell = mujoco.MjSpec.from_string('''<mujoco model="FR3 pingpong workcell">
  <compiler angle="radian" meshdir="assets" texturedir="assets"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81" cone="elliptic" impratio="10"/>
  <visual>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.25 0.25 0.25" specular="0.10 0.10 0.10"/>
  </visual>
  <asset>
    <material name="alu_slat" rgba="0.72 0.74 0.77 1" specular="0.55" shininess="0.65" reflectance="0.12"/>
    <texture name="cardboard_tex" type="2d" file="cardboard_tex.png"/>
    <material name="cardboard_mat" texture="cardboard_tex" texrepeat="1 1" specular="0.04" shininess="0.05"/>
    <material name="pingpong_mat" rgba="0.96 0.42 0.04 1" specular="0.08" shininess="0.15"/>
  </asset>
  <worldbody>
    <light pos="0.4 0.85 2.0" dir="-0.15 -0.35 -0.92" type="directional" diffuse="0.45 0.45 0.45" specular="0.10 0.10 0.10" castshadow="true"/>
    <light pos="-0.6 0.05 1.8" dir="0.25 0.15 -0.95" type="directional" diffuse="0.25 0.25 0.25" specular="0.05 0.05 0.05" castshadow="false"/>
    <geom name="floor" type="plane" pos="0 0 -0.725" size="3 3 0.05" friction="1 0.01 0.005" condim="6" rgba="0.18 0.18 0.18 1"/>
    <body name="table">
      <geom name="tabletop" type="box" pos="0 0.235 -0.025" size="0.64 0.34 0.025" friction="1 0.01 0.005" condim="6" rgba="0.16 0.17 0.19 1"/>
    </body>
    <body name="pedestal">
      <geom type="box" pos="0 0 .28" size=".065 .065 .28" rgba="0.52 0.54 0.57 1"/>
      <geom type="box" pos="0 0 .565" size=".105 .075 .015" rgba="0.86 0.88 0.90 1"/>
      <geom type="box" pos="0 0 .612" size=".137 .050 .032" rgba="0.78 0.80 0.82 1"/>
      <geom name="right_flange" type="box" pos=".141 0 .641" size=".004 .065 .053" rgba="0.86 0.88 0.90 1"/>
      <geom name="left_flange" type="box" pos="-.141 0 .641" size=".004 .065 .053" rgba="0.86 0.88 0.90 1"/>
    </body>
    <site name="right_mount" pos="0.145 0 0.641" quat="0.651457 0.262649 0.663397 0.257922"/>
    <site name="left_mount" pos="-0.145 0 0.641" quat="-0.269125 0.658819 0.274113 -0.646832"/>
    <camera name="top" pos="0 0.111 0.915" xyaxes="1 0 0 0 0.995227 0.097583" fovy="43.38"/>
    <body name="cardboard_box" pos="0.325 0.215 0"/>
    <body name="left_cardboard_box" pos="-0.265 0.285 0"/>
  </worldbody>
</mujoco>''', assets={'cardboard_tex.png': (arm_dir / 'assets/cardboard_tex.png').read_bytes()})
for name, collides, hx, hy in (('cardboard_box', 1, .050, .070), ('left_cardboard_box', 0, .070, .050)):
    for pos, size in (
        ((0, 0, .002), (hx, hy, .002)),
        ((-(hx-.0025), 0, .025), (.0025, hy, .023)),
        ((hx-.0025, 0, .025), (.0025, hy, .023)),
        ((0, -(hy-.0025), .025), (hx-.005, .0025, .023)),
        ((0, hy-.0025, .025), (hx-.005, .0025, .023)),
    ):
        workcell.body(name).add_geom(type=box, pos=pos, size=size, material='cardboard_mat',
                                    contype=collides, conaffinity=collides)
for i in range(32):
    workcell.body('table').add_geom(type=box, pos=(-.62 + .04*i, .235, .0002),
                                   size=(.0175, .34, .0002), material='alu_slat',
                                   contype=0, conaffinity=0)
workcell.attach(right, prefix='', site=workcell.site('right_mount'))
workcell.attach(left, prefix='left_', site=workcell.site('left_mount'))
ball = workcell.worldbody.add_body(name='pingpong_ball', pos=ball_pos)
ball.add_freejoint(name='pingpong_ball_joint')
ball.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=(.020, 0, 0), mass=.005,
              material='pingpong_mat', **contact)
workcell.add_key(name='home', qpos=[*q_right, .04, .04, *ball_pos, 1, 0, 0, 0],
                 ctrl=[*q_right, 255])

# The serialized spec resolves both arms' and both hands' meshes from assets/.
for mesh in mujoco.MjSpec.from_file(str(hand_dir / 'hand.xml')).meshes:
    name = Path(mesh.file).name
    target = arm_dir / 'assets' / name
    if target.exists():
        raise ValueError(f'FR3 and hand assets collide: {name}')
    copyfile(hand_dir / 'assets' / name, target)
scene = arm_dir / 'fr3-with-hand.xml'
scene.write_text(workcell.to_xml())
model = mujoco.MjModel.from_xml_path(str(scene))
assert (model.nq, model.nu) == (16, 8)
assert all(model.body(name).id >= 0 for name in ('pingpong_ball', 'cardboard_box', 'left_fr3_link0'))
assert all(model.camera(name).id >= 0 for name in ('top', 'wrist'))
assert [model.joint(i).name for i in range(model.njnt)] == [
    *(f'fr3_joint{i}' for i in range(1, 8)), 'hand_finger_joint1', 'hand_finger_joint2', 'pingpong_ball_joint',
]
right_fingers = [model.body(f'hand_{side}_finger').id for side in ('left', 'right')]
pads = np.flatnonzero(np.isin(model.geom_bodyid, right_fingers) & (model.geom_condim == contact['condim']))
assert len(pads) == 10 and np.allclose(model.geom_friction[pads], contact['friction'])
assert np.array_equal(-model.actuator_biasprm[:7, 2], arm_kv)
assert np.all(model.opt.timestep * (-model.actuator_biasprm[:7, 2]) / (2 * model.dof_armature[:7]) < 1.0)
impact = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, impact, model.key('home').id)
impact.qvel[6] = .5
mujoco.mj_forward(model, impact)
mujoco.mj_step(model, impact, nstep=250)
assert np.max(np.abs(impact.qvel[:7])) <= .02, impact.qvel[:7]
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key('home').id)
mujoco.mj_forward(model, data)
top = data.camera('top')
focal = 120 / np.tan(np.deg2rad(model.camera('top').fovy[0]) / 2)
# The right wrist origin is cropped; check the palm at its finger mount instead.
for name, tip in (('hand_hand', .05), ('left_hand_hand', 0.),
                  ('hand_left_finger', .054), ('hand_right_finger', .054)):
    body = data.body(name)
    point = body.xpos + tip * body.xmat.reshape(3, 3)[:, 2]
    x, y, z = top.xmat.reshape(3, 3).T @ (point - top.xpos)
    assert z < 0 and 0 < 212 - focal*x/z < 424 and 0 < 120 + focal*y/z < 240, name

def assert_no_workcell_penetration():
    for hit in data.contact:
        names = {model.body(int(model.geom_bodyid[g])).name for g in hit.geom}
        assert not any(name.startswith(('fr3_', 'hand_', 'left_fr3_', 'left_hand_'))
                       for name in names), (names, hit.dist)

assert_no_workcell_penetration()
mujoco.mj_step(model, data, nstep=50)
mujoco.mj_forward(model, data)
assert_no_workcell_penetration()
assert np.isfinite(data.qpos).all() and np.isfinite(data.xpos).all()
assert .38 < data.body('hand_hand').xpos[2] < .56, data.body('hand_hand').xpos
assert .018 < data.body('pingpong_ball').xpos[2] < .022, data.body('pingpong_ball').xpos
assert np.allclose(data.body('pingpong_ball').xpos[:2], ball_pos[:2], atol=.001)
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
CMD ["/bin/bash", "-c", "set -e; source /opt/ros/humble/setup.bash; umask 077; dir=$(mktemp -d /dev/shm/fr3-sim.XXXXXX); sock=$dir/engine.sock; bridge=; /opt/fr3-engine/bin/python -m franka.fr3_sim.engine --socket \"$sock\" --scene-path \"$FR3_SIM_SCENE\" --width 424 --height 240 & engine=$!; trap 'kill $engine ${bridge:+$bridge} 2>/dev/null || :; wait' EXIT; trap 'exit 143' TERM INT; for i in {1..200}; do [[ -S $sock ]] && break; kill -0 $engine; sleep 0.1; done; [[ -S $sock ]]; /usr/bin/python3 -m franka.fr3_sim.bridge --socket \"$sock\" --clock-mode realtime --mcp-port \"${FR3_SIM_MCP_PORT:-15712}\" & bridge=$!; wait -n \"$engine\" \"$bridge\""]
