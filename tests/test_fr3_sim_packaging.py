from pathlib import Path
import subprocess
import sys

import yaml

from franka.fr3_sim.bridge import VPD_ACTION, build_bundle, describe

REPO = Path(__file__).resolve().parents[1]
ROOT = REPO / 'franka/fr3_sim'


def test_service_follows_fleet_contract_without_raw_devices():
    assert not (ROOT / 'deploy/compose.fr3-sim.yaml').exists()
    subprocess.run([sys.executable, '-B', 'scripts/check_service_yml.py', 'franka/fr3_sim'],
                   cwd=REPO, check=True, timeout=10)
    sim = yaml.safe_load((ROOT / 'deploy/service.yml').read_text())['franka-fr3-sim']
    assert sim['image'] == '__IMAGE__'
    assert sim['network_mode'] == 'host' and sim['runtime'] == 'nvidia'
    assert sim['mem_limit'] == '2.5g' and sim['init'] is True and sim['restart'] == 'always'
    assert not {'privileged', 'devices', 'device_cgroup_rules', 'ports'} & sim.keys()
    assert sim['logging'] == {'driver': 'local', 'options': {'max-size': '10m', 'max-file': '3'}}
    profile = '/opt/phanthy-motus/dds-local.xml'
    manifest_path = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
    assert set(sim['volumes']) == {f'{path}:{path}:ro' for path in (profile, manifest_path)}
    assert {'ROS_DOMAIN_ID=42', f'FASTRTPS_DEFAULT_PROFILES_FILE={profile}',
            'NVIDIA_VISIBLE_DEVICES=all', f'__EGL_VENDOR_LIBRARY_FILENAMES={manifest_path}'} <= set(sim['environment'])


def test_driver_image_copies_modules_but_no_local_model_assets():
    manifest = yaml.safe_load((ROOT / 'driver.yaml').read_text())
    assert manifest['build_context_extras'] == ['../../common']
    assert manifest['port'] == 15712
    assert manifest['mcp_url'] == 'http://localhost:15712/mcp'
    assert manifest['cards'] == [{key: item[key] for key in ('name', 'type')}
                                 for item in build_bundle().get_all_tools()]
    assert {'topic': VPD_ACTION, 'format': 'control/joint'} in describe()['topic_out']
    dockerfile = (ROOT / 'Dockerfile').read_text()
    files = {'__init__.py', 'ipc.py', 'engine.py', 'bridge.py', 'driver.yaml'}
    image_copy = next(line.split() for line in dockerfile.splitlines() if line.endswith('/work/franka/fr3_sim/'))
    assert set(image_copy[1:-1]) == files
    assert all((ROOT / file).is_file() for file in files)
    assert '/opt/fr3-engine/bin/python -m franka.fr3_sim.engine' in dockerfile
    assert '/usr/bin/python3 -m franka.fr3_sim.bridge' in dockerfile
    assert '/dev/shm/fr3-sim.' in dockerfile
    assert 'ghcr.io' not in dockerfile and 'codeload.github.com' not in dockerfile
    for arg in ('APT_MIRROR', 'ROS_APT_MIRROR', 'PYPI_MIRROR',
                'UV_PYTHON_INSTALL_MIRROR', 'MENAGERIE_GIT_URL'):
        assert f'ARG {arg}=' in dockerfile
    assert 'git sparse-checkout set franka_fr3 franka_emika_panda' in dockerfile
    assert 'git fetch --depth=1 --filter=blob:none' in dockerfile
    assert 'test "$(git rev-parse HEAD)" = "$pin"' in dockerfile
    assert 'sha256sum -c' in dockerfile
    assert 'assert (model.nq, model.nu) == (16, 8)' in dockerfile
    assert "workcell.attach(left, prefix='left_'" in dockerfile
    assert "ball.add_freejoint(name='pingpong_ball_joint')" in dockerfile
    assert '<body name="cardboard_box" pos="0.325 0.215 0"' in dockerfile
    assert '<body name="left_cardboard_box" pos="-0.265 0.285 0"' in dockerfile
    assert '<site name="right_mount" pos="0.145 0 0.641"' in dockerfile
    assert '<site name="left_mount" pos="-0.145 0 0.641"' in dockerfile
    assert '<camera name="top" pos="0 0.111 0.915" xyaxes="1 0 0 0 0.995227 0.097583" fovy="43.38"' in dockerfile
    assert 'mj_step(model, data, nstep=50)' in dockerfile
    assert '<headlight ambient="0.35 0.35 0.35"' in dockerfile
    assert dockerfile.count('type="directional"') == 2
    for material in ('alu_slat', 'cardboard_mat', 'pingpong_mat'):
        assert f'<material name="{material}"' in dockerfile
    assert 'size="0.64 0.34 0.025"' in dockerfile and 'for i in range(32)' in dockerfile
    assert '--width 424 --height 240' in dockerfile and 'fovy=43.42' in dockerfile
    assert '<texture name="cardboard_tex" type="2d" file="cardboard_tex.png"/>' in dockerfile
    assert 'flap_' not in dockerfile
    assert 'pip3 install --no-cache-dir -i "${PYPI_MIRROR}" uv==0.9.18' in dockerfile
    assert 'uv pip install --default-index "${PYPI_MIRROR}" --only-binary=:all:' in dockerfile
    assert 'libegl1 libgl1 libopengl0' in dockerfile
    for snippet in ('COPY deploy/ /deploy/', 'EXPOSE 15712', '--mcp-port',
                    'ln -sf /bin/true /usr/sbin/ldconfig',
                    'mv /tmp/ldconfig.masked-orig /usr/sbin/ldconfig',
                    'test -x /usr/sbin/ldconfig.real', 'stat -c %s /usr/sbin/ldconfig.real'):
        assert snippet in dockerfile
