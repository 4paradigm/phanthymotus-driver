from pathlib import Path
from xml.etree import ElementTree

import yaml

ROOT = Path(__file__).resolve().parents[1] / 'franka/fr3_sim'


def test_compose_keeps_simulation_isolated_and_only_enables_recorder():
    spec = yaml.safe_load((ROOT / 'deploy/compose.fr3-sim.yaml').read_text())
    services = spec['services']
    assert {k: v['mem_limit'] for k, v in services.items()} == {
        'fr3-sim': '2.5g', 'agent-core': '1g', 'perception': '1g', 'actucore-lite': '1.5g',
    }
    assert spec['networks']['sim']['internal'] is True
    for service in services.values():
        assert service['networks'] == ['sim']
        assert not {'network_mode', 'ipc', 'ports', 'privileged', 'devices'} & service.keys()
        assert service['environment']['ROS_DOMAIN_ID'] == '87'
    assert services['fr3-sim']['runtime'] == 'nvidia'
    manifest_path = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
    sim = services['fr3-sim']
    assert sim['environment']['NVIDIA_VISIBLE_DEVICES'] == 'all'
    assert sim['environment']['__EGL_VENDOR_LIBRARY_FILENAMES'] == manifest_path
    assert sim['volumes'] == [{'type': 'bind', 'source': manifest_path, 'target': manifest_path,
                               'read_only': True, 'bind': {'create_host_path': False}}]
    assert services['actucore-lite']['environment']['CONFIG_PATH'] == '/run/fr3_sim_actucore.yaml'
    plugins = yaml.safe_load(spec['configs']['recorder_only']['content'])['plugins']
    assert {name for name, cfg in plugins.items() if cfg['enabled']} == {'vla_recorder'}
    assert plugins['vla_recorder']['state_names'] == plugins['vla_recorder']['action_names'] == [
        *(f'fr3_joint{i}' for i in range(1, 8)), 'fr3_gripper',
    ]
    dds = ElementTree.fromstring(spec['configs']['sim_dds']['content'])
    assert dds.find('.//{*}useBuiltinTransports').text == 'false'
    assert dds.find('.//{*}type').text == 'UDPv4'


def test_driver_image_copies_modules_but_no_local_model_assets():
    manifest = yaml.safe_load((ROOT / 'driver.yaml').read_text())
    assert manifest['build_context_extras'] == ['../../common']
    assert 'mcp_url' not in manifest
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
    assert 'assert (model.nq, model.nu) == (9, 8)' in dockerfile
    assert 'pip3 install --no-cache-dir -i "${PYPI_MIRROR}" uv==0.9.18' in dockerfile
    assert 'uv pip install --default-index "${PYPI_MIRROR}" --only-binary=:all:' in dockerfile
    assert 'libegl1 libgl1 libopengl0' in dockerfile
