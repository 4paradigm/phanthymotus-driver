"""Offline board installer checks; never install services or fetch dependencies."""
import importlib.util
import json
import os
from pathlib import Path
import pwd
import ast
import re
import subprocess
import sys
import tempfile
import unittest

WORKER = Path(__file__).parent / 'deploy' / 'worker'
SPEC = importlib.util.spec_from_file_location('cruzr_sdk_preflight', WORKER / 'check_sdk.py')
preflight = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(preflight)


class InstallerTests(unittest.TestCase):
    def sdk_fixture(self, folder, omit=None):
        package = Path(folder) / 'rosa'
        package.mkdir()
        for module, names in preflight.REQUIRED.items():
            path = package / ('__init__.py' if module == 'rosa' else module.split('.')[-1] + '.py')
            path.write_text('\n'.join(name + ' = object()' for name in names
                                      if (module, name) != omit))

    def test_board_sdk_preflight_reports_interpreter_without_hardware_init(self):
        with tempfile.TemporaryDirectory() as folder:
            self.sdk_fixture(folder)
            result = subprocess.run([sys.executable, str(WORKER / 'check_sdk.py')],
                                    env={**os.environ, 'PYTHONPATH': folder},
                                    capture_output=True, text=True)
            self.assertEqual(0, result.returncode, result.stderr)
            report = json.loads(result.stdout)
            self.assertEqual(sys.executable, report['python'])
            self.assertIn('imports_only', report['check'])

    def test_missing_sdk_symbol_fails_before_service_install(self):
        with tempfile.TemporaryDirectory() as folder:
            self.sdk_fixture(folder, omit=('rosa.hardware', 'Chassis'))
            result = subprocess.run([sys.executable, str(WORKER / 'check_sdk.py')],
                                    env={**os.environ, 'PYTHONPATH': folder},
                                    capture_output=True, text=True)
            self.assertNotEqual(0, result.returncode)
            self.assertIn('rosa.hardware.Chassis is missing', result.stderr)
            self.assertIn('does not download', result.stderr)

    def test_check_only_renders_current_account_and_explicit_interpreter(self):
        with tempfile.TemporaryDirectory() as folder:
            self.sdk_fixture(folder)
            account = pwd.getpwuid(os.getuid()).pw_name
            env = {**os.environ, 'PYTHONPATH': folder,
                   'WORKER_USER': account, 'WORKER_PYTHON': sys.executable}
            result = subprocess.run(['bash', str(WORKER / 'install.sh'), '--check'],
                                    env=env, capture_output=True, text=True)
            self.assertEqual(0, result.returncode, result.stderr)
            self.assertIn('User=' + account, result.stdout)
            self.assertIn('ExecStart=' + sys.executable + ' ', result.stdout)
            self.assertNotIn('@WORKER_', result.stdout)
            self.assertNotIn('uv run', result.stdout)
            self.assertNotIn('/home/3rbadm', result.stdout)
            self.assertIn('EnvironmentFile=-/etc/default/cruzr-y1-rosa-worker', result.stdout)
            self.assertNotIn('Environment=CRUZR_Y1_CHASSIS_SERVICE_ID=', result.stdout)

    def test_post_install_health_endpoint_matches_worker_default(self):
        # Parse the default without importing/initializing the SDK or starting a service.
        tree = ast.parse((WORKER / 'main.py').read_text())
        defaults = [node.args[1].value for node in ast.walk(tree)
                    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                    and node.func.attr == 'get' and len(node.args) == 2
                    and isinstance(node.args[0], ast.Constant)
                    and node.args[0].value == 'CRUZR_Y1_WORKER_PORT'
                    and isinstance(node.args[1], ast.Constant)]
        self.assertEqual(1, len(defaults))
        installer = (WORKER / 'install.sh').read_text()
        endpoint = re.search(r'(?m)^curl[^\n]* (http://[^\s]+/health)$', installer)
        self.assertIsNotNone(endpoint)
        self.assertEqual(f'http://127.0.0.1:{defaults[0]}/health', endpoint[1])
        self.assertGreater(endpoint.start(), installer.index('systemctl restart'))

    def test_invalid_interpreter_fails_before_sdk_or_install(self):
        env = {**os.environ, 'WORKER_PYTHON': '/no/such/sdk/python'}
        result = subprocess.run(['bash', str(WORKER / 'install.sh'), '--check'],
                                env=env, capture_output=True, text=True)
        self.assertNotEqual(0, result.returncode)
        self.assertIn('WORKER_PYTHON', result.stderr)
