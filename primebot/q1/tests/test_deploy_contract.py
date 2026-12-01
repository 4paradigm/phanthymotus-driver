"""Deployment fragments must satisfy the iceoryx runtime contract."""
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent


class DeployContract(unittest.TestCase):
    def check(self, text):
        for needle in ('network_mode: host', 'ipc: host', 'pid: host',
                       'user: "1000:1000"', '/tmp:/tmp',
                       '/opt/phanthy-motus/dds-local.xml'):
            self.assertIn(needle, text)

    def test_dashboard_fragment(self):
        self.check((HERE / 'deploy' / 'service.yml').read_text())

    def test_compose_fragment(self):
        self.check((HERE / 'deploy' / 'compose.yaml').read_text())


if __name__ == '__main__':
    unittest.main()
