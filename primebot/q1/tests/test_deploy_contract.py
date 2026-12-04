"""Deployment fragments must satisfy the iceoryx runtime contract."""
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent


class DeployContract(unittest.TestCase):
    def check(self, text):
        for needle in ('network_mode: host', 'ipc: host', 'pid: host',
                       'user: "1000:1000"', '/tmp:/tmp',
                       '/opt/phanthy-motus/dds-local.xml',
                       '/opt/phanthy-motus/models/q1:/opt/phanthy-motus/models/q1:ro'):
            self.assertIn(needle, text)

    def test_dashboard_fragment(self):
        self.check((HERE / 'deploy' / 'service.yml').read_text())

    def test_dockerfile_pins_and_verifies_iceoryx_archive(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        self.assertIn('ARG ICEORYX_SHA256=', dockerfile)
        self.assertIn('ICEORYX_SHA256}  /tmp/iceoryx.tar.gz', dockerfile)
        self.assertIn('codeload.github.com/eclipse-iceoryx/iceoryx/tar.gz/', dockerfile)

    def test_model_path_matches_mount(self):
        config = (HERE / 'config.yaml').read_text()
        self.assertIn('model_path: /opt/phanthy-motus/models/q1/q1_v3.urdf', config)


if __name__ == '__main__':
    unittest.main()
