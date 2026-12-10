"""Deployment fragments must satisfy the iceoryx/model runtime contract."""
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent


class DeployContract(unittest.TestCase):
    def check(self, text):
        for needle in ('network_mode: host', 'ipc: host', 'pid: host',
                       'user: "1000:1000"', '/tmp:/tmp',
                       '/opt/phanthy-motus/dds-local.xml',
                       '/opt/phanthy-motus/models/q1:/opt/phanthy-motus/models/q1:ro',
                       'HOME: /tmp', 'ROS_LOG_DIR: /tmp/q1-ros-log',
                       ):
            self.assertIn(needle, text)

    def test_dashboard_fragment(self):
        self.check((HERE / 'deploy' / 'service.yml').read_text())

    def test_dockerfile_pins_and_verifies_iceoryx_archive(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        self.assertIn('ARG ICEORYX_SHA256=', dockerfile)
        self.assertIn('ICEORYX_SHA256}  /tmp/iceoryx.tar.gz', dockerfile)
        self.assertIn('codeload.github.com/eclipse-iceoryx/iceoryx/tar.gz/', dockerfile)

    def test_iceoryx_is_pruned_in_the_builder_not_after_the_runtime_copy(self):
        # A rm in a layer after COPY only adds a whiteout: the deleted bytes
        # still ship. Prune before the artefacts cross into the final stage.
        dockerfile = (HERE / 'Dockerfile').read_text()
        runtime = dockerfile.rindex('FROM ${ROS_BASE_IMAGE}')
        self.assertIn('/opt/iceoryx/lib/libiceoryx_posh_roudi*', dockerfile[:runtime])
        self.assertNotIn('/opt/iceoryx/lib/libiceoryx', dockerfile[runtime:].replace(
            'COPY --from=builder /opt/iceoryx/lib /opt/iceoryx/lib', ''))

    def test_dockerfile_keeps_asserting_the_microphone_dependency(self):
        dockerfile = (HERE / 'Dockerfile').read_text()
        self.assertIn('from audio_msgs.msg import AudioChunk', dockerfile)



if __name__ == '__main__':
    unittest.main()
