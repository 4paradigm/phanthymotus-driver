"""Offline checks for the isolated M20 audio bridge."""
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import yaml

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
import device

class DeploymentTests(unittest.TestCase):

    def test_enabled_alsa_requires_explicit_device_passthrough(self):
        svc=yaml.safe_load((DRIVER/"deploy/alsa.override.yml").read_text())["services"]["deep-robotics-lynx-m20"]
        self.assertEqual(["/dev/snd:/dev/snd"],svc["devices"])
        self.assertEqual("true",svc["environment"]["M20_ALSA_PASSTHROUGH"])
        with patch.dict("os.environ",{},clear=True),patch.object(device,"M20Nodes") as nodes:
            with self.assertRaisesRegex(ValueError,"ALSA needs"):
                device.build_plugins({"microphone":{"enabled":True},"audio":{"backend":"alsa"}},"test",None)
        nodes.assert_not_called()
    def test_bridge_mode_skips_parent_core_participant(self):
        import main as entry
        import os
        with tempfile.TemporaryDirectory() as directory:
            profile=Path(directory)/"core.xml"
            profile.write_text("<dds/>")
            with patch.dict(os.environ,{"M20_CORE_FASTDDS_PROFILE":str(profile)}), \
                 patch.object(entry,"configure_body_dds"), patch.object(entry,"run_driver") as run:
                entry.main()
            self.assertIsNone(run.call_args.kwargs["config"]["ros"]["core_domain_id"])
    def test_service_contract(self):
        svc = yaml.safe_load((DRIVER/"deploy/service.yml").read_text())["deep-robotics-lynx-m20"]
        env = dict(line.split("=",1) for line in svc["environment"] if "=" in line)
        self.assertIn("/opt/phanthy-motus/.env", svc["env_file"])
        profile = "/opt/phanthy-motus/dds-local.xml"
        self.assertEqual("host",svc["network_mode"])
        self.assertIn(profile+":"+profile+":ro",svc["volumes"])
        self.assertEqual(profile,env["FASTRTPS_DEFAULT_PROFILES_FILE"])
        self.assertEqual(profile,env["M20_CORE_FASTDDS_PROFILE"])
        self.assertEqual("42",env["ROS_DOMAIN_ID"])


if __name__=="__main__":
    unittest.main()
