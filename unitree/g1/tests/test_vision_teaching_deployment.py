"""The teaching canvas shares the fleet ROS domain and uses one G1 bundle."""
from pathlib import Path
import unittest

import yaml


class TeachingDeploymentTest(unittest.TestCase):
    def test_stack_uses_one_driver_and_fleet_dds_and_logging(self):
        root = Path(__file__).resolve().parents[1] / "deploy/vision2pose"
        services = yaml.safe_load((root / "compose.yaml").read_text())["services"]
        self.assertEqual(set(services), {"core", "g1"})
        profile = "/opt/phanthy-motus/dds-local.xml"
        for service in services.values():
            self.assertEqual(service["environment"]["ROS_DOMAIN_ID"], "42")
            self.assertEqual(service["environment"]["FASTRTPS_DEFAULT_PROFILES_FILE"], profile)
            self.assertIn(f"{profile}:{profile}:ro", service["volumes"])
            self.assertEqual(service["logging"], {"driver": "local",
                             "options": {"max-size": "10m", "max-file": "3"}})
        plugins = yaml.safe_load((root / "g1.yaml").read_text())["plugins"]
        for name in ("pose_3d", "vision2pose", "pose2control", "camera", "state"):
            self.assertTrue(plugins[name]["enabled"])
