"""Offline expression-only Jetson entry contract."""
import unittest
from pathlib import Path

Q1 = Path(__file__).resolve().parents[1]


class JetsonContract(unittest.TestCase):
    def test_expression_entry_is_isolated(self):
        entry = (Q1 / "deploy/jetson_main.py").read_text()
        self.assertIn("ExpressionCard", entry)
        self.assertNotIn("BatteryCard", entry)
        self.assertIn("q1-jetson-expression", entry)
        text = (Q1 / "deploy/compose.jetson.yaml").read_text()
        self.assertIn("linux/arm64", text)
        self.assertIn("Q1_ROBOT_DDS", text)
        self.assertIn("/opt/phanthy-motus/dds-local.xml:/opt/phanthy-motus/dds-local.xml:ro", text)
        self.assertNotIn("/tmp:/tmp", text)
        self.assertIn("jetson_main.py", (Q1 / "Dockerfile").read_text())


if __name__ == "__main__":
    unittest.main()
