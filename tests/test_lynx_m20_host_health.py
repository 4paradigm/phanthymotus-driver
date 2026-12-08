import sys,unittest,tempfile
from pathlib import Path
from unittest.mock import patch
DRIVER=Path(__file__).resolve().parents[1]/"deep_robotics/lynx_m20"
sys.path.insert(0,str(DRIVER))
from host_health import HostMetrics, memory
class HostTest(unittest.TestCase):
    def test_cpu_memory_and_thermal(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);z=p/"thermal_zone0";z.mkdir()
            (z/"type").write_text("soc")
            (z/"temp").write_text("39769")
            (p/"meminfo").write_text("MemTotal: 1000 kB\nMemAvailable: 250 kB\n")
            (p/"stat").write_text("cpu 10 0 10 80 0 0 0 0\n")
            m=HostMetrics(p,p,p)
            a=m.snapshot()
            self.assertIsNone(a["cpu_usage_pct"])
            self.assertEqual(75,a["memory"]["used_pct"])
            self.assertEqual(39.769,a["temperatures"][0]["temperature_c"])
            self.assertIsNone(a["remote_hosts"]["AOS"])
            (p/"stat").write_text("cpu 30 0 10 100 0 0 0 0\n")
            self.assertEqual(50,m.snapshot()["cpu_usage_pct"])
    def test_missing_and_invalid(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            (p/"meminfo").write_text("MemTotal: 1 kB\nMemAvailable: 9 kB\n")
            s=HostMetrics(p,p,p).snapshot()
            self.assertFalse(s["available"])
            self.assertIsNone(s["memory"])
            self.assertEqual([],s["temperatures"])
    def test_no_counter_reset_as_valid_usage(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);m=HostMetrics(p,p,p)
            (p/"stat").write_text("cpu 10 0 10 80 0 0 0 0\n")
            m.snapshot()
            (p/"stat").write_text("cpu 1 0 1 8 0 0 0 0\n")
            self.assertIsNone(m.snapshot()["cpu_usage_pct"])
