import sys, unittest, pathlib
from unittest.mock import Mock,patch
from types import SimpleNamespace as N
DRIVER=pathlib.Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"
sys.path.insert(0,str(DRIVER))
from mapping import build
from types import SimpleNamespace as N
def test_conversion():
    from mapping import Client,map_name
    calls=[]
    def runner(argv,**kw):
        calls.append(argv)
        return N(returncode=0,stdout="active" if "systemctl" in argv[-1] else "/map")
    cfg={"host":"10.21.31.106","user":"user","identity_file":"/run/secrets/key","known_hosts_file":"/run/secrets/known_hosts","allow_control":True}
    c=Client(cfg,runner)
    assert c.command("start_mapping",{"map_name":"test_map","confirm":True})["mapping_service"]=="active"
    assert calls[0][-1].endswith("start test_map false")
    assert "StrictHostKeyChecking=yes" in calls[0]
    count=len(calls)
    for args in [{"map_name":"a; rm x","confirm":True},{"map_name":"valid","confirm":"true"}]:
        try:c.command("start_mapping",args)
        except ValueError:pass
        else:raise AssertionError("unsafe args accepted")
    assert len(calls)==count

class CardTest(unittest.TestCase):
    def test_conversion(self):test_conversion()
    def test_registration(self):
        self.assertIn('from mapping import build', (DRIVER/"device.py").read_text(encoding="utf-8"))
        self.assertIn('name: mapping,', (DRIVER/"driver.yaml").read_text(encoding="utf-8"))
        self.assertIn('mapping.py', (DRIVER/"Dockerfile").read_text(encoding="utf-8"))
        self.assertIn('mapping:', (DRIVER/"config.yaml").read_text(encoding="utf-8"))

    def test_no_boot_motion(self):
        from mapping import Mapping
        client=Mock();card=Mapping({"enabled":True},client)
        card.start();self.assertEqual("ready",card.dispatch("start",{})["state"])
        self.assertEqual("idle",card.dispatch("stop",{})["state"])
        client.command.assert_not_called()
