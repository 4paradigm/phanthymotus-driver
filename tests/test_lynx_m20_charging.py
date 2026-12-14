import sys,unittest
from pathlib import Path
from types import SimpleNamespace as N
from contextlib import nullcontext
from unittest.mock import Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"deep_robotics"/"lynx_m20"))
from charging import M20ChargePlugin,ALLOWED,COMMANDS
def status(code):return {"PatrolDevice":{"Type":1002,"Command":6,"Items":{"BasicStatus":{"Charge":code}}}}
def ack():return {"PatrolDevice":{"Type":2,"Command":24,"Items":{}}}
class ChargingTests(unittest.TestCase):
    def nodes(self):
        return N(config={"charging":{"enabled":True,"dock_verified":True,"allow_reset":True}},
                 charging_interlock=Mock(side_effect=lambda a:nullcontext()),native=Mock())
    def test_disabled_and_no_guard(self):
        n=self.nodes();del n.charging_interlock
        self.assertEqual("error",M20ChargePlugin(n).dispatch("dock",{"confirm":True})["state"])
        n.native.request.assert_not_called()
    def test_lifecycle_no_writes(self):
        n=self.nodes();p=M20ChargePlugin(n);p.start();p.stop()
        p.dispatch("start",{});p.dispatch("stop",{})
        n.native.request.assert_not_called()
    def test_command_mapping(self):
        for a,allowed in ALLOWED.items():
            n=self.nodes();n.native.request.side_effect=[status(allowed[0]),ack()]
            r=M20ChargePlugin(n).dispatch(a,{"confirm":True})
            self.assertEqual("reply_received",r["state"])
            self.assertFalse(r["completion_confirmed"])
            n.charging_interlock.assert_called_once_with(a)
            n.native.request.assert_called_with(2,24,{"Charge":COMMANDS[a]})
    def test_ineligible_and_confirmation(self):
        n=self.nodes();n.native.request.return_value=status(2)
        p=M20ChargePlugin(n)
        self.assertEqual("error",p.dispatch("dock",{})["state"])
        n.native.request.assert_not_called()
        self.assertEqual("error",p.dispatch("dock",{"confirm":True})["state"])
        n.native.request.assert_called_once_with(1002,6)
    def test_reset_separate_and_failed_reply(self):
        n=self.nodes();p=M20ChargePlugin(n);n.config["charging"]["allow_reset"]=False
        self.assertEqual("error",p.dispatch("reset",{"confirm":True})["state"])
        n.native.request.assert_not_called()
        n.native.request.side_effect=[status(0),OSError()]
        self.assertEqual("error",p.dispatch("dock",{"confirm":True})["state"])
