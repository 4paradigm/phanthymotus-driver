"""M20 kinematic resource derived from the vendor BSD-licensed URDF."""
from pathlib import Path
from common.vendor_runtime import tool

URDF = Path(__file__).with_name("resource") / "M20_kinematic.urdf"

class Model:
    def get_tool(self):
        return tool("model", "resource", "M20 vendor kinematic URDF; base chassis, not validated payload geometry")
    def start(self): pass
    def stop(self): pass
    def dispatch(self, action, args):
        if action in ("start", "info"):
            return {"state":"ready", "model_family":"M20", "pro_payload_verified":False,
                    "live_joint_mapping_verified":False}
        if action == "stop":
            return {"state":"idle"}
        if action == "model":
            return {"urdf":URDF.read_text(encoding="utf-8")}
        return None

def build(nodes, namespace, config):
    return Model()
