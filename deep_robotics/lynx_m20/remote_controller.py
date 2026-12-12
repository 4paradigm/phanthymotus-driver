"""Passive steering observation, NOT proof of human takeover."""
import math
from optional_stream import StreamCard
AXES=("x","y","z","roll","pitch","yaw")

def convert(msg):
    data=msg.data
    axes={}
    for name in AXES:
        value=float(getattr(data,name))
        if not math.isfinite(value) or abs(value)>1:
            raise ValueError("invalid normalized steering axis")
        axes[name]=value
    return {"axes_normalized":axes, **{f"axis_{name}":value for name,value in axes.items()},
            "nonzero_input":any(abs(v)>0.05 for v in axes.values()),
            "input_stream_status":"receiving", **authority_status(),
            "semantics":"raw HANDLE_STEER observation; not operator attribution"},None


def authority_status():
    # A live DDS input is not a hardware link or control-authority report.
    return {
        "operator_active": None,
        "connected": None,
        "connection_status_reason": "no_verified_controller_link_status",
        "buttons": None,
        "takeover": None,
        "takeover_status_reason": "no_verified_control_authority_status",
        "source_identity_verified": False,
    }


class RemoteControllerCard(StreamCard):
    def info(self):
        with self.lock:
            result = super().info()
            channel = result["channels"]["handle_steer"]
            sample = channel["sample"]
            if not self.running:
                status = "stopped"
            elif result["error"]:
                status = "error"
            elif channel["fresh"]:
                status = "receiving"
            elif channel["age_s"] is not None:
                status = "stale"
            else:
                status = "waiting"
            result.update({
                "input_stream_status": status,
                "last_sample_age_s": channel["age_s"],
                "nonzero_input": sample["nonzero_input"] if sample else None,
                **authority_status(),
            })
            return result


def build(nodes,namespace,cfg):
    from drdds.msg import Steer
    from std_msgs.msg import String
    topic = f"/{namespace}/lynx_m20/remote_controller"
    publisher = nodes.core.create_publisher(String, topic, 4)
    return RemoteControllerCard(nodes,namespace,"remote_controller","Optional raw steering input; no verified human takeover",cfg,
                                [("handle_steer","/HANDLE_STEER",Steer,convert)],publisher=publisher)
