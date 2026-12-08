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
    return {"axes_normalized":axes,"nonzero_input":any(abs(v)>0.05 for v in axes.values()),
            "operator_active":None,"connected":None,"buttons":None,
            "takeover":None,"source_identity_verified":False,
            "semantics":"raw HANDLE_STEER observation; not operator attribution"},None

def build(nodes,namespace,cfg):
    from drdds.msg import Steer
    return StreamCard(nodes,namespace,"remote_controller","Optional raw steering input; no verified human takeover",cfg,
                      [("handle_steer","/HANDLE_STEER",Steer,convert)])
