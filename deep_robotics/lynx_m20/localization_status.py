"""Raw localization telemetry, not a localization reliability decision."""
import math
from common.vendor_runtime import jsonable
from optional_stream import StreamCard

def matching_error(msg):
    values=list(msg.data)
    if not 1<=len(values)<=32:
        raise ValueError("unexpected matching error vector")
    # Vendor float32 max is a potential missing-data sentinel, not a usable error.
    raw=[float(v) if math.isfinite(float(v)) else None for v in values]
    return {"matching_error_raw":raw,
            "matching_error": [v if v is not None and abs(v)<3.4028234e38 else None for v in raw],
            "units_verified":False,"localization_reliable":None},None

def code(msg):
    return {"status_code_raw":int(msg.data),"meaning_verified":False,"localization_reliable":None},None

def vendor_status(msg):
    # Only the actual installed type is used; never fabricate its IDL.
    from common.vendor_runtime import jsonable
    return {"status_raw":jsonable(msg),"meaning_verified":False,"localization_reliable":None},None

class Localization(StreamCard):
    def __init__(self,nodes,namespace,cfg,sources,missing):
        super().__init__(nodes,namespace,"localization_status","Raw localization status and matching error; no verified quality decision",cfg,sources)
        self.missing=missing
    def info(self):
        result=super().info()
        return {**result,"unavailable_sources":list(self.missing),
                "localization_reliable":None,"semantics_verified":False}

def build(nodes,namespace,cfg):
    from std_msgs.msg import Float64MultiArray, Int32
    sources=[("matching_error","/LOCATION_STATUS/MATCHING_ERROR",Float64MultiArray,matching_error),
             ("accumulate_status","/accumulate_cloud/status_code",Int32,code)]
    missing=[]
    try:
        from drdds.msg import LocationStatus
    except ImportError:
        missing.append("/LOCATION_STATUS: message type unavailable")
    else:
        sources.append(("location_status","/LOCATION_STATUS",LocationStatus,vendor_status))
    return Localization(nodes,namespace,cfg,sources,missing)
