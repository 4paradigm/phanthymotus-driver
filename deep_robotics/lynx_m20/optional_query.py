"""Small on-demand read-only card adapter; no network or device action at boot."""
import threading,time
from common.vendor_runtime import action_schema, tool

class QueryCard:
    PREFIX = "host_health"

    def __init__(self,name,desc,cfg,query):
        self.name,self.desc,self.cfg,self.query=name,desc,cfg,query
        self.lock=threading.RLock()
    def get_tool(self):
        return tool(self.name,"sensor",self.desc,action_schema({"start":([],"Enable query card"),"stop":([],"Stop query card"),"info":([],"Query live data"),"query":([],"Query live data")},{}))
    def start(self):pass
    def stop(self):return {"state":"idle"}
    def dispatch(self,action,args):
        if action=="stop":return self.stop()
        if action=="start":
            return {"state":"running"} if self.cfg.get("enabled") is True else {"state":"error","error":"disabled"}
        if action in ("info","query",self.name):
            if self.cfg.get("enabled") is not True:return {"state":"error","error":"disabled"}
            with self.lock:
                try:return {"state":"ready","received_at":time.time(),**self.query()}
                except (OSError,ValueError,RuntimeError,KeyError,TypeError):
                    return {"state":"error","error":"source unavailable or invalid response"}
        return None
