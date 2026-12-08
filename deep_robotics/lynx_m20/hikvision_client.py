"""Hikvision ISAPI client with explicit host and mounted credential file.
No redirect, no disabled TLS verification, no secret in returned errors.
"""
import ipaddress,json,urllib.request,urllib.error
from pathlib import Path
from xml.etree import ElementTree as ET

def positive_id(v):
    if type(v) is not int or not 1<=v<=65535:raise ValueError("explicit positive channel/rule ID required")
    return v
class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self,*args,**kwargs):return None
class Client:
    def __init__(self,cfg):
        self.cfg=cfg
    def request(self,path,method="GET",data=None):
        host=str(ipaddress.IPv4Address(self.cfg["host"]))
        scheme=self.cfg.get("scheme","https")
        if scheme not in ("http","https"):raise ValueError("unsupported scheme")
        if scheme=="http" and self.cfg.get("allow_plain_http") is not True:raise ValueError("explicit isolated HTTP authorization required")
        secret=Path(self.cfg["credential_file"])
        if not secret.is_absolute() or secret.parent!=Path("/run/secrets"):raise ValueError("mount credential file under /run/secrets")
        auth=json.loads(secret.read_text())
        if not isinstance(auth.get("username"),str) or not isinstance(auth.get("password"),str):raise ValueError("invalid credential file")
        base=scheme+"://"+host
        mgr=urllib.request.HTTPPasswordMgrWithDefaultRealm()
        mgr.add_password(None,base,auth["username"],auth["password"])
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect(),urllib.request.HTTPDigestAuthHandler(mgr))
        req=urllib.request.Request(base+path,data=data,method=method,headers={"Content-Type":"application/xml"} if data is not None else {})
        with opener.open(req,timeout=3) as response:
            raw=response.read(1024*1024+1)
            if len(raw)>1024*1024:raise ValueError("response too large")
        return raw

def parse_xml(raw,expected):
    if b"<!DOCTYPE" in raw.upper() or b"<!ENTITY" in raw.upper():raise ValueError("DTD not supported")
    root=ET.fromstring(raw)
    if root.tag.rsplit("}",1)[-1]!=expected:raise ValueError("unexpected XML response")
    return root
def local_name(tag):return tag.rsplit("}",1)[-1]
