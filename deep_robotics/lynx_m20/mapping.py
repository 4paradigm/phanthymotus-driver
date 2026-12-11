"""M20 Pro NOS mapping via the historically validated restricted helper (#173)."""
import ipaddress,re,subprocess,threading
from pathlib import PurePosixPath
from common.vendor_runtime import action_schema,tool

def map_name(value):
    if not isinstance(value,str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}",value):raise ValueError("invalid map name")
    return value
def secret_path(value):
    p=PurePosixPath(value)
    if p.parent!=PurePosixPath("/run/secrets"):raise ValueError("secret file must be mounted in /run/secrets")
    return str(p)
class Client:
    def __init__(self,cfg,runner=subprocess.run):
        self.cfg,self.run=cfg,runner
    def ssh(self,command,timeout=10,accepted=(0,)):
        host=str(ipaddress.IPv4Address(self.cfg["host"]))
        user=self.cfg.get("user")
        if not isinstance(user,str) or not re.fullmatch(r"[a-z_][a-z0-9_-]{0,31}",user):raise ValueError("invalid SSH user")
        argv=["ssh","-T","-o","BatchMode=yes","-o","IdentitiesOnly=yes","-o","StrictHostKeyChecking=yes",
            "-o","HostKeyAlgorithms=ssh-ed25519","-o","ConnectTimeout=5","-o","UserKnownHostsFile="+secret_path(self.cfg["known_hosts_file"]),
            "-i",secret_path(self.cfg["identity_file"]),user+"@"+host,command]
        r=self.run(argv,capture_output=True,text=True,timeout=timeout,check=False)
        if r.returncode not in accepted:raise RuntimeError("NOS command failed")
        return r.stdout.strip()
    def status(self):
        state=self.ssh("systemctl is-active mapping.service",accepted=(0,3,4))
        active=self.ssh("readlink -f /var/opt/robot/data/maps/active",accepted=(0,1))
        return {"mapping_service":state or "unknown","active_map":active or None}
    def list_maps(self):
        raw=self.ssh("find /var/opt/robot/data/maps -mindepth 1 -maxdepth 1 -type d -printf '%f\\n'")
        return {"maps":sorted(set(x for x in raw.splitlines() if re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,127}",x)))}
    def command(self,action,args):
        if self.cfg.get("allow_control") is not True or args.get("confirm") is not True:
            raise ValueError("control requires verified restricted helper and explicit confirmation")
        if action=="start_mapping":
            activate=args.get("activate",False)
            if type(activate) is not bool:raise ValueError("activate must be boolean")
            cmd="TERM=xterm sudo -n /usr/local/sbin/phanthy-m20-mapping start "+map_name(args.get("map_name"))+(" true" if activate else " false")
        elif action=="stop_mapping":cmd="TERM=xterm sudo -n /usr/local/sbin/phanthy-m20-mapping stop"
        else:raise ValueError("unsupported operation")
        self.ssh(cmd,timeout=60)
        return {"command_accepted":True,**self.status()}
class Mapping:
    def __init__(self,cfg,client=None):
        self.cfg=cfg;self.client=client or Client(cfg);self.lock=threading.Lock()
    def get_tool(self):
        schema=action_schema({"start":([],"Initialize card without starting mapping"),"stop":([],"Stop card lifecycle without remote action"),
            "info":([],"Read mapping service"),"status":([],"Read mapping service"),"list_maps":([],"List maps"),
            "start_mapping":(["map_name","activate","confirm"],"Start mapping via restricted helper"),
            "stop_mapping":(["confirm"],"Stop mapping via restricted helper")},
            {"map_name":{"type":"string"},"activate":{"type":"boolean","default":False},"confirm":{"type":"boolean","default":False}})
        return tool("mapping","actuator","Optional Pro NOS mapping via fixed restricted helper; no robot driving",schema)
    def start(self):pass
    def stop(self):return {"state":"idle"}
    def dispatch(self,action,args):
        if action=="stop":return self.stop()
        if self.cfg.get("enabled") is not True:return {"state":"error","error":"disabled"}
        if action=="start":return {"state":"ready"}
        with self.lock:
            try:
                if action in ("status","info"):return {"state":"ready",**self.client.status()}
                if action=="list_maps":return {"state":"ready",**self.client.list_maps()}
                if action in ("start_mapping","stop_mapping"):return {"state":"ready",**self.client.command(action,args)}
            except (OSError,subprocess.TimeoutExpired,ValueError,RuntimeError,KeyError,TypeError):
                return {"state":"error","error":"NOS operation unavailable or unauthorized; verify service status"}
        return None
def build(nodes,namespace,cfg):return Mapping(cfg)
