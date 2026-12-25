"""Opt-in Lynx M20 Pro native PTZ preset actuator."""
import json
import ipaddress
import re
import threading
import xml.etree.ElementTree as ET
from urllib import request, error
from urllib.parse import urlsplit

from common.vendor_runtime import action_schema, tool

LIMIT = 65536


class NoRedirect(request.HTTPRedirectHandler):
    def redirect_request(self, *args):
        raise ValueError("PTZ redirect refused")


def transport(origin, channel, user, password):
    url = urlsplit(origin)
    if (url.scheme not in ("http", "https") or url.username is not None
            or url.path or url.query or url.fragment or not url.hostname
            or not user or not password or not re.fullmatch(r"[1-9][0-9]{0,2}", channel)):
        raise ValueError("Invalid PTZ endpoint or credentials")
    ip = ipaddress.IPv4Address(url.hostname)
    if not any(ip in ipaddress.ip_network(net) for net in
               ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")) or url.port == 0:
        raise ValueError("Expected private camera IPv4 address")
    base = origin + "/ISAPI/PTZCtrl/channels/" + channel + "/presets"
    auth = request.HTTPPasswordMgrWithDefaultRealm()
    auth.add_password(None, origin + "/", user, password)

    def send(method, suffix, body=None):
        opener = request.build_opener(request.ProxyHandler({}), NoRedirect(),
                                      request.HTTPDigestAuthHandler(auth))
        req = request.Request(base + suffix, data=body, method=method,
                              headers={"Content-Type": "application/xml; charset=UTF-8"})
        try:
            with opener.open(req, timeout=3) as resp:
                return resp.read(LIMIT + 1)
        except error.HTTPError as exc:
            exc.close()
            raise RuntimeError(f"PTZ HTTP {exc.code}") from None
        except OSError:
            raise RuntimeError("PTZ connection failed; check device state") from None
    return send


def parse(raw, expected):
    if len(raw) > LIMIT or b"<!" in raw or b"\0" in raw:
        raise ValueError("Unsafe or oversized PTZ XML")
    try:
        root = ET.fromstring(raw.decode("utf-8-sig"))
    except ET.ParseError:
        raise ValueError("Malformed PTZ XML") from None
    for node in root.iter():
        node.tag = node.tag.split("}")[-1]
    if root.tag != expected:
        raise ValueError("Unexpected PTZ response")
    return root


class Presets:
    def __init__(self, send, slots, edit, move):
        self.send, self.slots = send, slots
        self.edit, self.move = edit, move
        self.lock = threading.Lock()

        self.topic = None

    def attach(self, core, namespace):
        from std_msgs.msg import String
        self.topic = f"/{namespace}/state/ptz_preset"
        self.publisher = core.create_publisher(String, self.topic, 10)
        self.message = String

    def get_tool(self):
        fields = ["id", "name", "confirm"]
        return tool("ptz_preset", "actuator", "M20 Pro 云台原生预置位，按编号与名称核对", action_schema({
            "list": ([], "读取设备预置位"),
            "save": (fields, "保存当前位置到空编号，禁止覆盖"),
            "goto": (fields, "移动到已核对的预置位，回执不表示到位"),
            "delete": (fields, "删除名称与编号一致的预置位"),
        }, {"id": {"type": "integer", "minimum": 1, "maximum": 300},
            "name": {"type": "string", "minLength": 1, "maxLength": 32},
            "confirm": {"type": "boolean"}}),
            topic_out=[{"topic": self.topic, "format": "data/json"}] if self.topic else None)

    def start(self):
        pass

    def stop(self):
        pass

    def read(self):
        root = parse(self.send("GET", ""), "PTZPresetList")
        if root.get("size") not in (None, str(len(root))):
            raise ValueError("Incomplete preset list")
        result = {}
        for item in root:
            key = item.findtext("id", "")
            if (item.tag != "PTZPreset" or not re.fullmatch("[0-9]{1,5}", key)
                    or int(key) in result or len(item.findall("id")) != 1
                    or len(item.findall("presetName")) > 1):
                raise ValueError("Ambiguous preset list")
            result[int(key)] = item.findtext("presetName", "")
        return result

    def dispatch(self, action, args):
        if not self.lock.acquire(False):
            raise RuntimeError("PTZ preset busy")
        try:
            result = self.execute(action, args)
            if self.topic:
                try:
                    msg = self.message()
                    msg.data = json.dumps({"action": action, **result}, ensure_ascii=False)
                    self.publisher.publish(msg)
                except Exception:
                    # Never turn a successful device operation into a retry.
                    result["publish_error"] = True
            return result
        finally:
            self.lock.release()

    def execute(self, action, args):
        if action == "list":
            return {"presets": [{"id": k, "name": v} for k, v in sorted(self.read().items())]}
        key, name = args.get("id"), args.get("name")
        if (action not in ("save", "goto", "delete") or args.get("confirm") is not True
                or type(key) is not int or key not in self.slots
                or not isinstance(name, str) or not 1 <= len(name) <= 32
                or name.strip() != name or not name.isprintable()
                or not (self.move if action == "goto" else self.edit)):
            raise ValueError("Invalid or unauthorized preset operation")
        current = self.read()
        method, suffix, body = "PUT", f"/{key}", None
        if action == "save":
            if key in current:
                raise ValueError("Preset slot occupied")
            xml = ET.Element("PTZPreset", version="2.0", xmlns="http://www.hikvision.com/ver20/XMLSchema")
            ET.SubElement(xml, "id").text = str(key)
            ET.SubElement(xml, "presetName").text = name
            body = ET.tostring(xml, encoding="utf-8", xml_declaration=True)
        elif current.get(key) != name:
            raise ValueError("Missing preset or name mismatch")
        elif action == "goto":
            suffix += "/goto"
        else:
            method = "DELETE"
        try:
            ack = parse(self.send(method, suffix, body), "ResponseStatus")
            if len(ack.findall("statusCode")) != 1 or ack.findtext("statusCode") != "1":
                raise RuntimeError("Device did not acknowledge operation")
            if action == "goto":
                return {"id": key, "accepted": True, "arrived": None}
            after = self.read()
            if (key in after if action == "delete" else after.get(key) != name):
                raise RuntimeError("Preset readback mismatch")
        except (RuntimeError, ValueError, OSError) as exc:
            raise RuntimeError("PTZ outcome unconfirmed; inspect before retrying") from exc
        return {"id": key, "action": action, "verified": True}


def build(is_pro, env):
    if not is_pro or env.get("M20_PTZ_PRESET") != "1":
        return None

    def setting(key, default=""):
        return env.get("M20_PTZ_" + key, default)

    send = transport(setting("ORIGIN"), setting("CHANNEL", "1"), setting("USER"), setting("PASSWORD"))
    slots = {int(s) for s in setting("SLOTS").split(",") if s}
    if any(not 1 <= slot <= 300 for slot in slots):
        raise ValueError("Invalid PTZ slots")
    exclusive = setting("EXCLUSIVE") == "1"
    return Presets(send, slots, exclusive and setting("EDIT") == "1",
                   exclusive and setting("MOVE") == "1")
