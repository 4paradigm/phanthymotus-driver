"""Opt-in M20 Pro thermometry scene configuration (Hikvision ISAPI)."""

from copy import deepcopy
from decimal import Decimal
import hashlib
import ipaddress
import json
import threading
from pathlib import Path
from xml.etree import ElementTree as ET

import requests
from defusedxml.ElementTree import fromstring
from requests.auth import HTTPDigestAuth

from common.vendor_runtime import action_schema, tool

LIMIT = 256 * 1024
NS = "http://www.isapi.org/ver20/XMLSchema"


def require(condition, message="invalid thermal configuration"):
    if not condition:
        raise ValueError(message)


def parse(raw):
    require(0 < len(raw) <= LIMIT, "invalid XML size")
    try:
        root = fromstring(raw, forbid_dtd=True)
    except (ValueError, ET.ParseError, LookupError):
        raise ValueError("invalid camera XML") from None
    namespace = root.tag.partition("}")[0] + "}" if "}" in root.tag else ""
    require(
        namespace in ("", "{" + NS + "}", "{http://www.hikvision.com/ver20/XMLSchema}")
    )
    for node in root.iter():
        require(
            node.tag.startswith(namespace) and "}" not in node.tag[len(namespace) :]
        )
        node.tag = node.tag[len(namespace) :]
    if namespace:
        root.set("xmlns", namespace[1:-1])
    return root


def one(node, tag):
    matches = node.findall(tag)
    require(len(matches) == 1, f"missing or duplicate {tag}")
    return matches[0]


def number(value, low, high):
    require(type(value) is int and low <= value <= high)
    return value


class Camera:
    """Only a provisioned HTTPS endpoint, never a tool-supplied address."""

    def __init__(self, config):
        host = ipaddress.IPv4Address(config["host"])
        channel = number(config["channel"], 1, 65535)
        self.scene = number(config["scene"], 1, 65535)
        self.url = (
            f"https://{host}/ISAPI/Thermal/channels/{channel}/thermometry/{self.scene}"
        )
        self.ca = config.get("ca_file", True)
        require(
            self.ca is True or (isinstance(self.ca, str) and self.ca.startswith("/"))
        )
        self.user, self.password = config["username"], config["password"]
        require(all(isinstance(v, str) and v for v in (self.user, self.password)))

    def request(self, method, data=None):
        try:
            with requests.Session() as session:
                session.trust_env = False
                with session.request(
                    method,
                    self.url,
                    data=data,
                    auth=HTTPDigestAuth(self.user, self.password),
                    headers={
                        "Content-Type": "application/xml",
                        "Accept-Encoding": "identity",
                    },
                    timeout=(3, 5),
                    verify=self.ca,
                    allow_redirects=False,
                    stream=True,
                ) as response:
                    require(
                        response.status_code == 200,
                        f"ISAPI HTTP {response.status_code}",
                    )
                    require(
                        response.headers.get("Content-Encoding", "identity")
                        == "identity"
                    )
                    body = response.raw.read(LIMIT + 1)
                    require(len(body) <= LIMIT, "ISAPI response too large")
                    return body
        except Exception as exc:
            raise RuntimeError(
                f"ISAPI {method} failed ({type(exc).__name__})"
            ) from None

    def read(self):
        return self.request("GET")

    def write(self, body):
        status = parse(self.request("PUT", body))
        require(
            status.tag == "ResponseStatus"
            and one(status, "statusCode").text in ("0", "1")
            and status.findtext("statusString", "OK").strip().upper() == "OK",
            "camera rejected configuration",
        )


def positions(node):
    return [
        [int(one(p, "positionX").text), int(one(p, "positionY").text)]
        for p in node.findall("Point/CalibratingCoordinates")
        + node.findall("Region/RegionCoordinatesList/RegionCoordinates")
    ]


def validate_vertices(points, shape, size):
    require(
        isinstance(points, list)
        and (len(points) == 1 if shape == "point" else 3 <= len(points) <= 10)
    )
    for pair in points:
        require(isinstance(pair, list) and len(pair) == 2)
        for v, limit in zip(pair, size):
            number(v, 0, limit)
    if shape == "point":
        return
    require(len(set(map(tuple, points))) == len(points), "duplicate polygon vertex")

    def side(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    edges = list(zip(points, points[1:] + points[:1]))
    for i, (a, b) in enumerate(edges):
        require(side(points[i - 1], a, b) != 0, "degenerate polygon")
        for c, d in edges[i + 1 :]:
            if b == c or d == a:
                continue
            if any(
                max(a[k], b[k]) < min(c[k], d[k]) or max(c[k], d[k]) < min(a[k], b[k])
                for k in (0, 1)
            ):
                continue
            require(
                side(a, b, c) * side(a, b, d) > 0 or side(c, d, a) * side(c, d, b) > 0,
                "crossing polygon",
            )


class Scene:
    def __init__(self, raw):
        self.root = parse(raw)
        require(self.root.tag == "ThermometryScene")
        self.id = int(one(self.root, "id").text)
        screen = one(self.root, "normalizedScreenSize")
        self.size = [
            number(int(one(screen, "normalizedScreen" + axis).text), 1, 1000)
            for axis in ("Width", "Height")
        ]
        self.rules = {}
        if self.root.find("ThermometryRegionList") is None:
            ET.SubElement(self.root, "ThermometryRegionList")
        for rule in one(self.root, "ThermometryRegionList").findall(
            "ThermometryRegion"
        ):
            key = number(int(one(rule, "id").text), 1, 40)
            require(key not in self.rules, "duplicate rule")
            self.rules[key] = rule
            for t in ("enabled", "name", "emissivity", "distance", "type"):
                one(rule, t)
            require(rule.findtext("enabled") in ("true", "false", "1", "0"))
            require(0 <= float(rule.findtext("emissivity")) <= 1)
            require(
                len(rule.findall("distanceUnit")) <= 1
                and len(rule.findall("emissivityMode")) <= 1
            )
            int(rule.findtext("distance"))
            positions(rule)
            for parent in rule.findall("Point") + rule.findall("Region"):
                for child in list(parent):
                    if child.tag in (
                        "TempValue",
                        "highestTempValue",
                        "lowestTempValue",
                        "averageTempValue",
                        "diffTempValue",
                    ):
                        parent.remove(child)

        for node in self.root.iter():
            if node.text and not node.text.strip() and node.tag != "name":
                node.text = None
            node.tail = None

    @property
    def revision(self):
        # Ignore differences in numeric formatting without ignoring changes to other rules.
        root = deepcopy(self.root)
        for rule in root.findall("ThermometryRegionList/ThermometryRegion"):
            field = one(rule, "emissivity")
            field.text = str(Decimal(field.text).normalize())
            flag = one(rule, "enabled")
            flag.text = "true" if flag.text in ("true", "1") else "false"
        xml = ET.canonicalize(ET.tostring(root, encoding="unicode"))
        return hashlib.sha256(xml.encode()).hexdigest()

    def describe(self, key):
        r = self.rules[key]
        unit = r.findtext("distanceUnit", "meter")
        return dict(
            rule_id=key,
            enabled=r.findtext("enabled") in ("1", "true"),
            name=r.findtext("name"),
            emissivity=float(r.findtext("emissivity")),
            emissivity_mode=r.findtext("emissivityMode"),
            shape=r.findtext("type"),
            vertices=positions(r),
            **{
                ("distance_m" if unit == "meter" else "distance_" + unit): int(
                    r.findtext("distance")
                )
            },
        )

    def create(self, key, fields):
        require(key not in self.rules, "rule already exists")
        require(
            set(fields)
            == {"enabled", "name", "emissivity", "distance_m", "shape", "vertices"},
            "new rule requires enabled, name, emissivity, distance_m, shape and vertices",
        )
        rule = ET.SubElement(
            one(self.root, "ThermometryRegionList"), "ThermometryRegion"
        )
        ET.SubElement(rule, "id").text = str(key)
        for tag in (
            "enabled",
            "name",
            "emissivity",
            "distance",
            "reflectiveEnable",
            "type",
        ):
            ET.SubElement(rule, tag)
        one(rule, "reflectiveEnable").text = "false"
        self.rules[key] = rule

    def change(self, rule_id, **fields):
        require(
            number(rule_id, 1, 40) in self.rules and fields,
            "select an existing rule and specify changes",
        )
        rule = self.rules[rule_id]
        if "enabled" in fields:
            require(type(fields["enabled"]) is bool)
            one(rule, "enabled").text = str(fields.pop("enabled")).lower()
        if "name" in fields:
            name = fields.pop("name")
            require(
                isinstance(name, str)
                and name.strip()
                and len(name) <= 32
                and name.isprintable()
            )
            one(rule, "name").text = name
        if "emissivity" in fields:
            value = fields.pop("emissivity")
            require(type(value) in (int, float) and 0.01 <= value <= 1)
            one(rule, "emissivity").text = str(value)
            if rule.find("emissivityMode") is not None:
                one(rule, "emissivityMode").text = "customsettings"
        if "distance_m" in fields:
            require(
                rule.findtext("distanceUnit", "meter") == "meter",
                "distance is not in metres",
            )
            one(rule, "distance").text = str(number(fields.pop("distance_m"), 0, 100))
        if "vertices" in fields or "shape" in fields:
            shape = fields.pop("shape", rule.findtext("type"))
            points = fields.pop("vertices", None)
            require(shape in ("point", "region"))
            validate_vertices(points, shape, self.size)
            tag = one(rule, "type")
            tag.text = shape
            for old in rule.findall("Point") + rule.findall("Region"):
                rule.remove(old)
            group = ET.Element("Point" if shape == "point" else "Region")
            rule.insert(list(rule).index(tag) + 1, group)
            parent = (
                group
                if shape == "point"
                else ET.SubElement(group, "RegionCoordinatesList")
            )
            for x, y in points:
                pair = ET.SubElement(
                    parent,
                    (
                        "CalibratingCoordinates"
                        if shape == "point"
                        else "RegionCoordinates"
                    ),
                )
                ET.SubElement(pair, "positionX").text = str(x)
                ET.SubElement(pair, "positionY").text = str(y)
        require(not fields, "unknown configuration field")


class ThermalConfig:
    def __init__(self, camera, writable, publish, namespace):
        self.camera = camera
        self.writable = writable is True
        self.publish = publish
        self.topic = f"/{namespace}/thermal_config/state"
        self.lock = threading.Lock()

    def get_tool(self):
        fields = {
            "create": {
                "type": "boolean",
                "description": "仅新建时为 true，须指定全部规则字段",
            },
            "rule_id": {"type": "integer", "minimum": 1, "maximum": 40},
            "enabled": {"type": "boolean"},
            "name": {"type": "string", "maxLength": 32},
            "emissivity": {"type": "number", "minimum": 0.01, "maximum": 1},
            "distance_m": {"type": "integer", "minimum": 0, "maximum": 100},
            "shape": {"type": "string", "enum": ["point", "region"]},
            "vertices": {
                "type": "array",
                "items": {
                    "type": "array",
                    "items": {"type": "integer"},
                    "minItems": 2,
                    "maxItems": 2,
                },
                "minItems": 1,
                "maxItems": 10,
            },
        }
        actions = {
            "get": ([], "读取场景规则和版本"),
            "preview": (list(fields), "指定 rule_id 和要修改的字段，预览不写入"),
        }
        if self.writable:
            fields.update(revision={"type": "string"}, confirm={"type": "boolean"})
            actions["apply"] = (
                list(fields),
                "使用预览返回的 revision、相同字段及 confirm=true 写入并核验",
            )
        return tool(
            "thermal_config",
            "actuator",
            "M20 Pro 红外测温规则及参数配置",
            action_schema(actions, fields),
            topic_out=[{"topic": self.topic, "format": "data/json"}],
        )

    def start(self):
        pass

    def stop(self):
        pass

    def read(self):
        scene = Scene(self.camera.read())
        require(scene.id == self.camera.scene, "unexpected scene id")
        return scene

    def dispatch(self, action, args):
        if action in ("start", "info", "stop"):
            return {
                "writable": self.writable,
                "state": "idle" if action == "stop" else "ready",
            }
        require(action in ("get", "preview", "apply"))
        args = dict(args)
        args.pop("_tool_name", None)
        if action == "apply":
            require(
                self.writable and args.pop("confirm", None) is True,
                "write disabled or not confirmed",
            )
        with self.lock:
            scene = self.read()
            revision = scene.revision
            if action != "get":
                if action == "apply":
                    require(
                        args.pop("revision", None) == revision,
                        "scene changed; read again",
                    )
                key = args.pop("rule_id", None)
                number(key, 1, 40)
                create = args.pop("create", False)
                require(type(create) is bool)
                if create:
                    scene.create(key, args)
                    before = None
                else:
                    require(key in scene.rules, "rule missing; use create explicitly")
                    before = scene.describe(key)
                scene.change(key, **args)
                after = scene.describe(key)
                if action == "preview":
                    return dict(before=before, after=after, revision=revision)
                require(before != after, "no change")
                body = ET.tostring(scene.root, encoding="utf-8", xml_declaration=True)
                require(len(body) <= LIMIT)
                try:
                    self.camera.write(body)
                    actual = self.read()
                    require(actual.revision == scene.revision, "readback mismatch")
                except Exception as exc:
                    raise RuntimeError(
                        "write unverified; read scene before retrying"
                    ) from exc
                scene = actual
            else:
                require(not args)
            result = dict(
                scene_id=scene.id,
                size=scene.size,
                revision=scene.revision,
                rules=[scene.describe(i) for i in scene.rules],
                verified=action == "apply",
            )
            try:
                self.publish(result)
            except Exception:
                result["publish_error"] = True
            return result


def build_thermal(nodes, namespace, secret):
    from std_msgs.msg import String

    config = json.loads(Path(secret).read_text(encoding="utf-8"))

    def publish(state):
        publisher.publish(
            String(data=json.dumps(state, ensure_ascii=False, allow_nan=False))
        )

    card = ThermalConfig(
        Camera(config), config.get("allow_write", False), publish, namespace
    )
    publisher = nodes.core.create_publisher(String, card.topic, 10)
    return card
