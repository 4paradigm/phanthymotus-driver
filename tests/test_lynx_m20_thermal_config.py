import unittest
from unittest.mock import Mock

from deep_robotics.lynx_m20.thermal_config import ThermalConfig, Scene, Camera

POINT = """<ThermometryRegion><id>1</id><enabled>true</enabled><name>motor</name>
<emissivity>0.95</emissivity><distance>2</distance><type>point</type>
<Point><TempValue>26</TempValue><CalibratingCoordinates><positionX>10</positionX>
<positionY>20</positionY></CalibratingCoordinates></Point></ThermometryRegion>"""
SCENE = f"""<ThermometryScene xmlns="http://www.isapi.org/ver20/XMLSchema" version="2.0">
<id>3</id><normalizedScreenSize><normalizedScreenWidth>1000</normalizedScreenWidth>
<normalizedScreenHeight>1000</normalizedScreenHeight></normalizedScreenSize>
<ThermometryRegionList>{POINT}{POINT.replace('<id>1','<id>2')}</ThermometryRegionList>
<vendor>keep</vendor></ThermometryScene>""".encode()


class ThermalTests(unittest.TestCase):
    def setUp(self):
        self.camera = Mock(scene=3)
        self.camera.read.return_value = SCENE
        self.card = ThermalConfig(self.camera, True, Mock(), "host")
        self.params = dict(
            rule_id=1,
            emissivity=0.87,
            distance_m=8,
            enabled=False,
            shape="point",
            vertices=[[45, 67]],
            name="pump",
        )
        self.args = dict(
            self.params,
            revision=self.card.dispatch("get", {})["revision"],
            confirm=True,
        )

    def test_preview_has_no_side_effects(self):
        result = self.card.dispatch("preview", self.params)
        self.assertEqual(result["after"]["distance_m"], 8)
        self.camera.write.assert_not_called()

    def test_write_preserves_other_rules_and_verifies(self):
        self.camera.write.side_effect = lambda body: setattr(
            self.camera.read, "return_value", body
        )
        result = self.card.dispatch("apply", self.args)
        self.assertTrue(result["verified"])
        self.assertEqual(result["rules"][0]["vertices"], [[45, 67]])
        self.assertEqual(result["rules"][1]["name"], "motor")
        self.assertIn(b"keep", self.camera.read.return_value)

    def test_bad_arguments_never_write(self):
        for change in (
            dict(confirm=1),
            dict(revision="old"),
            dict(rule_id=True),
            dict(distance_m=101),
            dict(emissivity=float("nan")),
            dict(enabled=1),
            dict(vertices=[[1001, 5]]),
            dict(shape="region"),
            dict(unknown=5),
            dict(vertices=[[True, 1]]),
            dict(name="bad\x00"),
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.card.dispatch("apply", {**self.args, **change})
        self.camera.write.assert_not_called()

    def test_stale_config(self):
        self.camera.read.return_value = SCENE.replace(b"motor", b"other")
        with self.assertRaises(ValueError):
            self.card.dispatch("apply", self.args)
        self.camera.write.assert_not_called()

    def test_read_only(self):
        with self.assertRaises(ValueError):
            ThermalConfig(self.camera, False, Mock(), "host").dispatch(
                "apply", self.args
            )
        self.camera.write.assert_not_called()

    def test_device_ignoring_update_is_failure(self):
        with self.assertRaises(RuntimeError):
            self.card.dispatch("apply", self.args)
        self.camera.write.assert_called_once()

    def test_temperature_changes_do_not_invalidate_revision(self):
        self.assertEqual(
            Scene(SCENE).revision, Scene(SCENE.replace(b">26<", b">73<")).revision
        )

    def test_ambiguous_or_unsafe_xml(self):
        for xml in (
            SCENE.replace(b"<id>2", b"<id>1"),
            b"<!DOCTYPE a><a/>",
            b"<ResponseStatus/>",
        ):
            with self.assertRaises(ValueError):
                Scene(xml)

    def test_polygon_and_geometry(self):
        polygon = [[0, 0], [900, 0], [900, 900], [0, 900]]
        scene = Scene(SCENE)
        scene.change(1, shape="region", vertices=polygon)
        self.assertEqual(scene.describe(1)["vertices"], polygon)
        for invalid in (
            polygon[:2],
            polygon * 3,
            [[0, 0], [1, 1], [2, 2]],
            [polygon[i] for i in (0, 2, 1, 3)],
        ):
            with self.assertRaises(ValueError):
                scene.change(1, shape="region", vertices=invalid)

    def test_device_normalized_numbers(self):
        self.camera.write.side_effect = lambda body: setattr(
            self.camera, "read", Mock(return_value=body.replace(b"0.87<", b"0.870<"))
        )
        self.assertTrue(self.card.dispatch("apply", self.args)["verified"])

    def test_other_rule_changed_after_write(self):
        self.camera.write.side_effect = lambda body: setattr(
            self.camera.read, "return_value", body.replace(b"motor", b"other")
        )
        with self.assertRaises(RuntimeError):
            self.card.dispatch("apply", self.args)

    def test_existing_unit_and_emissivity_mode(self):
        scene = Scene(
            SCENE.replace(
                b"</type>",
                b"</type><distanceUnit>feet</distanceUnit><emissivityMode>rough</emissivityMode>",
            )
        )
        with self.assertRaises(ValueError):
            scene.change(1, distance_m=7)
        scene.change(1, emissivity=0.7)
        self.assertEqual("customsettings", scene.describe(1)["emissivity_mode"])

    def test_bundle(self):
        from common.vendor_runtime import DriverBundle

        bundle = DriverBundle([self.card])
        result = bundle.dispatch(
            "thermal_config", dict(action="preview", **self.params)
        )
        self.assertEqual(result["after"]["name"], "pump")
        self.assertEqual(
            self.card.get_tool()["topic_out"][0]["topic"], "/host/thermal_config/state"
        )
        self.assertNotIn(
            "apply",
            ThermalConfig(self.camera, False, Mock(), "host").get_tool()["inputSchema"][
                "properties"
            ]["action"]["enum"],
        )

    def test_camera_status(self):
        camera = Camera(
            dict(
                host="192.0.2.1",
                channel=2,
                scene=3,
                username="example",
                password="demo",
            )
        )
        self.assertTrue(camera.url.endswith("/channels/2/thermometry/3"))
        for code in (0, 1, 2, 4, 7):
            camera.request = Mock(
                return_value=f"<ResponseStatus><statusCode>{code}</statusCode></ResponseStatus>".encode()
            )
            if code in (0, 1):
                camera.write(SCENE)
            else:
                with self.assertRaises(ValueError):
                    camera.write(SCENE)

    def test_wrong_scene(self):
        self.camera.scene = 8
        with self.assertRaises(ValueError):
            self.card.dispatch("apply", self.args)
        self.camera.write.assert_not_called()

    def test_real_transport_contract(self):
        from unittest.mock import patch, MagicMock
        from requests.auth import HTTPDigestAuth

        cfg = dict(
            host="192.0.2.1", channel=2, scene=3, username="example", password="demo"
        )
        with patch("requests.Session") as factory:
            session = factory.return_value.__enter__.return_value
            response = MagicMock(status_code=200, headers={})
            session.request.return_value.__enter__.return_value = response
            response.raw.read.return_value = SCENE
            camera = Camera(cfg)
            self.assertEqual(camera.read(), SCENE)
            self.assertFalse(session.trust_env)
            args, kwargs = session.request.call_args
            self.assertEqual(args, ("GET", camera.url))
            self.assertIsInstance(kwargs["auth"], HTTPDigestAuth)
            self.assertIs(kwargs["verify"], True)
            self.assertFalse(kwargs["allow_redirects"])
            response.raw.read.return_value = b"x" * (256 * 1024 + 1)
            with self.assertRaises(RuntimeError):
                camera.read()
            response.status_code = 307
            with self.assertRaises(RuntimeError):
                camera.write(SCENE)
            with self.assertRaises(ValueError):
                Camera(dict(cfg, ca_file=False))

    def test_pro_registration_and_publish(self):
        import sys, json, os
        from types import SimpleNamespace
        from pathlib import Path
        from unittest.mock import patch
        import importlib.util

        root = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"
        name = "thermal_test_device"
        spec = importlib.util.spec_from_file_location(name, root / "device.py")
        m = importlib.util.module_from_spec(spec)
        with patch.object(sys, "path", [str(root), *sys.path]):
            spec.loader.exec_module(m)
        cfg = dict(
            host="192.0.2.1", channel=2, scene=3, username="example", password="demo"
        )
        for pro, flag in ((False, "1"), (True, "0"), (True, "1")):
            nodes = Mock(is_pro=pro, streams={}, config={})
            with patch.dict(
                sys.modules, {"std_msgs.msg": SimpleNamespace(String=SimpleNamespace)}
            ), patch.object(m, "M20Nodes", return_value=nodes), patch.dict(
                os.environ, {"M20_THERMAL_CONFIG": flag}
            ), patch.object(
                Path, "read_text", return_value=json.dumps(cfg)
            ) as secret:
                plugins = m.build_plugins(
                    {"battery": {"enabled": False}}, "lab", Mock()
                )
                cards = [p for p in plugins if isinstance(p, ThermalConfig)]
                if not (pro and flag == "1"):
                    secret.assert_not_called()
                    self.assertFalse(cards)
                    continue
                (card,) = cards
                self.assertFalse(card.writable)
                card.camera.read = Mock(return_value=SCENE)
                state = card.dispatch("get", {})
                pub = nodes.core.create_publisher.return_value.publish
                self.assertEqual(json.loads(pub.call_args.args[0].data), state)
                self.assertNotIn("password", str(state))

    def test_create_in_empty_scene_requires_explicit_intent(self):
        raw = (
            SCENE.split(b"<ThermometryRegionList>")[0]
            + b"<ThermometryRegionList/></ThermometryScene>"
        )
        self.camera.read.return_value = raw
        self.assertEqual(self.card.dispatch("get", {})["rules"], [])
        with self.assertRaises(ValueError):
            self.card.dispatch("preview", self.params)
        params = dict(self.params, create=True)
        preview = self.card.dispatch("preview", params)
        self.assertIsNone(preview["before"])
        self.camera.write.side_effect = lambda body: setattr(
            self.camera.read, "return_value", body
        )
        result = self.card.dispatch(
            "apply", dict(params, revision=preview["revision"], confirm=True)
        )
        self.assertEqual(result["rules"][0]["vertices"], [[45, 67]])
        self.assertIn(
            b"<reflectiveEnable>false</reflectiveEnable>", self.camera.read.return_value
        )
        with self.assertRaises(ValueError):
            self.card.dispatch("preview", params)

    def test_partial_create_rejected(self):
        with self.assertRaises(ValueError):
            self.card.dispatch("preview", dict(rule_id=3, create=True, emissivity=0.7))
        self.camera.write.assert_not_called()
