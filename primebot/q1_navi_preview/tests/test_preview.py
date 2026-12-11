import unittest

from common.vendor_runtime import DriverBundle
from primebot.q1_navi_preview.preview import (
    CARD_NAME,
    PLAN_TOPIC,
    PREVIEW_SCHEMA,
    VIEW_TOPIC,
    NavigationPreview,
)


class NavigationPreviewTest(unittest.TestCase):
    def setUp(self):
        self.preview = NavigationPreview(executor=None)
        self.bundle = DriverBundle([self.preview])
        self.addCleanup(self.bundle.stop_all)

    def call(self, action, **args):
        return self.bundle.dispatch(CARD_NAME, {"action": action, **args})

    def test_only_advertises_preview_streams(self):
        definition, = self.bundle.get_all_tools()
        self.assertEqual((definition["name"], definition["type"]), (CARD_NAME, "processor"))
        self.assertEqual([(p["topic"], p["format"]) for p in definition["topic_out"]],
                         [(PLAN_TOPIC, "data/json"), (VIEW_TOPIC, "image/jpeg")])
        self.assertNotIn("x-completion", definition["inputSchema"])
        info = self.call("info")
        self.assertTrue(info["preview_only"])
        self.assertEqual(info["topic_out"], definition["topic_out"])

    def test_refuses_chassis_interface_before_creating_ros_resources(self):
        response = self.call("start", control_interface={"mode": "twist"})
        self.assertEqual(response["state"], "error")
        self.assertEqual(self.call("info")["state"], "idle")

    def test_planned_twist_uses_preview_schema(self):
        values = [0.1, 0, 0, 0, 0, -0.2]
        plan = self.preview._command_message(values, 123.125, 123000)
        self.assertEqual(plan, {
            "schema": PREVIEW_SCHEMA, "seq": 1, "stamp_ms": 123125,
            "target": "", "planned_twist": values,
        })

    def test_shutdown_and_q1_topic_conventions(self):
        self.bundle.start_all()
        self.assertEqual(self.call("stop")["state"], "idle")
        rgb = "/primebot_q1/camera_rgb"
        self.assertEqual(self.preview._role_of(rgb), "image")
        self.assertEqual(self.preview._role_of(rgb + "/objects"), "objects")
        self.assertEqual(self.preview._role_of(rgb + "/visual_depth"), "depth_map")


if __name__ == "__main__":
    unittest.main()
