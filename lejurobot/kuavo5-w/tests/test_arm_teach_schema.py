"""Check what the generic Canvas and per-action MCP clients receive."""

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT.parents[1]))

from arm_teach_schema import teach_tool


def visible_fields(schema, action):
    # Canvas renders properties in order, then hides fields outside the action.
    params = schema["x-action-params"][action]["params"]
    return [key for key in schema["properties"] if key in params]


class ArmTeachSchemaTests(unittest.TestCase):
    def test_point_form_separates_sequence_editing_from_rehearsal(self):
        schema = teach_tool("point2point_teach")["inputSchema"]
        self.assertEqual(visible_fields(schema, "record_point"), ["side", "name"])
        self.assertEqual(visible_fields(schema, "save_sequence"), ["side", "name", "point_names"])
        self.assertEqual(visible_fields(schema, "play"),
                         ["side", "confirm", "kind", "name", "speed_pct", "blend_deg"])
        self.assertEqual(schema["x-action-params"]["play"]["required"], ["side", "name", "confirm"])
        self.assertEqual(schema["x-completion"]["actions"], ["play"])

    def test_trajectory_form_separates_rate_change_from_play_and_resume(self):
        schema = teach_tool("trajectory_teach")["inputSchema"]
        self.assertEqual(visible_fields(schema, "play"),
                         ["side", "name", "timing", "rate", "speed_pct", "confirm"])
        self.assertEqual(visible_fields(schema, "pause"), [])
        self.assertEqual(visible_fields(schema, "resume"), ["confirm"])
        self.assertEqual(schema["x-action-params"]["set_rate"]["required"], ["rate", "confirm"])
        self.assertEqual(schema["properties"]["rate"]["enum"], ["0.25x", "0.5x", "1x", "1.5x", "2x"])
        self.assertEqual(schema["x-completion"]["actions"], ["play", "resume"])

    def test_rehearsal_defaults_and_cancellation_are_isolated_from_hardware(self):
        for card in ("point2point_teach", "trajectory_teach"):
            with self.subTest(card=card):
                tool = teach_tool(card)
                self.assertIs(tool["configSchema"]["properties"]["dry_run"]["default"], True)
                schema = tool["inputSchema"]
                fields = schema["properties"]
                self.assertEqual(fields["side"]["enum"], ["arms", "left", "right"])
                self.assertIs(fields["dry_run"]["enum"][0], True)
                self.assertIs(fields["confirm"]["enum"][0], False)
                self.assertEqual(schema["x-resource"], "arm_teach_preview")
                self.assertIs(schema["x-completion"]["background"], True)
                self.assertNotIn("x-hooks", schema)
                self.assertEqual(schema["x-action-params"]["stop_motion"]["params"], [])
                for action in schema["x-completion"]["actions"]:
                    self.assertIn("confirm", schema["x-action-params"][action]["required"])
