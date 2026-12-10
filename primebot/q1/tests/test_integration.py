"""Validate entry composition without starting ROS or robot workers."""
import ast
import unittest
from pathlib import Path
from unittest.mock import Mock

Q1 = Path(__file__).resolve().parents[1]


class IntegratedEntryContract(unittest.TestCase):
    def build(self, path, function_name):
        tree = ast.parse(path.read_text())
        function = next(n for n in tree.body
                        if isinstance(n, ast.FunctionDef) and n.name == function_name)
        names = ("BatteryCard", "JointsCard", "ExpressionCard", "MicCard",
                 "PresetPosturesCard", "VendorLink")
        scope = {name: Mock(name=name, return_value=name) for name in names}
        scope['MicCard'].from_ros = Mock(return_value='MicCard')
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}}, "test_q1", ros)
        return result, scope

    def test_dashboard_registers_upstream_cards_and_the_new_pair(self):
        result, _ = self.build(Q1 / "main.py", "build_plugins")
        self.assertEqual(result, ["BatteryCard", "PresetPosturesCard", "MicCard",
                                  "JointsCard", "ExpressionCard"])

    def test_jetson_serves_both_new_cards_without_robot_bundle(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        self.assertEqual(result, ["JointsCard", "ExpressionCard"])
        constructors["BatteryCard"].assert_not_called()
        constructors["JointsCard"].assert_called_once_with("test_q1", constructors["JointsCard"].call_args[0][1], 17)


if __name__ == "__main__":
    unittest.main()
