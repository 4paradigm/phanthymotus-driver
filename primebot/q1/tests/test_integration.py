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
        constructors = {name: Mock(name=name, return_value=name)
                        for name in ("BatteryCard", "JointsCard", "ExpressionCard")}
        scope = dict(constructors)
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        ros = object()
        result = scope[function_name]({"ros": {"robot_domain_id": 17}}, "test_q1", ros)
        for name in result:
            constructors[name].assert_called_once_with("test_q1", ros, 17)
        return result, constructors

    def test_dashboard_keeps_one_existing_battery_and_both_new_cards(self):
        result, _ = self.build(Q1 / "main.py", "build_plugins")
        self.assertEqual(result, ["BatteryCard", "JointsCard", "ExpressionCard"])

    def test_jetson_serves_both_cards_without_local_battery(self):
        result, constructors = self.build(Q1 / "deploy/jetson_main.py", "plugins")
        self.assertEqual(result, ["JointsCard", "ExpressionCard"])
        constructors["BatteryCard"].assert_not_called()


if __name__ == "__main__":
    unittest.main()
