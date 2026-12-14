"""Validate that the standalone entry point registers only its own card."""
import ast
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

DRIVER = Path(__file__).resolve().parents[1]


class StandaloneEntryContract(unittest.TestCase):
    def test_build_plugins_registers_only_loco_servo(self):
        tree = ast.parse((DRIVER / "main.py").read_text())
        function = next(node for node in tree.body
                        if isinstance(node, ast.FunctionDef) and node.name == "build_plugins")
        card = Mock(name="LocoServoCard")
        scope = {"LocoServoCard": card}
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(DRIVER / "main.py"), "exec"), scope)

        ros = object()
        result = scope["build_plugins"]({}, "primebot_q1_loco_servo", ros)

        self.assertEqual(result, [card.return_value])
        card.assert_called_once_with(ros)


if __name__ == "__main__":
    unittest.main()
