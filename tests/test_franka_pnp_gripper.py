"""Offline tests for the Follow-only Hand adapter and its install contract."""

import re
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from test_franka_driver import DRIVER


DEPLOY = DRIVER / "deploy" / "pnp-remote"


@pytest.fixture
def hand(monkeypatch):
    monkeypatch.syspath_prepend(str(DEPLOY))
    from pnp_gripper import install_gripper_goto

    class Hand:
        def __init__(self, **fields):
            self.__dict__.update(fields)
            self.grpc_connection = Mock()
            self.grpc_connection.GetState.side_effect = AssertionError("Follow must use metadata, not GetState")

    def command(**fields):
        return SimpleNamespace(timestamp=Mock(), **fields)

    install_gripper_goto(Hand, SimpleNamespace(GripperCommand=command))
    return Hand


def test_first_frame_and_exact_hysteresis_use_fixed_rpc_parameters(hand):
    gripper = hand(metadata=SimpleNamespace(max_width=.08))
    rpc = gripper.grpc_connection
    # Widths are in metres; .052 means 35% closed, .068 means 15%.
    for width, expected_calls in ((.08, 1), (.0521, 1), (.052, 2), (.047, 2),
                                  (.0679, 2), (.068, 3), (.0681, 3), (.052, 4)):
        gripper.goto(width, speed=.03, force=50, blocking=False, epsilon_inner=.001, epsilon_outer=.002)
        assert rpc.Goto.call_count == expected_calls, (width, expected_calls)
    rpc.GetState.assert_not_called()
    for call, grasp in zip(rpc.Goto.call_args_list, (False, True, False, True)):
        command, = call.args
        assert call.kwargs == {"timeout": 2.}
        command.timestamp.GetCurrentTime.assert_called_once_with()
        assert (command.width, command.speed, command.force, command.grasp) == (
            0. if grasp else .08, .1, 30., grasp)
        assert (command.epsilon_inner, command.epsilon_outer) == ((.08, .08) if grasp else (0., 0.))


@pytest.mark.parametrize(("metadata_fields", "calibrated"), [
    pytest.param({}, .08, id="metadata-missing"),
    pytest.param({"metadata": SimpleNamespace()}, .08, id="max-width-missing"),
    *(pytest.param({"metadata": SimpleNamespace(max_width=maximum)}, expected, id=str(maximum))
      for maximum, expected in [(.076, .076), (.09, .08), (0, .08), (-.01, .08),
                                 (float("nan"), .08), (float("inf"), .08), ("invalid", .08)]),
])
def test_finite_widths_clamp_to_metadata_and_invalid_widths_do_not_send(hand, metadata_fields, calibrated):
    gripper = hand(**metadata_fields)
    rpc = gripper.grpc_connection
    for bad in (float("nan"), float("inf"), float("-inf"), None, "not a width"):
        gripper.goto(bad, .1, 30.)
    rpc.GetState.assert_not_called()
    rpc.Goto.assert_not_called()
    gripper.goto(1., .1, 30.)
    gripper.goto(-1., .1, 30.)
    rpc.GetState.assert_not_called()
    assert [(c.args[0].width, c.args[0].grasp) for c in rpc.Goto.call_args_list] == [
        (calibrated, False), (0., True)]


def test_goto_failure_does_not_latch_unsent_state(hand):
    gripper = hand(metadata=SimpleNamespace(max_width=.076))
    rpc = gripper.grpc_connection
    rpc.Goto.side_effect = [TimeoutError("hand command timeout"), "sent", "released"]
    with pytest.raises(TimeoutError, match="hand command timeout"):
        gripper.goto(.02, .1, 30.)
    assert gripper.goto(.02, .1, 30.) == "sent"
    assert gripper.goto(.02, .1, 30.) is None
    assert gripper.goto(.08, .1, 30.) == "released"
    assert [(c.args[0].width, c.args[0].grasp) for c in rpc.Goto.call_args_list] == [
        (0., True), (0., True), (.076, False)]
    rpc.GetState.assert_not_called()


def test_pnp_packaging_ships_and_compiles_replacement_without_rewriting_vendor_binary():
    from franka.fr3 import pnp_initialize

    names = {"pnp_gripper.py", "fr3_teach_hand.cpp", "fr3_teach_hand.hpp"}
    assert names <= set(pnp_initialize.FILES)
    export = (DEPLOY / "export-pnp.sh").read_text()
    install = (DEPLOY / "install-pnp.sh").read_text()
    for name in names:
        assert (DEPLOY / name).is_file()
        assert name in export
    assert all(token in install for token in ("flags.make", "link.txt", "franka_hand_client.cpp.o",
                                               '"$runtime/fr3_teach_hand"', "pnp_gripper.py"))
    snippet = re.search(r"<<'BUILD_HAND'\n(.*?)\nBUILD_HAND", install, re.S)
    assert snippet
    compile(snippet[1], "<install-pnp BUILD_HAND>", "exec")
    wrapper = (DEPLOY / "vendor-follow-env.sh").read_text()
    assert re.search(r'if \[ -x "\$runtime/fr3_teach_hand" \]; then\s+'
                     r'set -- "\$@" "gripper\.executable_cfg\.exec=\$runtime/fr3_teach_hand"\s+fi', wrapper)
    assert wrapper.count("install_gripper_goto()") == 1
    node_branch, env_branch = wrapper.split("elif", 1)
    assert "FR3_VENDOR_NODE" in node_branch and "install_gripper_goto()" in node_branch
    assert "FR3_VENDOR_RUN_ENV" in env_branch and "install_gripper_goto" not in env_branch
    snippet = re.search(r"command python3 -c '\n(.*?)\n'", node_branch, re.S)
    assert snippet
    compile(snippet[1], "<vendor Follow node wrapper>", "exec")
    compile((DEPLOY / "pnp_gripper.py").read_text(), "pnp_gripper.py", "exec")


def test_native_launcher_keeps_global_protobuf_and_single_hydra_yaml_argument():
    source = (DEPLOY / "fr3_teach_hand.cpp").read_text()
    header = (DEPLOY / "fr3_teach_hand.hpp").read_text()
    native = source + header
    assert "polymetis::" not in native and "gflags" not in native and "--robot_ip" not in native
    assert re.search(r"argc\s*(?:!=|==)\s*2", source)
    assert re.search(r"YAML::LoadFile\(argv\[1\]\)", source)
    for key in ("robot_ip", "control_ip", "control_port"):
        assert re.search(rf'\["{key}"\]\.as<std::string>\(\)', source)
    for abi in ("GripperServer::Stub", "GripperMetadata", "GripperState", "GripperCommand", "Empty",
                "InitRobotClient", "ControlUpdate", "setTimestampToNow", "set_max_width", "set_hz",
                "set_is_moving", "set_prev_command_successful"):
        assert abi in native
    assert re.search(r"\bgripper_\.grasp\(\s*width\s*,\s*speed\s*,\s*force\s*,\s*eps_inner\s*,\s*eps_outer\s*\)", source)
    assert re.search(r"\bgripper_\.move\(\s*width\s*,\s*speed\s*\)", source)
    assert re.search(r"\bcatch\s*\(\s*const franka::CommandException\s*&", source)
    assert re.search(r"\bstd::future\s*<\s*void\s*>\s+pending_\s*;", header)
    assert re.search(r"std::async\(\s*std::launch::async\s*,\s*\[this,\s*command\s*=\s*latest_command_\s*\]", source)
