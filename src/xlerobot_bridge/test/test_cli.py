"""CLI safety gates run without real transports, controllers, or ROS initialization."""

import hashlib
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from xlerobot_bridge import backend, control, node
from xlerobot_bridge.model import SafetyError


PACKAGE = Path(__file__).resolve().parents[1]


@pytest.fixture
def local_config(tmp_path):
    data = yaml.safe_load((PACKAGE / "config/robot.yaml").read_text(encoding="utf-8"))
    calibration = tmp_path / f"{data['robot_id']}.json"
    calibration.write_bytes(b'{"test_only": true}\n')
    data["calibration_path"] = str(calibration)
    data["calibration_sha256"] = hashlib.sha256(calibration.read_bytes()).hexdigest()
    data["real_hardware_approved"] = False
    path = tmp_path / "robot.yaml"

    def write(approved=False):
        data["real_hardware_approved"] = approved
        path.write_text(yaml.safe_dump(data), encoding="utf-8")
        return path

    write()
    return SimpleNamespace(path=path, data=data, calibration=calibration, write=write)


@pytest.fixture
def isolated_cli(monkeypatch):
    actual_methods = []
    for cls in (backend.FeetechBackend, control.Controller):
        for method in ("__init__", "connect"):
            spy = Mock(side_effect=AssertionError(f"Real {cls.__name__}.{method} called"))
            monkeypatch.setattr(cls, method, spy)
            actual_methods.append(spy)

    constructors = {}
    for name in ("FeetechBackend", "Controller", "BridgeNode"):
        spy = Mock(side_effect=AssertionError(f"Unexpected {name} construction"))
        monkeypatch.setattr(node, name, spy)
        constructors[name] = spy
    ros = SimpleNamespace(
        init=Mock(side_effect=AssertionError("Unexpected ROS init")),
        spin=Mock(side_effect=AssertionError("Unexpected ROS spin")),
        ok=Mock(return_value=True),
        shutdown=Mock(),
    )
    monkeypatch.setattr(node, "rclpy", ros)
    monkeypatch.setattr(node, "get_package_share_directory", Mock(return_value=str(PACKAGE)))
    result = SimpleNamespace(**constructors, ros=ros, actual_methods=actual_methods)
    yield result
    for spy in actual_methods:
        spy.assert_not_called()


def assert_not_started(cli):
    for spy in (cli.FeetechBackend, cli.Controller, cli.BridgeNode, *cli.actual_methods):
        spy.assert_not_called()
    for spy in vars(cli.ros).values():
        spy.assert_not_called()


@pytest.fixture
def launch_doubles(isolated_cli):
    cli = isolated_cli
    transport = Mock(spec=["connect", "close", "enable"])
    controller = Mock(spec=["connect", "close", "enable"])
    bridge = Mock(spec=["destroy_node"])
    controller.connect.side_effect = transport.connect
    controller.close.side_effect = transport.close
    bridge.destroy_node.side_effect = controller.close
    cli.FeetechBackend.side_effect = None
    cli.FeetechBackend.return_value = transport
    cli.Controller.side_effect = None
    cli.Controller.return_value = controller

    def construct_bridge(*args, **kwargs):
        controller.connect()
        return bridge

    cli.BridgeNode.side_effect = construct_bridge
    cli.ros.init.side_effect = None
    cli.ros.spin.side_effect = None
    return SimpleNamespace(cli=cli, transport=transport, controller=controller, bridge=bridge)


@pytest.mark.parametrize("args", [
    ["--mode", "mock"],
    ["--mode=mock"],
    ["--mode", "mock", "--arm-real"],
    ["--mock-base"],
    ["--mock-base=true"],
    ["--mock-base", "false"],
    ["--mode", "readonly", "--mock-base"],
    ["--mode", "real", "--mock-base"],
    ["--mode", "real", "--arm-real", "--mock-base"],
    ["--mode", "mock", "--mock-base"],
])
def test_removed_mock_options_rejected_before_config_or_startup(
    args, monkeypatch, isolated_cli, capsys,
):
    load = Mock(side_effect=AssertionError("Config loaded before argument rejection"))
    monkeypatch.setattr(node, "load_config", load)
    with pytest.raises(SystemExit) as error:
        node.main(args)
    assert error.value.code == 2
    assert "error:" in capsys.readouterr().err
    load.assert_not_called()
    assert_not_started(isolated_cli)


def test_help_only_advertises_readonly_and_real(monkeypatch, isolated_cli, capsys):
    load = Mock(side_effect=AssertionError("Help loaded config"))
    monkeypatch.setattr(node, "load_config", load)
    with pytest.raises(SystemExit) as error:
        node.main(["--help"])
    assert error.value.code == 0
    output = capsys.readouterr()
    assert "--mode {readonly,real}" in output.out
    assert "--arm-real" in output.out
    assert "mock" not in output.out.lower()
    assert not output.err
    load.assert_not_called()
    assert_not_started(isolated_cli)


def assert_launch(doubles, config, args, mode):
    cli = doubles.cli
    writable = mode == "real"
    cli.FeetechBackend.assert_called_once_with(
        config.data["calibration_path"], config.data["port1"], config.data["port2"],
        allow_motion=writable, scope="all",
        wheel_radius=config.data["wheel_radius"], base_radius=config.data["base_radius"],
    )
    cli.Controller.assert_called_once_with(
        doubles.transport, control.Limits(**config.data["limits"]), writable=writable,
    )
    cli.BridgeNode.assert_called_once_with(
        doubles.controller, str(PACKAGE / "config/sunnyxlerobot.yaml"), mode,
    )
    cli.ros.init.assert_called_once_with(args=args)
    cli.ros.spin.assert_called_once_with(doubles.bridge)
    cli.ros.shutdown.assert_called_once_with()
    doubles.controller.connect.assert_called_once_with()
    doubles.transport.connect.assert_called_once_with()
    doubles.bridge.destroy_node.assert_called_once_with()
    doubles.controller.close.assert_called_once_with()
    doubles.transport.close.assert_called_once_with()
    doubles.controller.enable.assert_not_called()
    doubles.transport.enable.assert_not_called()


@pytest.mark.parametrize("mode_args", [[], ["--mode", "readonly"]], ids=["default", "readonly"])
@pytest.mark.parametrize("approved", [False, True])
def test_readonly_is_nonwritable_even_with_local_approval(
    mode_args, approved, local_config, launch_doubles, monkeypatch,
):
    local_config.write(approved)
    load = Mock(wraps=node.load_config)
    monkeypatch.setattr(node, "load_config", load)
    args = [*mode_args, "--config", str(local_config.path)]
    node.main(args)
    load.assert_called_once_with(str(local_config.path), "readonly", False)
    assert_launch(launch_doubles, local_config, args, "readonly")


@pytest.mark.parametrize("approved", [False, True])
@pytest.mark.parametrize("armed", [False, True])
def test_real_requires_both_approval_gates(
    approved, armed, local_config, isolated_cli, launch_doubles, monkeypatch,
):
    local_config.write(approved)
    load = Mock(wraps=node.load_config)
    monkeypatch.setattr(node, "load_config", load)
    args = ["--mode", "real", "--config", str(local_config.path)]
    if armed:
        args.append("--arm-real")
    if approved and armed:
        node.main(args)
        assert local_config.data["real_hardware_approved"] is True
        assert "--arm-real" in args
        assert_launch(launch_doubles, local_config, args, "real")
    else:
        with pytest.raises(SafetyError, match="real_hardware_approved.*--arm-real"):
            node.main(args)
        assert_not_started(isolated_cli)
        launch_doubles.transport.connect.assert_not_called()
        launch_doubles.controller.connect.assert_not_called()
    load.assert_called_once_with(str(local_config.path), "real", armed)


@pytest.mark.parametrize("mode_args", [[], ["--mode", "readonly"]], ids=["default", "readonly"])
@pytest.mark.parametrize("approved", [False, True])
def test_arm_real_rejected_outside_real_before_startup(
    mode_args, approved, local_config, isolated_cli,
):
    local_config.write(approved)
    args = [*mode_args, "--arm-real", "--config", str(local_config.path)]
    with pytest.raises(SafetyError, match="--arm-real is valid only with --mode real"):
        node.main(args)
    assert_not_started(isolated_cli)


@pytest.mark.parametrize("mode_args", [[], ["--mode", "readonly"], ["--mode", "real", "--arm-real"]])
@pytest.mark.parametrize("invalid", ["filename", "hash"])
def test_calibration_gates_reject_before_startup(
    mode_args, invalid, local_config, isolated_cli,
):
    if invalid == "filename":
        local_config.data["calibration_path"] = str(local_config.path.parent / "wrong.json")
        message = "Calibration filename"
    else:
        local_config.calibration.write_bytes(b'{"tampered": true}\n')
        message = "Calibration hash differs"
    local_config.write(approved=True)
    with pytest.raises(SafetyError, match=message):
        node.main([*mode_args, "--config", str(local_config.path)])
    assert_not_started(isolated_cli)


def test_base_approval_cannot_start_all_scope(local_config, isolated_cli):
    local_config.data["control_scope"] = "base"
    local_config.write(approved=True)
    with pytest.raises(SafetyError, match="scope"):
        node.main(["--config", str(local_config.path), "--mode", "real", "--arm-real"])
    assert_not_started(isolated_cli)


def test_base_scope_is_passed_to_transport_without_auto_enable(local_config, launch_doubles):
    local_config.data["control_scope"] = "base"
    local_config.write(approved=True)
    node.main(["--config", str(local_config.path), "--mode", "real", "--arm-real", "--scope", "base"])
    assert launch_doubles.cli.FeetechBackend.call_args.kwargs["scope"] == "base"
    assert launch_doubles.cli.FeetechBackend.call_args.kwargs["allow_motion"] is True
    launch_doubles.transport.enable.assert_not_called()
    launch_doubles.controller.enable.assert_not_called()
