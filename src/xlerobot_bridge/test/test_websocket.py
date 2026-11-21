"""Real ROS + rosbridge transport; test-only fake transport; owned process cleanup."""

import asyncio
from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

import websockets
import yaml


WORKSPACE = Path(__file__).resolve().parents[3]


async def round_trip():
    deadline = time.monotonic() + 30
    while True:
        try:
            ws = await websockets.connect("ws://127.0.0.1:19090", open_timeout=2)
            break
        except (OSError, TimeoutError):
            if time.monotonic() >= deadline:
                raise
            await asyncio.sleep(.2)
    sequence = 0
    try:
        async def call(service, args=None, *, discovery=False):
            nonlocal sequence
            sequence += 1
            identifier = str(sequence)
            await ws.send(json.dumps(dict(
                op="call_service", service=service, args=args or {}, id=identifier)))
            while True:
                message = json.loads(await asyncio.wait_for(ws.recv(), 10))
                if message.get("id") == identifier:
                    assert message["op"] == "service_response", message
                    if discovery and message.get("result") is False:
                        assert "does not exist" in str(message), message
                        return None
                    assert message.get("result") is True, message
                    return message["values"]

        async def status():
            result = await call("/xlerobot/get_status")
            assert result["success"], result
            value = json.loads(result["message"])
            assert value["runtime_mode"] == "test" and value["simulated"] is True
            assert value["feedback_age_sec"] < .5
            return value

        async def completed(request_id):
            expires = time.monotonic() + 5
            while time.monotonic() < expires:
                value = await status()
                result = value["last_result"]
                if result and result["request_id"] == request_id:
                    assert result["outcome"] not in ("failed", "cancelled"), result
                    if result["outcome"] == "completed":
                        return value
                await asyncio.sleep(.05)
            raise AssertionError(f"No completion for {request_id}")

        while True:
            services = await call("/rosapi/services")
            if "/xlerobot/move_joints" in services["services"]:
                break
            assert time.monotonic() < deadline, services
            await asyncio.sleep(.2)
        details = await call("/rosapi/service_request_details",
                             {"type": "xlerobot_interfaces/srv/MoveJoints"})
        typedef = details["typedefs"][0]
        assert typedef["fieldnames"] == [
            "session_id", "request_id", "names", "positions", "duration_sec"]
        base_details = await call("/rosapi/service_request_details",
                                  {"type": "xlerobot_interfaces/srv/MoveBase"})
        assert base_details["typedefs"][0]["fieldnames"] == [
            "session_id", "request_id", "x_m_s", "y_m_s", "yaw_rad_s", "duration_sec"]
        result = None
        while result is None:
            result = await call("/xlerobot/get_robot_spec", discovery=True)
            assert time.monotonic() < deadline, "Bridge discovery timed out"
            if result is None:
                await asyncio.sleep(.2)
        assert result["success"]
        spec = yaml.safe_load(result["message"])
        assert spec["type"] == "sim" and spec["runtime"]["simulated"]
        assert "NOT radians" in spec["prompts"]
        assert spec["runtime"]["limits"]["allow_base"]
        assert (await status())["state"] == "disabled"
        enabled = await call("/xlerobot/enable", {"data": True})
        assert enabled["success"], enabled
        session = json.loads(enabled["message"])["session_id"]
        initial = await status()
        joint_args = dict(session_id=session, request_id="web-head",
                          names=["head_motor_1"],
                          positions=[initial["joints_normalized"]["head_motor_1"] + 1.],
                          duration_sec=.5)
        result = await call("/xlerobot/move_joints", joint_args)
        assert result["accepted"] and "NOT completed" in result["message"]
        state = await completed("web-head")
        assert abs(state["joints_normalized"]["head_motor_1"] - 1.) <= 1.
        assert not (await call("/xlerobot/move_joints", joint_args))["accepted"]
        assert not (await call("/xlerobot/move_joints", {
            **joint_args, "request_id": "stale", "session_id": "expired"}))["accepted"]
        assert not (await call("/xlerobot/move_joints", {
            **joint_args, "request_id": "invalid", "positions": [99.]}))["accepted"]
        base_args = dict(session_id=session, request_id="web-base", x_m_s=.01,
                         y_m_s=0., yaw_rad_s=0., duration_sec=.5)
        assert (await call("/xlerobot/move_base", base_args))["accepted"]
        moved = False
        for _ in range(8):
            await asyncio.sleep(.03)
            if (await status())["base_velocity_si"][0] > 0:
                moved = True
                break
        assert moved, "No simulated base velocity observed"
        await completed("web-base")
        await asyncio.sleep(.1)
        assert (await status())["base_velocity_si"] == [0., 0., 0.]
        assert (await call("/xlerobot/stop"))["success"]
        stopped = await status()
        assert stopped["state"] == "disabled" and stopped["session_id"] == ""
        assert not (await call("/xlerobot/move_base", {
            **base_args, "request_id": "after-stop"}))["accepted"]
        enabled = await call("/xlerobot/enable", {"data": True})
        assert enabled["success"]
        assert json.loads(enabled["message"])["session_id"] != session
        assert not (await call("/xlerobot/move_joints", {
            **joint_args, "request_id": "old-session"}))["accepted"]
        assert (await call("/xlerobot/stop"))["success"]
    finally:
        await ws.close()


def terminate_owned(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)


def test_rosbridge_fake_transport_end_to_end():
    assert os.environ["ROS_DOMAIN_ID"] == "187"
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        probe.bind(("127.0.0.1", 19090))
    scratch = WORKSPACE / f".test-work/rosbridge-{os.getpid()}"
    scratch.mkdir()
    environment = {**os.environ, "TMPDIR": str(scratch)}
    processes = []
    with ExitStack() as stack:
        try:
            for name, command in (
                ("fake-transport", [sys.executable, "src/xlerobot_bridge/test/fake_bridge.py"]),
                ("rosbridge", ["bash", "scripts/run_rosbridge.sh", "port:=19090"]),
            ):
                output = stack.enter_context(
                    (WORKSPACE / f"log/tests/{name}-integration.log").open("w"))
                processes.append(subprocess.Popen(
                    command, cwd=WORKSPACE, env=environment,
                    stdout=output, stderr=subprocess.STDOUT, start_new_session=True))
            asyncio.run(round_trip())
            assert all(process.poll() is None for process in processes)
        finally:
            for process in reversed(processes):
                terminate_owned(process)
            assert all(process.poll() is not None for process in processes)
            for path in scratch.iterdir():
                path.unlink()
            scratch.rmdir()
