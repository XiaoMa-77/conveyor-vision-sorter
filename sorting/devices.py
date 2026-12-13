"""Python-only device adapters. Importing this module never connects hardware."""

import json
import math
import socket
from pathlib import Path
from urllib.request import Request, urlopen


class DeviceError(RuntimeError):
    pass


def jodell_hold_confirmed(feedback: dict) -> bool:
    """Check one post-lift RG-format sample. Caller must ensure freshness and stage."""
    expected = {"enabled": True, "dropped": False, "activation": 3, "fault": 0, "object_state": 2}
    return (isinstance(feedback, dict)
            and all(type(feedback.get(k)) is type(v) and feedback.get(k) == v
                    for k, v in expected.items())
            and type(feedback.get("position")) is int and 0 < feedback["position"] < 255)


class RobotHTTP:
    """Compatibility with the supplied http_robot_gripper_image.py service.

    Motion responses nest success under verification, unlike gripper responses.
    Motion is never retried: a timed out request might already be executing.
    """

    def __init__(self, base_url: str, timeout: float = 3.0):
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    def request(self, path: str, data: dict | None = None,
                *, timeout: float | None = None) -> dict:
        body = None if data is None else json.dumps(data, allow_nan=False).encode()
        req = Request(self.base_url + path, data=body,
                      headers={"Content-Type": "application/json"})
        with urlopen(req, timeout=timeout or self.timeout) as response:
            result = json.load(response)
        if result.get("success") is False:
            raise DeviceError(str(result))
        return result

    def pose(self) -> dict:
        result = self.request("/get_tcp_pose")
        if result.get("success") is not True:
            raise DeviceError("missing successful pose feedback")
        return result["pose"]

    def move(self, pose: list[float], speed: int, *, linear: bool = True,
             motion_timeout: float = 15.0) -> None:
        validate_pose(pose)
        # Supplied server uses speed % 100, so 100 would accidentally become 0.
        if type(speed) is not int or not 1 <= speed <= 99:
            raise ValueError("HTTP demo speed must be integer 1..99")
        data = {"pose": dict(zip(("x", "y", "z", "r", "p", "_y_"), pose)),
                "speed": speed, "timeout": motion_timeout}
        result = self.request("/run_line" if linear else "/run_point", data,
                              timeout=motion_timeout + 3)
        if (result.get("move_accepted") is not True
                or result.get("verification", {}).get("success") is not True):
            raise DeviceError(f"motion did not complete: {result}")

    def jaw(self, close: bool) -> None:
        result = self.request("/gripper/catch" if close else "/gripper/release", {})
        if result.get("success") is not True:
            raise DeviceError("gripper command rejected")
        # Serial acknowledgement is not physical grip confirmation.

    def require_dynamic_control(self) -> None:
        raise DeviceError("Supplied HTTP service has no servo/cancel API. "
                          "Use the Python FAIRINO adapter after controller verification.")


def validate_pose(pose: list[float]) -> None:
    if (not isinstance(pose, (list, tuple)) or len(pose) != 6
            or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                       and math.isfinite(v) for v in pose)):
        raise ValueError("pose must contain six finite mm/degree values")


class FairinoArm:
    """Adapter for the user's supplied official Python SDK (no C board build).

    Instantiate on the robot-side Linux host with its matching SDK available.
    Configure the robot-side host and the internal arm controller separately.
    Their addresses are machine-specific and belong in local configuration.
    """

    def __init__(self, controller_ip: str, *, rpc=None, period: float = 0.008):
        if period <= 0 or not math.isfinite(period):
            raise ValueError("invalid servo period")
        if rpc is None:
            from fairino import Robot
            rpc = Robot.RPC(controller_ip)
        self.rpc, self.period = rpc, period
        self.servo_active = False

    @staticmethod
    def _check(code, operation: str) -> None:
        if type(code) is not int or code != 0:
            raise DeviceError(f"{operation} failed: {code}")

    def pose(self) -> list[float]:
        result = self.rpc.GetActualTCPPose()
        if (not isinstance(result, (tuple, list)) or len(result) != 2
                or type(result[0]) is not int or result[0] != 0):
            raise DeviceError(f"GetActualTCPPose failed: {result}")
        pose = list(result[1])
        validate_pose(pose)
        return pose

    def servo_start(self) -> None:
        self._check(self.rpc.ServoMoveStart(), "ServoMoveStart")
        self.servo_active = True

    def servo(self, pose: list[float]) -> None:
        validate_pose(pose)
        if not self.servo_active:
            raise DeviceError("servo session not started")
        self._check(self.rpc.ServoCart(0, pose, [0.0] * 4, cmdT=self.period),
                    "ServoCart")

    def servo_end(self) -> None:
        self.servo_active = False
        self._check(self.rpc.ServoMoveEnd(), "ServoMoveEnd")

    def stop(self) -> None:
        self.servo_active = False
        self._check(self.rpc.StopMotion(), "StopMotion")


class ConveyorClient:
    """NDJSON client for gpio_server.py; status requests also renew the lease.

    The old demo's single-character protocol has no feedback/heartbeat. Use it
    only for its original manual demo, not for the dynamic sorting controller.
    """

    def __init__(self, host: str, port: int = 8080, timeout: float = 0.3):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        self.buffer = b""
        self.sequence = 0

    def request(self, action: str, **kwargs) -> dict:
        self.sequence += 1
        req = {"id": self.sequence, "action": action, **kwargs}
        self.sock.sendall((json.dumps(req) + "\n").encode())
        while b"\n" not in self.buffer:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise DeviceError("conveyor connection closed")
            self.buffer += chunk
            if len(self.buffer) > 65536:
                raise DeviceError("conveyor response too large")
        line, self.buffer = self.buffer.split(b"\n", 1)
        result = json.loads(line)
        if result.get("id") != self.sequence:
            raise DeviceError("conveyor response ID mismatch; reconnect without retrying motion")
        if result.get("success") is not True:
            raise DeviceError(str(result))
        return result["state"]

    def close(self) -> None:
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def load_config(path: str = "config.json") -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))
