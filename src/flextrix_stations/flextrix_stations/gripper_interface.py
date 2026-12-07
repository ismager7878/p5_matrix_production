#!/usr/bin/env python3
import logging
import threading
from socket import create_connection, socket
from typing import TextIO

import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool

ESP_IP = "172.20.100.167"
PORT = 9001

GRIPPER_PINS = {
    "gripper_1": {"close": (2, 11), "open": (11, 2)},
    "gripper_2": {"close": (8, 0), "open": (0, 8)},
    "gripper_3": {"close": (6, 4), "open": (4, 6)},
}


def send_set(sock: socket, response: TextIO, pin: int, state: int) -> str:
    sock.sendall(f"SET {pin} {state}\n".encode("ascii"))
    reply = response.readline()
    if not reply:
        raise ConnectionError("ESP closed the connection before replying.")
    return reply.strip()


class GripperInterface:
    _socket: socket | None = None
    _response: TextIO | None = None
    _endpoint: tuple[str, int] | None = None
    _lock = threading.RLock()
    _startup_open_attempted = False
    _logger = logging.getLogger(__name__)

    def __init__(self, ip: str = ESP_IP, port: int = PORT) -> None:
        self.ip = ip
        self.port = port
        cls = type(self)
        with cls._lock:
            if cls._socket is not None:
                cls._ensure_connection_locked(ip, port)

            if not cls._startup_open_attempted:
                startup_successful = True
                for gripper in GRIPPER_PINS:
                    try:
                        replies = cls._send_gripper_command_locked(
                            ip, port, gripper, "open"
                        )
                    except (OSError, UnicodeError) as error:
                        cls._logger.error(
                            "Failed to open %s during initialization: %s",
                            gripper,
                            error,
                        )
                        startup_successful = False
                        continue

                    cls._logger.info(
                        "Opened %s during initialization; ESP replied: %s | %s",
                        gripper,
                        replies[0],
                        replies[1],
                    )
                cls._startup_open_attempted = startup_successful

    @staticmethod
    def _normalize_gripper(gripper: int | str) -> str:
        if isinstance(gripper, int) and not isinstance(gripper, bool):
            gripper = f"gripper_{gripper}"
        if gripper not in GRIPPER_PINS:
            raise ValueError(f"Unknown gripper: {gripper!r}")
        return gripper

    @classmethod
    def _ensure_connection_locked(cls, ip: str, port: int) -> None:
        endpoint = (ip, port)
        if cls._socket is not None:
            if cls._endpoint != endpoint:
                raise ValueError(
                    f"Shared TCP connection is already using {cls._endpoint}; "
                    f"disconnect it before using {endpoint}."
                )
            return

        sock = create_connection(endpoint, timeout=5)
        try:
            response = sock.makefile("r", encoding="ascii")
        except OSError:
            sock.close()
            raise

        cls._socket = sock
        cls._response = response
        cls._endpoint = endpoint

    @classmethod
    def _close_connection_locked(cls) -> None:
        response, sock = cls._response, cls._socket
        cls._response = None
        cls._socket = None
        cls._endpoint = None
        try:
            if response is not None:
                response.close()
        finally:
            if sock is not None:
                sock.close()

    @classmethod
    def _send_gripper_command_locked(
        cls, ip: str, port: int, gripper: str, operation: str
    ) -> tuple[str, str]:
        cls._ensure_connection_locked(ip, port)
        opposite_pin, requested_pin = GRIPPER_PINS[gripper][operation]
        assert cls._socket is not None and cls._response is not None
        try:
            return (
                send_set(cls._socket, cls._response, opposite_pin, 0),
                send_set(cls._socket, cls._response, requested_pin, 1),
            )
        except (OSError, UnicodeError):
            cls._close_connection_locked()
            raise

    def open_gripper(self, gripper: int | str) -> tuple[str, str]:
        name = self._normalize_gripper(gripper)
        cls = type(self)
        with cls._lock:
            return cls._send_gripper_command_locked(
                self.ip, self.port, name, "open"
            )

    def close_gripper(self, gripper: int | str) -> tuple[str, str]:
        name = self._normalize_gripper(gripper)
        cls = type(self)
        with cls._lock:
            return cls._send_gripper_command_locked(
                self.ip, self.port, name, "close"
            )

    @classmethod
    def disconnect(cls) -> None:
        with cls._lock:
            cls._startup_open_attempted = False
            cls._close_connection_locked()


class GripperServiceNode(Node):
    """Serve gripper commands while owning the ESP connection."""

    def __init__(self) -> None:
        """Create one SetBool service for each gripper."""
        super().__init__("gripper_interface")
        self.grippers = GripperInterface()
        self.service_list = [
            self.create_service(
                SetBool,
                f"/gripper_{gripper_id}/set",
                lambda request, response, gripper_id=gripper_id: self._set_gripper(
                    gripper_id, request, response
                ),
            )
            for gripper_id in (1, 2, 3)
        ]

    def _set_gripper(
        self,
        gripper_id: int,
        request: SetBool.Request,
        response: SetBool.Response,
    ) -> SetBool.Response:
        operation = "close" if request.data else "open"
        try:
            if request.data:
                replies = self.grippers.close_gripper(gripper_id)
            else:
                replies = self.grippers.open_gripper(gripper_id)
        except (OSError, UnicodeError, ValueError) as error:
            response.success = False
            response.message = str(error)
            self.get_logger().error(
                f"Failed to {operation} gripper {gripper_id}: {error}"
            )
            return response

        response.success = True
        response.message = (
            f"{operation} command acknowledged: "
            f"{replies[0]} | {replies[1]}"
        )
        return response

    def destroy_node(self):
        """Close the shared ESP socket before destroying the ROS node."""
        GripperInterface.disconnect()
        super().destroy_node()


def main(args=None) -> None:
    """Run the gripper service node."""
    rclpy.init(args=args)
    node = GripperServiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
