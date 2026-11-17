#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import String

import json
import uuid

class ESP_cmd(Node):
    def __init__(self):
        super().__init__("esp_cmd")

        self.command_publisher = self.create_publisher(
            String, "/station_esp/a401326602484881b0a2dae3b7a99bff/cmd", 10
        )
        self.ack_subscription = self.create_subscription(
            String,
            "/station_esp/a401326602484881b0a2dae3b7a99bff/ack",
            self.ack_callback,
            10,
        )

        self.declare_parameter("command", 30)
        self.command_id = uuid.uuid4().hex
        self.pending_message = self.make_wifi_message(
            command=self.get_parameter("command").value,
            command_id=self.command_id,
        )
        self.command_pending = True

        self.publish_pending_command()
        self.retry_timer = self.create_timer(1.0, self.publish_pending_command)

    def publish_pending_command(self):
        if self.command_pending:
            self.command_publisher.publish(self.pending_message)
            self.get_logger().info(
                f"Published command {self.command_id}; waiting for ESP32 acknowledgement"
            )

    def ack_callback(self, msg: String):
        try:
            acknowledgement = json.loads(msg.data)
        except json.JSONDecodeError as error:
            self.get_logger().warning(f"Received invalid ESP32 acknowledgement: {error}")
            return

        if not isinstance(acknowledgement, dict):
            self.get_logger().warning(
                "Received invalid ESP32 acknowledgement: expected an object"
            )
            return

        if acknowledgement.get("command_id") == self.command_id:
            self.command_pending = False
            self.retry_timer.cancel()
            self.get_logger().info(f"ESP32 acknowledged command {self.command_id}")

    def make_wifi_message(self, command: int, command_id: str) -> String:
        self.get_logger().info(f"{command}")
        if command == 30:
            payload = {"maintenance": False}
        elif command == 31:
            payload = {"maintenance": True}
        elif command == 32:
            payload = {"dispensing_side": "A"}
        elif command == 33:
            payload = {"dispensing_side": "B"}
        elif command == 34:
            payload = {"dispense": True}
        elif command == 35:
            payload = {"dispense": True, "dispensing_side": "A"}
        elif command == 36:
            payload = {"dispense": True, "dispensing_side": "B"}
        elif command == 39:
            payload = {"byte_array_test": [3, 2, 1]}
        elif command == 40:
            payload = {"byte_array_test": [0, 1, 2, 3]}
        elif command == 41:
            payload = {"bool_array_test": [False, True, False]}
        elif command == 42:
            payload = {"bool_array_test": [False, False, False, False]}
        elif command == 43:
            payload = {"int_array_test": [6, 7, 8]}
        elif command == 44:
            payload = {"int_array_test": [256, 257, 258, 259]}
        elif command == 45:
            payload = {"double_array_test": [69.69, 69.69]}
        elif command == 46:
            payload = {"double_array_test": [67.67, 69.42]}
        elif command == 47:
            payload = {"string_array_test": ["World", "Hello"]}
        elif command == 48:
            payload = {"string_array_test": ["Hello", "World"]}
        elif command == 50:
            payload = {"int_test": 9223372036854775805}
        else:
            raise ValueError(f"Unsupported command: {command}")

        payload["command_id"] = command_id
        return String(data=json.dumps(payload))


def main(args=None):
    rclpy.init(args=args)
    node = ESP_cmd()
    try:
        while rclpy.ok() and node.command_pending:
            rclpy.spin_once(node, timeout_sec=1.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()