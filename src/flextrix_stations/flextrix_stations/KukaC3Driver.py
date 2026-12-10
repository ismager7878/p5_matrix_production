#!/usr/bin/env python3

import time
import threading

import rclpy
from py_openshowvar import openshowvar
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool


class KukaError(Exception):
    """Raised when communication with the KUKA robot or a robot command fails."""


class KukaMatrixRobot:

    def __init__(self, ip, port, gripper_id: int, node: Node, poll=0.05):
        if gripper_id not in (1, 2, 3):
            raise ValueError("gripper_id must be 1, 2, or 3")

        self.ip = ip
        self.port = port
        self.gripper_id = gripper_id
        self.poll = poll
        self._gripper_callback_group = ReentrantCallbackGroup()
        self.node = node
        self._gripper_client = node.create_client(
            SetBool,
            f"/gripper_{gripper_id}/set",
            callback_group=self._gripper_callback_group,
        )
        if not self._gripper_client.wait_for_service(timeout_sec=5.0):
            raise KukaError(
                f"Gripper service for gripper {gripper_id} is unavailable"
            )
        self._last_gripper_close = None
        self._client = None
        self._seq = 0
        self._client = openshowvar(self.ip, self.port)
        
        while not self._client.can_connect:
            time.sleep(0.1)
        
 
    def disconnect(self):
        if self._client:
            self._client.close()
            self._client = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.disconnect()

    # ---------- raw variable access ----------
    def _read(self, name):
        raw = self._client.read(name, debug=False)
        if not raw:
            raise KukaError(f"No response reading {name}")
        return raw.decode().strip()

    def _write(self, name, value):
        if isinstance(value, bool):
            value = "TRUE" if value else "FALSE"
        resp = self._client.write(name, str(value), debug=False)
        if not resp:
            raise KukaError(f"No response writing {name}")

    def _read_bool(self, name):
        return self._read(name).upper() == "TRUE"

    def _read_int(self, name):
        return int(self._read(name))

    def _set_gripper(self, close: bool) -> None:
        self.node.get_logger().info(f"Setting gripper {self.gripper_id} to {'close' if close else 'open'}")
        request = SetBool.Request()
        request.data = close
        future = self._gripper_client.call_async(request)
        completed = threading.Event()
        future.add_done_callback(lambda _: completed.set())
        if not completed.wait(timeout=5.0):
            future.cancel()
            operation = "close" if close else "open"
            raise KukaError(
                f"Timed out waiting to {operation} gripper {self.gripper_id}"
            )

        try:
            response = future.result()
        except Exception as error:
            raise KukaError(f"Gripper service call failed: {error}") from error
        if response is None or not response.success:
            message = response.message if response is not None else "No service response"
            raise KukaError(f"Gripper command failed: {message}")

    # ---------- status ----------
    @property
    def busy(self):
        return self._read_bool("STATUS_BUSY")

    @property
    def done(self):
        return self._read_bool("STATUS_DONE")

    @property
    def error(self):
        return self._read_bool("STATUS_ERROR")

    def status(self):
        return {
            "prog_no": self._read_int("STATUS_PROG_NO"),
            "seq_no": self._read_int("STATUS_SEQ_NO"),
            "busy": self.busy,
            "done": self.done,
            "error": self.error,
        }
        
    def palletize(self, x, y, z):
        
        self._write("PALLET_ROW", x)
        self._write("PALLET_COL", y)
        self._write("PALLET_LAYER", z)
        
        self.run_program(3)
    # ---------- commands ----------
    def start_program(self, prog_no, ack_timeout=5.0):
        """Request a program and wait until the robot has latched it.
        Returns the sequence number used."""
        
        tries = 0
        max_tries = 5
        
        while self._read_bool("CMD_START") or self._read_bool("STATUS_BUSY"):
            
            cmd_start = self._read_bool("CMD_START")
            status_busy = self._read_bool("STATUS_BUSY")
            if tries >= max_tries:
                raise KukaError(f"Robot not idle after multiple attempts (CMD_START: {cmd_start}, STATUS_BUSY: {status_busy})")
            time.sleep(0.2)
            tries += 1

        self._seq = self._seq % 32000 + 1  # never 0, so it differs from the reset value
        seq = self._seq
        
        self.node.get_logger().info(f"Starting program {prog_no} with sequence {seq}")

        self._write("CMD_PROG_NO", prog_no)
        self._write("CMD_SEQ_NO", seq)
        self._write("CMD_START", True)
    
        t0 = time.monotonic()
        
        while self._read_int("CMD_SEQ_NO") != seq:
            if time.monotonic() - t0 > ack_timeout:
                self._write("CMD_START", False)
                raise KukaError(f"No acknowledge from robot (is Cell running in EXT?): Requested sequence: {seq}")
            time.sleep(self.poll)
            
        while not self._read_bool("STATUS_BUSY"):
            time.sleep(self.poll)
        
        return seq
    


    def wait_done(self, timeout=1000.0):
        """Wait for the running program to finish. Returns True on success."""
        t0 = time.monotonic()
        while self.busy:
            if time.monotonic() - t0 > timeout:
                raise KukaError("Timeout waiting for program to finish")
            close_requested = self._read_bool("STATUS_GRIPPER_CLOSE")
            if close_requested != self._last_gripper_close:
                self._set_gripper(close_requested)
                self._last_gripper_close = close_requested
            time.sleep(self.poll)
        if self.error:
            self.node.get_logger().error("ERROR_STATUS variable: TRUE")
            return False
        self.node.get_logger().info(f"Returning done status: {self.done}")
        return True

    def release(self):
        """Drop CMD_START so the robot can accept the next request."""
        self._write("CMD_START", False)

    def run_program(self, prog_no, timeout=1000.0):
        """Blocking: start, wait for completion, release the handshake.
        Raises KukaError on invalid program number or timeout."""
        self.start_program(prog_no)
        try:
            ok = self.wait_done(timeout)
        finally:
            self.release()
        if not ok:
            raise KukaError(f"Program {prog_no} reported error")


if __name__ == "__main__":
    rclpy.init()
    node = Node("kuka_c3_driver_test")
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        with KukaMatrixRobot(
            "172.20.100.14", port=7001, gripper_id=3, node=node
        ) as robot:
            robot.run_program(1)
            print(robot.status())
    finally:
        executor.shutdown()
        spin_thread.join()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()