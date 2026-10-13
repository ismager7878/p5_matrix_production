
import json
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from threading import Thread

from pymoveit2 import MoveIt2
from flextrix_interfaces.action import ExecuteJob


class RobotMover(Node):

    def __init__(self):
        super().__init__("robot_mover")

        # Load job definitions
        job_file = Path(
            "src/flextrix_kuka/flextrix_kuka_stations/"
            "station_files/job1.json"
        )

        with job_file.open("r", encoding="utf-8") as file:
            self.data = json.load(file)

        # Initialize MoveIt2
        self.moveit2 = MoveIt2(
            node=self,
            joint_names=[
                "joint_a1",
                "joint_a2",
                "joint_a3",
                "joint_a4",
                "joint_a5",
                "joint_a6",
            ],
            base_link_name="base_link",
            end_effector_name="tool0",
            group_name="manipulator",
        )

        # Allow action callbacks to coexist with MoveIt callbacks
        self.callback_group = ReentrantCallbackGroup()

        self.action_server = ActionServer(
            self,
            ExecuteJob,
            "execute_job",
            execute_callback=self.execute_callback,
            callback_group=self.callback_group,
        )

        self.get_logger().info(
            "RobotMover action server ready"
        )

    async def execute_callback(self, goal_handle):
        job_name = goal_handle.request.job_name

        self.get_logger().info(
            f"Received job: {job_name}"
        )

        # Validate job
        if job_name not in self.data:
            goal_handle.abort()

            result = ExecuteJob.Result()
            result.success = False
            result.message = f"Unknown job: {job_name}"
            return result

        # Publish feedback
        feedback = ExecuteJob.Feedback()
        feedback.current_step = "Executing motion"
        goal_handle.publish_feedback(feedback)

        # Retrieve joint configuration from JSON
        pose = self.data[job_name]["pose"]

        self.moveit2.move_to_configuration(pose)
        success = self.moveit2.wait_until_executed()

        result = ExecuteJob.Result()
        result.success = bool(success)

        if success:
            goal_handle.succeed()
            result.message = "Motion executed successfully"
        else:
            goal_handle.abort()
            result.message = "Motion failed"

        return result


def main(args=None):
    rclpy.init(args=args)

    node = RobotMover()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
