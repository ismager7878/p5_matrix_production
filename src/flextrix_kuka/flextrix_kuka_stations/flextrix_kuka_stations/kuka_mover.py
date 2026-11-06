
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

        # Predifined station moves
        folder = Path("src/flextrix_kuka/flextrix_kuka_stations/station_files")
        self.job1 = folder / "job1.json"
        self.job2 = folder / "job2.json"
        self.job3 = folder / "job3.json"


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
            ignore_new_calls_while_executing = False,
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

        self.get_logger().info("RobotMover action server ready")


    async def execute_callback(self, goal_handle):
        
        # Extra flair:
        state = self.moveit2.query_state()  # Returns MoveIt2State


        job_name = goal_handle.request.job_name

        self.get_logger().info(
            f"Received job: {job_name}"
        )

        if job_name == "bottom_cover":
            with self.job1.open("r", encoding="utf-8") as file:
                                self.data = json.load(file)
        elif job_name == "top_cover":
            with self.job2.open("r", encoding="utf-8") as file:
                                            self.data = json.load(file)
        elif job_name == "remove_phone":
            with self.job3.open("r", encoding="utf-8") as file:
                                            self.data = json.load(file)
    
        else:
            goal_handle.abort()
            
            result = ExecuteJob.Result()
            result.success = False
            result.message = f"Unknown job: {job_name}"
            return result

        success = True
        for move_name, move in moves:
            feedback = ExecuteJob.Feedback()
            feedback.current_step = f"Executing {move_name}"
            goal_handle.publish_feedback(feedback)

            move_type = move["move_type"]

            if move_type == 1:
                self.moveit2.max_acceleration = move["max_acceleration"]
                self.moveit2.max_velocity = move["max_velocity"]
                self.moveit2.move_to_configuration(move["pose"])
            
            elif move_type == 2:
                self.moveit2.max_acceleration = move["max_acceleration"]
                self.moveit2.max_velocity = move["max_velocity"]
                self.moveit2.move_to_pose(
                    position=move["position"],
                    quat_xyzw=move["quat_xyzw"],
                    cartesian=move["cartesian"],
                )
            
            else:
                success = False
                break

            success = self.moveit2.wait_until_executed()
            if not success:
                break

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
