
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from threading import Thread

from pymoveit2 import MoveIt2


def main(args=None):
    rclpy.init(args=args)

    node = Node("robot_mover")

    moveit2 = MoveIt2(
        node=node,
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

    # Spin ROS callbacks in a separate thread
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    executor_thread = Thread(
        target=executor.spin,
        daemon=True,
    )
    executor_thread.start()

    try:
        node.get_logger().info("Waiting for ROS callbacks...")
        node.get_logger().info("Sending motion goal...")

        moveit2.move_to_configuration([
            1.0600058821118097,
           -1.5091826958083983,
           1.7778414244842926,
           0.8293671598018872,
           0.5158660179967487,
           -0.9450801572311872
        ])

        success = moveit2.wait_until_executed()

        if success:
            node.get_logger().info("Motion executed successfully!")
        else:
            node.get_logger().error("Motion failed.")

    finally:
        executor.shutdown()
        executor_thread.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
