#!/usr/bin/env python3

#!/usr/bin/env python3

from flextrix_msgs.msg import StationStatus
from generic_station_controller import StationControllerNode
from flextrix_msgs.msg import Station, SignalDescriptorArray, SignalDescriptor
from flextrix_msgs.action import ActivateStation
from flextrix_msgs.srv import PickupCall
from rcl_interfaces.msg import ParameterType, ParameterValue
import rclpy
from rclpy.node import Node
import time
import json
from rclpy.executors import MultiThreadedExecutor
from KukaC3Driver import KukaMatrixRobot
import os




class PCBRobotStation(StationControllerNode):
    def __init__(self) -> None:
        super().__init__('pcb_robot_station_controller')
        
        self.execution_function = self.pcb_execute_callback
        
        self.robot_config = self.load_robot_config()
        
        self.robot_ip = self.robot_config.get('robot_ip', None)
        if self.robot_ip is None:
            self.get_logger().error("Robot IP not found in robot configuration.")
            return
        
        self.robot_port = self.robot_config.get('robot_port', None)
        if self.robot_port is None and isinstance(self.robot_port, int):
            self.get_logger().error("Robot port not found in robot configuration.")
            return
        
        self.robot_gripper_id = self.robot_config.get('gripper_id', None)
        if self.robot_gripper_id is None and isinstance(self.robot_gripper_id, int):
            self.get_logger().error("Robot gripper ID not found in robot configuration.")
            return
        
    def run_robot_program(self, program_number: int) -> None:
        if self.robot_ip is None or self.robot_port is None or self.robot_gripper_id is None:
            self.get_logger().error("Robot configuration is incomplete. Cannot run robot program.")
            return
        
        with KukaMatrixRobot(self.robot_ip, port=self.robot_port, gripper_id=self.robot_gripper_id) as robot:
            robot.run_program(program_number)
            self.get_logger().info(f"Robot program {program_number} executed. Status: {robot.status()}")

    def pcb_execute_callback(self, goal_handle):
        
        self.run_robot_program(4)
        
   
    
    
        
def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PCBRobotStation()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
