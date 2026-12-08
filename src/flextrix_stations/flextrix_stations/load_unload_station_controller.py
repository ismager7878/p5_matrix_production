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




class LoadUnloadStationController(StationControllerNode):
    def __init__(self) -> None:
        super().__init__('loading_unload_station_controller')
        
        self.execution_function = self.load_unload_execute_callback
        self.esp_callback_function = self.esp_read
        
        self.cover_detected = False
        self.base_light_intensity = 0
        self.first_light_reading = True
        
        self.waiting_for_cover_detection = False
        
        self.pickup_service = self.create_service(PickupCall, 'pickup_call', self.handle_pickup_call, callback_group=self.callback_group)
        
        self.MAX_X = 2
        self.MAX_Y = 2
        self.MAX_Z = 3
        
        self.unloaded_index = 0
        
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

        self.servo_op_name_dict: dict[int, str] = {}
        self.tf_name_op_dict: dict[str, int] = {}
        self.generate_op_name_dicts()  
        
    def generate_op_name_dicts(self) -> None:
        for i in range(0, 4):
            op_num = self.status.supported_operations[i]
            self.servo_op_name_dict[op_num] = f"servo_{i+1}"
            self.tf_name_op_dict[f"tf_{i+1}"] = op_num
            self.get_logger().info(f"Generated operation name mapping: {op_num} -> servo_{i+1}, tf_{i+1}")
        
    def handle_pickup_call(self, request, response):
        if request.pickup:
            self.get_logger().info("Pickup call received. Executing unload operation.")
            with self.lock_:
                self.unloaded_index = 0  # Reset the unloaded index for the next pickup
            response.success = True
        else:
            self.get_logger().info("Pickup call received with pickup=False. No action taken.")
            response.success = False
        return response
    
    def create_servo_signalDescriptor(self, name:str, value) -> SignalDescriptor:
        signal = SignalDescriptor()
        signal.name = name
        signal.direction = SignalDescriptor.OUTPUT
        signal.value.type = ParameterType.PARAMETER_INTEGER
        signal.value.integer_value = value
        return signal
    
    
    def esp_read(self, msg: StationStatus) -> None:
        
        light_signal = next((signal for signal in msg.signals if signal.name.startswith("light_")), None)
        
        light_intensity = light_signal.value.integer_value if light_signal else None
        
        if not self.waiting_for_cover_detection:
            return
        
        if self.first_light_reading:
            self.base_light_intensity = light_intensity
            self.first_light_reading = False
            self.get_logger().info(f"Base light intensity set to: {self.base_light_intensity}")
            return
            
        if(light_intensity == 0):
            self.get_logger().warn("Light intensity read is 0, which may indicate a sensor error.")
            return
        
        if self.base_light_intensity - light_intensity > 200 and light_intensity is not None:
            self.get_logger().info(f"Light intensity drop detected: {light_intensity} (base: {self.base_light_intensity})")
            self.cover_detected = True
        
    def run_robot_program(self, program_number: int) -> None:
        if self.robot_ip is None or self.robot_port is None or self.robot_gripper_id is None:
            self.get_logger().error("Robot configuration is incomplete. Cannot run robot program.")
            return
        
        with KukaMatrixRobot(self.robot_ip, port=self.robot_port, gripper_id=self.robot_gripper_id) as robot:
            robot.run_program(program_number)
            self.get_logger().info(f"Robot program {program_number} executed. Status: {robot.status()}")

    def load_unload_execute_callback(self, goal_handle):
        
        params = json.loads(goal_handle.request.parameters)
        
        op_num = params.get("operation_index", None)
        if op_num is None:
            self.get_logger().error("No operation_index provided in parameters.")
            goal_handle.abort()
            result = ActivateStation.Result()
            result.success = False
            result.message = "No operation_number provided in parameters."
            return result
        
        self.get_logger().info(f"Executing operation number: {op_num}")
        
        if op_num == Station.UNLOAD_PHONE:
            self.unload()
        else:
            servo_name = self.servo_op_name_dict.get(op_num, None)
            if servo_name is None:
                self.get_logger().error(f"No servo mapping found for operation number: {op_num}")
                goal_handle.abort()
                result = ActivateStation.Result()
                result.success = False
                result.message = f"No servo mapping found for operation number: {op_num}"
                return result
            
            signal = self.create_servo_signalDescriptor(servo_name, 0)
            self.esp_pub.publish(SignalDescriptorArray(signals=[signal]))
            
            time.sleep(1)
            
            signal.value.integer_value = 180
            self.esp_pub.publish(SignalDescriptorArray(signals=[signal]))
            
            cover_detected = False
            
            with self.lock_:
                self.first_light_reading = True
                self.waiting_for_cover_detection = True
                
            while not cover_detected:
                with self.lock_:
                    cover_detected = self.cover_detected
                time.sleep(0.1)
            
            with self.lock_:  
                self.waiting_for_cover_detection = False
                self.base_light_intensity = 0
                self.cover_detected = False
    
            signal.value.integer_value = 0
            self.esp_pub.publish(SignalDescriptorArray(signals=[signal]))
            
            self.get_logger().info("Cover detected, continuing...")
            
            if op_num // 10 == 1:
                self.run_robot_program(1)
            elif op_num // 10 == 2:
                self.run_robot_program(2)
        
        
    def unload(self):
        if self.unloaded_index >= self.MAX_X * self.MAX_Y * self.MAX_Z:
            self.get_logger().warn("Unload tray is full. Cannot unload more items. Wating for pickup call")
            
            waiting_for_pickup = True
           
            while waiting_for_pickup:
                with self.lock_:
                    if self.unloaded_index == 0:
                        waiting_for_pickup = False
                time.sleep(0.1)
        
        z = self.unloaded_index // (self.MAX_X * self.MAX_Y)
        y = (self.unloaded_index - z * self.MAX_X * self.MAX_Y) // self.MAX_X
        x = (self.unloaded_index - z * self.MAX_X * self.MAX_Y) % self.MAX_Y
        self.unloaded_index += 1
        self.get_logger().info(f"Unloading at position: x={x}, y={y}, z={z}")
        
        if self.robot_ip is None or self.robot_port is None or self.robot_gripper_id is None:
            self.get_logger().error("Robot configuration is incomplete. Cannot unload.")
            return
        
        with KukaMatrixRobot(self.robot_ip, port=self.robot_port, gripper_id=self.robot_gripper_id) as robot:
            robot.palletize(x, y, z)
            print(robot.status())
        
    
    
        
def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LoadUnloadStationController()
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
