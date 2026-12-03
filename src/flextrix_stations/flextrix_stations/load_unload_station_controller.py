#!/usr/bin/env python3

from flextrix_msgs.msg import StationStatus
from generic_station_controller import StationControllerNode
from flextrix_msgs.msg import Station, SignalDescriptorArray, SignalDescriptor
from flextrix_msgs.action import ActivateStation
from rcl_interfaces.msg import ParameterType, ParameterValue
import rclpy
from rclpy.node import Node
import time
import json
import os

from rclpy.executors import MultiThreadedExecutor




class LoadUnloadStationController(StationControllerNode):
    def __init__(self) -> None:
        super().__init__('loading_unload_station_controller')
        
        self.execution_function = self.laser_execute_callback
        self.esp_callback_function = self.esp_read
        
        
        self.first = True
        self.calibrated = False
        self.calibration_reads = 5
        self.calibration_count = 0
        self.base_light_intensity = 0
        
        
        self.cover_detected = False
    
    
        self.servo_op_name_dict: dict[int, str] = {}
        self.tf_name_op_dict: dict[str, int] = {}
        self.generate_op_name_dicts()
        
          
        
    def generate_op_name_dicts(self) -> None:
        for i in range(0, 4):
            op_num = self.status.supported_operations[i]
            self.servo_op_name_dict[op_num] = f"servo_{i+1}"
            self.tf_name_op_dict[f"tf_{i+1}"] = op_num
            self.get_logger().info(f"Generated operation name mapping: {op_num} -> servo_{i+1}, tf_{i+1}")
        
    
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
        
        if self.calibration_count < self.calibration_reads:
            if light_intensity is not None:
                self.base_light_intensity = light_intensity if self.calibration_count == 0 else (self.base_light_intensity + light_intensity) // 2
                self.calibration_count += 1
                self.get_logger().info(f"Calibration read {self.calibration_count}/{self.calibration_reads}: Light intensity = {light_intensity}")
                self.calibrated = True
            else:
                self.get_logger().warn("Light signal not found during calibration.")
        
        if self.base_light_intensity - light_intensity > 200 and light_intensity is not None:
            self.get_logger().info(f"Light intensity drop detected: {light_intensity} (base: {self.base_light_intensity})")
            self.cover_detected = True
        else:
            self.cover_detected = False
            
        

    def laser_execute_callback(self, goal_handle):
        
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
            
        while not cover_detected:
            with self.lock_:
                cover_detected = self.cover_detected
            time.sleep(0.1)
        
        signal.value.integer_value = 0
        self.esp_pub.publish(SignalDescriptorArray(signals=[signal]))
        
        self.get_logger().info("Cover detected, continuing...")
        
        
        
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
