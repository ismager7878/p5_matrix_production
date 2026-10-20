import rclpy
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.duration import Duration

from visualization_msgs.msg import MarkerArray, Marker
from std_msgs.msg import Float32MultiArray, Header
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped, Quaternion
from flextrix_msgs.msg import XbotStatus, XbotStatusArray, PmcStatus

import time
import os

from pmclib import pmc_commands as pmc
from pmclib import pmc_types as pm
from pmclib import pmclib_trace as trace


def run_start_up_routine(ip = "") -> bool:
        # connect to PMC
        print("Connecting to Planar Motor Controller....")

        is_connected = False
        
        if ip != "":
            is_connected = pmc.connect_to_specific_pmc(ip)
        else:
            is_connected = pmc.auto_search_and_connect_to_pmc()
            
            
        if not(is_connected):
            print("Failed to connect to Planar Motor Controller")
            return False
        
        # Check XBOT Count
        # PMC is in operation state, we can proceed to check the xbot count
        xbot_ids = pmc.get_xbot_ids() # this command retrives the XBOT IDs from the PMC. The return value contains the xbot count and an array with all the XBOT IDs
        if xbot_ids.pmc_rtn != pm.PMCRTN.ALLOK:
            print(f"Failed to get xbot IDs. Error: {xbot_ids.pmc_rtn} ")

        return True

class MoverBroadcaster(Node):
    def __init__(self):
        super().__init__('mover_broadcaster')
        self.get_logger().info('Mover Broadcaster Node has been started.')
        
         
        self.declare_parameter('pmc_ip', "")
        
        if(not run_start_up_routine(self.get_parameter('pmc_ip').get_parameter_value().string_value)):
                    self.get_logger().error('Failed to run startup routine. Exiting...')
                    rclpy.shutdown()
                    return
                
        self.position_topics = {}        
        self.mover_array_publisher = self.create_publisher(MarkerArray, 'xbot_markers', 10)
        self.pmc_state_publisher = self.create_publisher(PmcStatus, 'pmc_status', 10)
        self.xbot_status_array_publisher = self.create_publisher(XbotStatusArray, 'xbot_status', 10)
        
        self.pmc_state_timer = self.create_timer(1, self.broadcast_state)
        
        self.xbot_infos = pmc.get_all_xbot_info(pm.ALLXBOTSFEEDBACKOPTION.POSITION)
        self.mover_state_timer = self.create_timer(1/50, self.broadcast_mover_state)
        
    def quaternion_from_euler(self, roll, pitch, yaw):
        import math
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return [qx, qy, qz, qw]
    
    def broadcast_mover_state(self):
    
        self.xbot_infos = pmc.get_all_xbot_info(pm.ALLXBOTSFEEDBACKOPTION.POSITION)
        
        if(self.xbot_infos.pmc_rtn != pm.PMCRTN.ALLOK):
            self.get_logger().error(f"Failed to get xbot infos. Error: {self.xbot_infos.pmc_rtn}")
            return        
        
        marker_array = []
        
        for i in range(0, len(self.xbot_infos.all_xbot_info_list)):         
            xbot_info = self.xbot_infos.all_xbot_info_list[i]
            xbot_id = xbot_info.xbot_id
            
            xbot_position = [
                xbot_info.x_pos,
                xbot_info.y_pos,
                xbot_info.z_pos,
                xbot_info.rx_pos,
                xbot_info.ry_pos,
                xbot_info.rz_pos
            ]
            
            marker = self.create_marker(xbot_id, xbot_position)
            marker_array.append(marker)
        
        marker_array_msg = MarkerArray()
        marker_array_msg.markers = marker_array
        self.mover_array_publisher.publish(marker_array_msg)    
    
    def broadcast_state(self):
        pmc_status = pmc.get_pmc_status()
        xbot_info = pmc.get_xbot_ids()
        
        if(xbot_info.pmc_rtn != pm.PMCRTN.ALLOK):
            self.get_logger().error(f"Failed to get xbot infos. Error: {xbot_info.pmc_rtn}")
            return
        
        pmc_status_msg = PmcStatus()
        header = Header()
        header.stamp = self.get_clock().now().to_msg()

        pmc_status_msg.header = header
        pmc_status_msg.status = pmc_status.value
        pmc_status_msg.xbot_count = xbot_info.xbot_count
        
        self.pmc_state_publisher.publish(pmc_status_msg)
        
        xbot_status_array_msg = XbotStatusArray()
        xbot_status_array_msg.header = header
        
        xbots = []
        for i in range(0, len(self.xbot_infos.all_xbot_info_list)): 
            x_bot_info = self.xbot_infos.all_xbot_info_list[i]
            xbot_status_msg = XbotStatus()
            
            xbot_status_msg.xbot_id = x_bot_info.xbot_id
            xbot_status_msg.status = x_bot_info.xbot_state
            
            xbot_status_msg.position.pose.position.x = x_bot_info.x_pos
            xbot_status_msg.position.pose.position.y = x_bot_info.y_pos
            xbot_status_msg.position.pose.position.z = x_bot_info.z_pos
            
            quaternion = self.quaternion_from_euler(x_bot_info.rx_pos, x_bot_info.ry_pos, x_bot_info.rz_pos)
            xbot_status_msg.position.pose.orientation = Quaternion(x=quaternion[0], y=quaternion[1], z=quaternion[2], w=quaternion[3])
            
            xbots.append(xbot_status_msg)
            
        xbot_status_array_msg.xbots = xbots
        self.get_logger().info(f"Publishing xbot status array with {len(xbots)} xbots.")
        self.xbot_status_array_publisher.publish(xbot_status_array_msg)
        
            
                
        
    def create_position_topic(self, xbot_id) -> Publisher:
        topic_name = f'xbot_{xbot_id}/position'
        if topic_name not in self.position_topics:
            self.position_topics[topic_name] = self.create_publisher(Float32MultiArray, topic_name, 10)
            self.get_logger().info(f'Created position topic: {topic_name}')
        return self.position_topics[topic_name]
    
    def create_marker(self, xbot_id, position) -> Marker:
        
        quaternion = self.quaternion_from_euler(position[3], position[4], position[5])  # Assuming no rotation for simplicity
        
        marker = Marker()
        marker.header.frame_id = "table_origin"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = f"xbot_{xbot_id}"
        marker.id = xbot_id
        marker.type = Marker.MESH_RESOURCE
        marker.pose.position.x = position[0]
        marker.pose.position.y = position[1]
        marker.pose.position.z = position[2]
        marker.pose.orientation = Quaternion(x=quaternion[0], y=quaternion[1], z=quaternion[2], w=quaternion[3])
        marker.lifetime = Duration(seconds=.5).to_msg()  # Marker will last for 1 second
        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0
        marker.color.a = 1.0  # Don't forget to set the alpha!
        marker.color.r = 0.8
        marker.color.b = 0.8
        marker.color.g = 0.8
        marker.mesh_resource = "package://flextrix_description/meshes/visual/mover.dae"  # Replace with the actual path to your mesh file
        
        return marker
    
    
        
        
        
def main(args=None):
    rclpy.init(args=args)
    mover_broadcaster = MoverBroadcaster()
    rclpy.spin(mover_broadcaster)
    mover_broadcaster.destroy_node()
    rclpy.shutdown()