import rclpy
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.duration import Duration

from visualization_msgs.msg import MarkerArray, Marker
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped, Quaternion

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

        # Gain mastership
        # attempt to gain mastership of the system. Only 1 program will have mastership of the system at once
        pmc.gain_mastership()
        print("Mastership gained!")
        
        # check PMC status
        pmc_stat = pmc.get_pmc_status()
        
        # if the pmc is not in operation state, then we run the following code to bring it into the operation state
        if pmc_stat != pm.PMCSTATUS.PMC_FULLCTRL and pmc_stat != pm.PMCSTATUS.PMC_INTELLIGENTCTRL:

            # we now check the PMC state
            is_pmc_operation = False # check if PMC is in operation
            attempted_activation = False # safety counter to avoid infinite loop in while loop below

            while is_pmc_operation == False:

                # get the PMC status, then filter PMC states to see if it is in a transistion state
                pmc_stat = pmc.get_pmc_status()
                match pmc_stat:
                    # PMC is in transition states
                    case pm.PMCSTATUS.PMC_ACTIVATING | pm.PMCSTATUS.PMC_BOOTING | pm.PMCSTATUS.PMC_DEACTIVATING | pm.PMCSTATUS.PMC_ERRORHANDLING:
                        is_pmc_operation = False
                        time.sleep(1) # if the system is in a transition state, delay 1 second before reading the PMC state again

                    # PMC is in stable state but it is not in operation
                    case pm.PMCSTATUS.PMC_ERROR | pm.PMCSTATUS.PMC_INACTIVE:
                        is_pmc_operation = False
                        # if the system is not in Operation (Full Control) state, then we run the Activate XBOTs command to bring it into the operation state
                        if attempted_activation == False:
                            # activate XBOTs everywhere (in all zones) on the flyway
                            print("Activate all xbots")
                            pmc.activate_xbots()
                            attempted_activation = True # only attempt to send activate command once
                        else:
                            print("Failed to Activate XBOTs")
                            return False

                    # PMC is now in full operation
                    case pm.PMCSTATUS.PMC_FULLCTRL | pm.PMCSTATUS.PMC_INTELLIGENTCTRL:
                        is_pmc_operation = True

                    # unknown state
                    case _:
                        print("Unexpected PMC state")
                        return False

        # Check XBOT Count
        # PMC is in operation state, we can proceed to check the xbot count
        xbot_ids = pmc.get_xbot_ids() # this command retrives the XBOT IDs from the PMC. The return value contains the xbot count and an array with all the XBOT IDs
        if xbot_ids.pmc_rtn != pm.PMCRTN.ALLOK:
            print(f"Failed to get xbot IDs. Error: {xbot_ids.pmc_rtn} ")

        # Stop any existing XBOT motions
        # we will run the stop xbot motion command first, to bring any xbots that are in motion to a stop.
        # the stop motion command will also clear any remaining commands in the XBOT's motion buffer
        pmc.stop_motion(0) # sending 0 for xbot id here means all xbots will be stopped

        # check xbot states and levitate xbots
        # now we check the xbot states to see if we need to levitate them
        are_xbots_levitated = False # we need to wait until xbots are levitated
        attempted_levitation = False # safety counter to avoid infinite loop in the while loop below
        are_xbots_in_transition = False # check if xbots are in transition states

        # use the following while loop to make sure all xbots are levitated
        while are_xbots_levitated == False:
            are_xbots_levitated = True
            are_xbots_in_transition = False

            # check the status of all xbots
            for i in range(0, xbot_ids.xbot_count):
                curr_xbot_status = pmc.get_xbot_status(xbot_ids.xbot_ids_array[i])
                curr_xbot_state = curr_xbot_status.xbot_state

                match curr_xbot_state:
                    # xbots are activated but still need to be levitated
                    case pm.XBOTSTATE.XBOT_LANDED:
                        are_xbots_levitated = False

                    # transition states, wait for XBOT to leave these states
                    case pm.XBOTSTATE.XBOT_STOPPING | pm.XBOTSTATE.XBOT_DISCOVERING | pm.XBOTSTATE.XBOT_MOTION:
                        are_xbots_levitated = False
                        are_xbots_in_transition = True

                    # this particular xbot is ready to work, continue to check remaining xbots
                    case pm.XBOTSTATE.XBOT_IDLE | pm.XBOTSTATE.XBOT_STOPPED:
                        pass

                    # xbot in motion states, the stop motion command didn't work, report error
                    case pm.XBOTSTATE.XBOT_WAIT | pm.XBOTSTATE.XBOT_OBSTACLE_DETECTED | pm.XBOTSTATE.XBOT_HOLDPOSITION:
                        print(f"Error: failed to stop xbot motion. Xbot state: {curr_xbot_state}")
                        return False

                    case pm.XBOTSTATE.XBOT_DISABLED:
                        print(f"Error: Cannot levitate from this xbot state. Xbot state: {curr_xbot_state}")
                        return False

                    # unexpected xbot state, report error
                    case _:
                        print(f"Error. Unexpected XBOT state. Xbot State: {curr_xbot_state}")
                        return False

            # if none of the xbots are in transition states, and one or more of them are not levitated, then we run the levitation command
            if are_xbots_levitated == False and are_xbots_in_transition == False:

                # check if we attempted to activate already
                if attempted_levitation == False:
                    # levitate all xbots on the flyway
                    print("Levitating XBOTs...")
                    # this is the levitation control command. Sending 0 for xbot ID means all xbots, and the option is levitate
                    pmc.levitation_command(0, pm.LEVITATEOPTIONS.LEVITATE)
                    attempted_levitation = True
                else:
                    print("Attempted but failed to levitate XBOTs.")
                    return False

        # all xbots are levitated and ready to go
        print("All xbots are levitated and ready to go!")

        # all parts passed, return success
        return True

class MoverBroadcaster(Node):
    def __init__(self):
        super().__init__('mover_broadcaster')
        self.get_logger().info('Mover Broadcaster Node has been started.')
        
        self.timer = self.create_timer(1/50, self.broadcast_mover_state)
        self.position_topics = {}
        
        self.declare_parameter('pmc_ip', "")
        
        if(not run_start_up_routine(self.get_parameter('pmc_ip').get_parameter_value().string_value)):
                    self.get_logger().error('Failed to run startup routine. Exiting...')
                    rclpy.shutdown()
                    return
        
        self.mover_array_publisher = self.create_publisher(MarkerArray, 'xbot_markers', 10)
        
    def quaternion_from_euler(self, roll, pitch, yaw):
        import math
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return [qx, qy, qz, qw]
    
    def broadcast_mover_state(self):
    
        xbot_infos = pmc.get_all_xbot_info(pm.ALLXBOTSFEEDBACKOPTION.POSITION)
        
        if(xbot_infos.pmc_rtn != pm.PMCRTN.ALLOK):
            self.get_logger().error(f"Failed to get xbot infos. Error: {xbot_infos.pmc_rtn}")
            return        
        
        marker_array = []
        
        for i in range(0, len(xbot_infos.all_xbot_info_list)):         
            xbot_info = xbot_infos.all_xbot_info_list[i]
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