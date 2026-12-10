#!/usr/bin/env python3

from webbrowser import get


import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, Timer
from rclpy.node import Node
from rclpy.action.server import ServerGoalHandle
#Import quterantion 
from geometry_msgs.msg import Quaternion
from flextrix_msgs.msg import Order, Station, Phone, XbotStatusArray, XbotStatus

from flextrix_msgs.action import ActivateStation, NewOrder

from pmclib import pmc_commands as pmc
from pmclib import pmc_types as pm

import xml.etree.ElementTree as ET
import numpy as np


import copy
import datetime
import time
import json
import threading
import uuid

from flextrix_pmc.production_tracker import ProductionTracker

# Max acceleration for the xbot linear and rotary motion commands. The PMC uses the same value for speeding up and for
# slowing down, there is no separate deceleration. Autodrive moves use the PMC's own settings and are not affected.
LINEAR_MAX_ACCELERATION = 10.0  # m/s^2, was 100. Also used by the autodrive
ROTARY_MAX_ACCELERATION = 20.0  # rad/s^2, was 100
AUTODRIVE_MAX_SPEED = 1.0  # m/s. Before, the autodrive used the PMC's own speed


def autodrive(xbot_ids: list[int], targets_x: list[float], targets_y: list[float]) -> None:
    """MOVEALL autodrive at AUTODRIVE_MAX_SPEED and LINEAR_MAX_ACCELERATION. Raises pm.PmcError if the PMC rejects it.

    pmclib's wrapper has the parameter names shifted by two, so the arguments are passed by position in the order of the
    .NET method: AutoDrivingMotionSIWithSpeed(xbotCount, mode, maxSpeed, maxAccel, xbotIDs, targetsX, targetsY).
    """
    pmc.auto_driving_motion_si_with_speed(
        len(xbot_ids), pm.ASYNCOPTIONS.MOVEALL, float(AUTODRIVE_MAX_SPEED), float(LINEAR_MAX_ACCELERATION),
        [int(i) for i in xbot_ids], [float(x) for x in targets_x], [float(y) for y in targets_y])

def run_start_up_routine(table_config_path: str, withMasterShip = True) -> bool:
        # connect to PMC
        print("Connecting to Planar Motor Controller....")

        is_connected = pmc.auto_search_and_connect_to_pmc() # this will automatically search and connect to the PMC
        #is_connected = pmc.connect_to_specific_pmc("192.168.100.230") # this will connect to a PMC at the specified IP address

        if not(is_connected):
            print("Failed to connect to Planar Motor Controller")
            return False

        # Gain mastership
        # attempt to gain mastership of the system. Only 1 program will have mastership of the system at once
        if withMasterShip:
            print("Gaining Mastership of the system...")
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
   
        for i in range(0, 100):
            zone_id = 100 - i
            status = pmc.get_zone_status(zone_id)
            if(status.pmc_rtn != pm.PMCRTN.ALLOK):
                continue
            
            if(status.zone_state == pm.ZONESTATE.ACTIVATED_FENCED):
                pmc.zone_fence_control(zone_id, pm.FENCEOPERATION.REMOVE_FENCE)
        
        print("All fences removed")

        # Rotating needs a whole flyway of room, so every xbot first gets a flyway centre of its own
        if not centre_and_rotate_xbots(table_config_path):
            print("Failed to centre and rotate the xbots")
            return False

        # all parts passed, return success
        return True


def read_flyway_centres(table_config_path: str) -> list[list[float]]:
    """Centre [x, y] in metres of every flyway in the PMC table config. Flyways are 0.240 m with 0-based row/col."""
    # The PMC writes the config with a trailing NUL terminator; strip it.
    with open(table_config_path, 'rb') as f:
        root = ET.fromstring(f.read().replace(b'\x00', b''))
    layout_el = root.find('./flw/layout')
    if layout_el is None:
        print("Could not find layout element")
        return []

    row_els = layout_el.findall('./mapping/row/value')
    col_els = layout_el.findall('./mapping/col/value')

    flyways = []
    for col_el, row_el in zip(col_els, row_els):
        if isinstance(col_el.text, str) and isinstance(row_el.text, str):
            flyways.append([int(col_el.text) * 0.24 + 0.12, int(row_el.text) * 0.24 + 0.12])
    return flyways


def centre_and_rotate_xbots(table_config_path: str, rotation_deg: float = 0.0, timeout: float = 60.0) -> bool:
    """Move every xbot to the centre of its own flyway, then rotate them all to rotation_deg.

    Each xbot gets the free flyway nearest to it (closest pairs first), so they travel as little as possible. Waits on
    positions and angles, not just IDLE, because xbots still report IDLE for a moment right after a command is sent.
    """
    flyways = read_flyway_centres(table_config_path)
    xbots = pmc.get_all_xbot_info(pm.ALLXBOTSFEEDBACKOPTION.POSITION).all_xbot_info_list
    if len(xbots) == 0:
        return True
    if len(xbots) > len(flyways):
        print(f"Cannot centre {len(xbots)} xbots on {len(flyways)} flyways")
        return False
    if len(xbots) > 10:
        print(f"Cannot centre {len(xbots)} xbots in one autodrive command (max 10)")
        return False

    # Closest xbot/flyway pairs first, each xbot and flyway used once
    pairs = sorted(
        (np.hypot(xbot.x_pos - flyway[0], xbot.y_pos - flyway[1]), xbot.xbot_id, i)
        for xbot in xbots for i, flyway in enumerate(flyways)
    )
    targets: dict[int, list[float]] = {}
    used_flyways = set()
    for _, xbot_id, i in pairs:
        if xbot_id in targets or i in used_flyways:
            continue
        targets[xbot_id] = flyways[i]
        used_flyways.add(i)

    print("Moving every xbot to the centre of its own flyway...")
    for xbot_id, target in targets.items():
        print(f"  XBOT {xbot_id}: ({target[0]:.3f}, {target[1]:.3f})")
    xbot_ids = list(targets)
    try:
        autodrive(xbot_ids, [t[0] for t in targets.values()], [t[1] for t in targets.values()])
    except Exception as e:
        print(f"Autodrive to the flyway centres failed: {e}")
        return False

    def centred(xbot) -> bool:
        target = targets[xbot.xbot_id]
        return abs(xbot.x_pos - target[0]) < 0.002 and abs(xbot.y_pos - target[1]) < 0.002

    if not wait_for_xbots(centred, timeout):
        print("Timed out waiting for the xbots to reach their flyway centres")
        return False

    print(f"Rotating every xbot to {rotation_deg:.1f} degrees...")
    for xbot_id in xbot_ids:
        pmc.rotary_motion_p2p(2, xbot_id, pm.ROTATIONMODE.NO_ANGLE_WRAP, float(np.radians(rotation_deg)), 50, ROTARY_MAX_ACCELERATION, pm.POSITIONMODE.ABSOLUTE)

    def rotated(xbot) -> bool:
        difference = (np.degrees(xbot.rz_pos) - rotation_deg + 180) % 360 - 180
        return abs(difference) < 0.1

    if not wait_for_xbots(rotated, timeout):
        print("Timed out waiting for the xbots to rotate")
        return False

    print("All xbots are centred on their flyways and rotated")
    return True


def wait_for_xbots(condition, timeout: float) -> bool:
    """Poll until every xbot is idle and condition(xbot_info) holds for all of them, or the timeout runs out."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        xbots = pmc.get_all_xbot_info(pm.ALLXBOTSFEEDBACKOPTION.POSITION).all_xbot_info_list
        if all(x.xbot_state == pm.XBOTSTATE.XBOT_IDLE and condition(x) for x in xbots):
            return True
        time.sleep(0.1)
    return False


class StationType:
    """Represents a station in the system."""
    
    def __init__(self, station_id: str, status: int, position: list[float], rotation: int, supported_operations: list[int], cycle_time: float, capacity: dict[int, int] | None = None):
        self.station_id = station_id
        self.status = status
        self.position = position
        self.rotation = rotation
        self.supported_operations = supported_operations
        self.cycle_time = cycle_time
        self.xbot_id: int | None = None  # Will be set when a transfer is assigned to this station
        self.capacity = capacity or {}  # process type -> remaining stock, -1 or no entry means unlimited

class ProcessType:
    """Represents a process in the system."""
    
    def __init__(self, index: int, name: str, precededBy: list[int]):
        self.index = index
        self.name = name
        self.precededBy = precededBy
        
        self.id = ""  # Will be set when the process is assigned to a phone
        self.parameters = {}
        self.done = False  # Will be set to True when the process is completed
        
# Phone colour (as sent by the GUI) -> cover process type
BACK_COVER_TYPES = {
    'black': Station.MOUNT_BACK_BLACK,
    'white': Station.MOUNT_BACK_WHITE,
    'blue': Station.MOUNT_BACK_BLUE,
    'red': Station.MOUNT_BACK_RED,
    'green': Station.MOUNT_BACK_GREEN,
    'yellow': Station.MOUNT_BACK_YELLOW,
}
FRONT_COVER_TYPES = {
    'black': Station.MOUNT_FRONT_BLACK,
    'white': Station.MOUNT_FRONT_WHITE,
    'blue': Station.MOUNT_FRONT_BLUE,
    'red': Station.MOUNT_FRONT_RED,
    'green': Station.MOUNT_FRONT_GREEN,
    'yellow': Station.MOUNT_FRONT_YELLOW,
}

class PhoneType():

    def __init__(self, phone: Phone, all_processes: list[ProcessType]):
        self.serial_nr = phone.serial_nr
        self.variant_identifier = phone.variant_identifier
        
        self.bottom_color = phone.bottom_color
        self.top_color = phone.top_color
        
        self.holes = phone.holes
        self.fuses = phone.fuses
        
        self.processes = []
        self.generate_processes(all_processes)
                
    def generate_processes(self, all_processes: list[ProcessType]) -> None:
        """Generate the sequence of processes for this phone based on its variant and features."""
        
        processes: list[ProcessType] = []

        # Every phone (and every hole/fuse) needs its own copy, the templates in all_processes are shared
        def new_process(index: int) -> ProcessType:
            return copy.deepcopy(next(p for p in all_processes if p.index == index))

        if self.bottom_color not in BACK_COVER_TYPES or self.top_color not in FRONT_COVER_TYPES:
            raise ValueError(f"Phone {self.serial_nr} has an unknown colour (bottom '{self.bottom_color}', top '{self.top_color}'), "
                             f"known colours: {', '.join(BACK_COVER_TYPES)}")

        bottom_cover_process = new_process(BACK_COVER_TYPES[self.bottom_color])
        bottom_cover_process.parameters['color'] = self.bottom_color
        bottom_cover_process.id = f"{self.serial_nr}_bottom_cover"
        processes.append(bottom_cover_process)

        top_cover_process = new_process(FRONT_COVER_TYPES[self.top_color])
        top_cover_process.parameters['color'] = self.top_color
        top_cover_process.id = f"{self.serial_nr}_top_cover"
        processes.append(top_cover_process)

        for hole in self.holes:
            new_drill_process = new_process(Station.DRILL_HOLE)
            new_drill_process.parameters['pos'] = hole
            new_drill_process.id = f"{self.serial_nr}_drill_{hole}"
            processes.append(new_drill_process)

        for fuse in self.fuses:
            new_fuse_process = new_process(Station.MOUNT_FUSE)
            new_fuse_process.id = f"{self.serial_nr}_fuse_{fuse}"
            new_fuse_process.parameters['pos'] = fuse
            processes.append(new_fuse_process)

        pcb_process = new_process(Station.MOUNT_PCB)
        pcb_process.id = f"{self.serial_nr}_pcb"
        processes.append(pcb_process)

        inspection_process = new_process(Station.INSPECTION)
        inspection_process.id = f"{self.serial_nr}_inspection"
        processes.append(inspection_process)

        unload_phone_process = new_process(Station.UNLOAD_PHONE)
        unload_phone_process.id = f"{self.serial_nr}_unload"
        processes.append(unload_phone_process)

        # Processes this phone skips (no holes / no fuses) would otherwise block everything after them
        required = {p.index for p in processes}
        for process in processes:
            process.precededBy = self.resolve_preceding(process.precededBy, all_processes, required)

        self.processes = processes

    def resolve_preceding(self, preceded_by: list[int], all_processes: list[ProcessType], required: set[int]) -> list[int]:
        """Replace skipped processes in a precedence list with their own predecessors."""
        resolved = []
        for index in preceded_by:
            if index in required:
                resolved.append(index)
            else:
                skipped = next(p for p in all_processes if p.index == index)
                resolved.extend(self.resolve_preceding(skipped.precededBy, all_processes, required))
        return resolved
        
            
class TransferType:
    """Represents a transfer of a phone from one station to another."""
    NOT_STARTED = 0
    MOVING = 1
    PROCESSING = 2
    DONE = 3

    # Approach stages of a MOVING transfer: autodrive to the station centre, rotate there, then drive to the local position
    APPROACH_CENTRE = 0
    APPROACH_LOCAL = 1
    APPROACH_DONE = 2

    def __init__(self, index: int, phone_serial: int, process_id: str, xbot_id: int, from_station = None, to_station = None, local = False, managed_by: str | None = None, is_manager: bool = False):
        self.index = index  # Will be set when the transfer is added to an order's plan
        self.xbot_id = xbot_id
        self.process_id = process_id
        self.phone_serial = phone_serial
        self.from_station = from_station
        self.to_station = to_station
        self.state = TransferType.NOT_STARTED
        self.local = local
        self.is_manager = is_manager
        self.managed_by: str | None = managed_by  # If this is a local transfer, the index of the managing transfer
        self.locals_ready = False  # Whether local transfers can start (the managing transfer is done)
        self.approach = TransferType.APPROACH_CENTRE
        self.local_offset = [0.0, 0.0]  # Offset of the process position from the station centre, in mm, in station coordinates
        self.production_id = ''
        self.operation_record_id = None
        self.operation_name = process_id
    
  
class OrderType:
    """Represents an order in the system."""
    
    def __init__(self, order_nr: int, priority: bool, phones: list[PhoneType], production_id: str):
        self.order_nr = order_nr
        self.production_id = production_id
        self.priority = priority
        self.phones = phones
        
        self.plan: list[TransferType] = []
        
        self.status = None
        self.estimated_time = 0

        self.queue: list[PhoneType] = phones.copy()
        self.processing: list[PhoneType] = []
        self.finished: list[PhoneType] = []
        
    def get_unoccupied_xbot(self, occupied_xbots: list[bool], xbot_ids: list[int]) -> int | None:
        """Return the ID of an unoccupied XBOT, or None if all are occupied."""
        for i, occupied in enumerate(occupied_xbots):
            if not occupied:
                occupied_xbots[i] = True  # Mark this XBOT as occupied
                return xbot_ids[i]
        return None
    
    def check_capacity(self, stations: list[StationType]) -> None:
        """Raise a ValueError if the stations can't supply every process this order needs."""
        required: dict[int, int] = {}  # process type -> how many times the order needs it
        names: dict[int, str] = {}
        for phone in self.phones:
            for process in phone.processes:
                required[process.index] = required.get(process.index, 0) + 1
                names[process.index] = process.name

        for process_index, required_count in required.items():
            supporting = [station for station in stations if process_index in station.supported_operations]
            if len(supporting) == 0:
                raise ValueError(f"No station supports '{names[process_index]}' ({process_index}).")

            if any(station.capacity.get(process_index, -1) == -1 for station in supporting):
                continue  # At least one station can supply this process without limit

            available_count = sum(station.capacity[process_index] for station in supporting)
            if required_count > available_count:
                raise ValueError(f"Not enough capacity for '{names[process_index]}' ({process_index}). Required: {required_count}, available: {available_count}")

    def create_plan(self, stations: list[StationType], xbot_ids: list[int]) -> None:
        print(f"Creating plan for order {self.order_nr} with {len(self.phones)} phones and {len(stations)} stations.")
        
        self.status = NewOrder.Feedback.PLANNING
        
        # Without stations or xbots no phone can ever be processed. An empty plan would leave the order
        # waiting forever in monitor_order, so fail it instead
        if(len(stations) == 0):
            self.plan = []
            raise ValueError(f"Can't plan order {self.order_nr}: no stations available.")
        if(len(xbot_ids) == 0):
            self.plan = []
            raise ValueError(f"Can't plan order {self.order_nr}: no xbots available (is pmc_node running?).")
        
        processes_added = []
        processes_count = self.calculate_total_processes(self.phones)
        
        time_estimate = 0
        
        xbot_count = len(xbot_ids)
        occupied_xbots = [False] * xbot_count  # Track which XBOTs are occupied
        
        queued_phones = self.queue.copy()
        current_phones = []
        finished_phones = []
        
        self.check_capacity(stations)
        
        # Simulated station states for planning, with their own copy of the stock so planning can use it up
        sim_stations = list(map(lambda s: {"station": s, "ocupied": False, "phone": None, "capacity": dict(s.capacity)}, stations))
        
        def has_stock(sim_station, process_index: int, count: int) -> bool:
            stock = sim_station["capacity"].get(process_index, -1)
            return stock == -1 or stock >= count
        
        transfer_index = 0  # Index for the next transfer in the plan
        
        #Determine processes order based on precedence and phone requirements, with time estimation for each process, using the cycle time of the station that can perform the process. This order will be stored in process_order, which will be a list of tuples (process, phone, station, xbot_id, time_estimate)
        while(len(processes_added) < processes_count):
            
            # Look for phones that have been unloaded and are now finished, and free up their XBOTs and stations
            unloaded_phones = list(filter(lambda p: p["process"] == Station.UNLOAD_PHONE and p["processing_until"] <= time_estimate, current_phones))

            for finished_phone in unloaded_phones:
                current_phones.remove(finished_phone)
                finished_phones.append(finished_phone)
                occupied_xbots[xbot_ids.index(finished_phone["xbot_id"])] = False  # Free up the XBOT
                finished_phone["station"]["ocupied"] = False  # Free up the unload station
                finished_phone["station"]["phone"] = None

            # Update current phones based on available XBOTs and queued phones if needed
            if(time_estimate == 0 or len(unloaded_phones) > 0):
                while(len(current_phones) < xbot_count and len(queued_phones) > 0):
                    current_phones.append({"phone": queued_phones.pop(0), "xbot_id": self.get_unoccupied_xbot(occupied_xbots, xbot_ids), "station": None, "processing_until": 0, "process": None, "processes_done": []})
                

            free_phones = list(filter(lambda p: p["processing_until"] <= time_estimate, current_phones))
            scheduled = False  # Whether anything was scheduled this tick

            # A phone that is done processing moves off its station and waits on the flyway, so it never blocks a
            # station another phone needs. Holding it caused circular waits, e.g. one phone on PCB waiting for the
            # laser while the phone on the laser waits for PCB
            for phone in free_phones:
                if phone["station"] is not None and phone["station"]["phone"] is phone["phone"]:
                    phone["station"]["ocupied"] = False
                    phone["station"]["phone"] = None

            for phone in free_phones:
                # Every process whose preceding processes are done may run next, e.g. laser and PCB both only need
                # the bottom cover, so the phone is not bound to the order of its process list
                ready_processes = [
                    process for process in phone["phone"].processes
                    if process.index not in phone["processes_done"]
                    and all(preceding in phone["processes_done"] for preceding in process.precededBy)
                ]

                if(len(ready_processes) == 0):
                    continue  # No next process available for this phone at this time

                # Find a ready process with a station that can perform it and is not occupied. The phone's own
                # station was released above, so it can stay put (e.g. top cover -> unload) unless another
                # phone took it this tick
                previous_station = phone["station"]
                options = []  # (process, station) pairs that can start right now
                for process in ready_processes:
                    # The phone does every process of this type at once (e.g. both fuses), so the station needs stock for all of them
                    needed = sum(1 for p in phone["phone"].processes if p.index == process.index)
                    available_stations = list(filter(lambda s: process.index in s["station"].supported_operations and not s["ocupied"] and has_stock(s, process.index, needed), sim_stations))
                    if(len(available_stations) > 0):
                        available_stations.sort(key=lambda s: s is not previous_station)  # Prefer staying put over moving
                        options.append((process, available_stations[0]))
                options.sort(key=lambda option: option[1] is not previous_station)  # Prefer a process on the current station

                if(len(options) > 0):
                    next_process, chosen_station = options[0]
                    process_index = next_process.index
                    process_id = next_process.id

                    chosen_station["ocupied"] = True
                    chosen_station["phone"] = phone["phone"]

                    phone["station"] = chosen_station  # Simulated station entry, so it can be freed later
                    phone["process"] = next_process.index
                    phone["processing_until"] = time_estimate + chosen_station["station"].cycle_time
                    phone["processes_done"].append(next_process.index)

                    # Compare objects, not ids, so a duplicate id can't drop a process and stall the loop
                    local_processes = list(filter(lambda p: process_index == p.index and p is not next_process, phone["phone"].processes))
                    phone["processing_until"] += len(local_processes) * chosen_station["station"].cycle_time
                    
                    processes_added.append(next_process.index)
                    processes_added.extend(map(lambda p: p.index, local_processes))
                    
                    if chosen_station["capacity"].get(process_index, -1) != -1:
                        chosen_station["capacity"][process_index] -= 1 + len(local_processes)
                    
                    is_manager = len(local_processes) > 0
                    
                    transfer = TransferType(
                        index=transfer_index,
                        phone_serial=phone["phone"].serial_nr,
                        process_id=process_id,
                        xbot_id=phone["xbot_id"],
                        from_station=previous_station["station"].station_id if previous_station is not None else None,
                        to_station=chosen_station["station"].station_id,
                        is_manager=is_manager
                    )
                    
                    self.plan.append(transfer)
                    scheduled = True

                    for process in local_processes:
                        self.plan.append(
                            TransferType(
                                index=transfer_index,
                                phone_serial=phone["phone"].serial_nr,
                                process_id=process.id,
                                xbot_id=phone["xbot_id"],
                                local=True,
                                from_station=chosen_station["station"].station_id,
                                managed_by=process_id
                            )
                        )

            # Nothing was scheduled, nothing unloaded and no phone is still busy, so no later tick can change
            # anything: the phones are waiting on stations that never free up, or no station supports their next process
            if not scheduled and len(unloaded_phones) == 0 and all(p["processing_until"] <= time_estimate for p in current_phones):
                self.plan = []
                waiting = ", ".join(
                    f"{p['phone'].serial_nr} at station {p['station']['station'].station_id if p['station'] is not None else 'none'}"
                    for p in current_phones
                )
                raise RuntimeError(f"Planning for order {self.order_nr} stalled at t={time_estimate}, phones waiting: {waiting}. Check the stations' supported_operations and capacity.")

            time_estimate += 1  # Increment time estimate for the next iteration
            transfer_index += 1  # Increment transfer index for the next transfer
        
        self.status = NewOrder.Feedback.QUEUED
        for transfer in self.plan:
            transfer.production_id = self.production_id
            phone = next((p for p in self.phones if p.serial_nr == transfer.phone_serial), None)
            process = next((p for p in phone.processes if p.id == transfer.process_id), None) if phone else None
            if process is not None:
                transfer.operation_name = process.name
        
        print(f"Plan created for order {self.order_nr} with {len(self.plan)} transfers.")
        
            
    
    def format_plan(self) -> str:
        """Readable plan, one line per transfer, grouped by step."""
        lines = [f"Plan for order {self.order_nr} ({len(self.plan)} transfers):"]
        for transfer in self.plan:
            if transfer.local:
                route = f"at same station (local) managed by {transfer.managed_by}"
            else:
                from_station = transfer.from_station if transfer.from_station is not None else "start"
                to_station = transfer.to_station if transfer.to_station is not None else "unload"
                route = f"{from_station} -> {to_station}"
            lines.append(f"  step {transfer.index:4}  xbot {transfer.xbot_id:3}  {transfer.process_id:<28} {route}")
        return "\n".join(lines)

    def calculate_total_processes(self, phones: list[PhoneType]) -> int:
        
        count = 0
        for phone in phones:
            count += len(phone.processes)
        
        return count
        
        
        

class Planner(Node):
    """Accepts new orders and plans/executes mover routes for them."""

    # Seconds an xbot that was sent a move counts as moving while its status still says IDLE. Long enough for the status
    # to catch up, and it also lets go of a move that finished before the status ever showed it (e.g. a very short one)
    COMMAND_SETTLE_TIME = 1.0

    def __init__(self) -> None:
        super().__init__('planner')
        self.tracker = ProductionTracker(self.get_logger())
        
        self._lock = threading.Lock()
        
        self.TABLE_CONFIG_PATH = "/home/ws/src/flextrix_description/config/pmc_config.xml"

        run_start_up_routine(self.TABLE_CONFIG_PATH)

        self.executing = False

        self.non_station_grid: list[list[float]] = []

        # Before the first block every xbot is moved onto its own grid cell, so none starts on a station
        self.xbots_parked = False
        self.parking_targets: dict[int, list[float]] = {}  # xbot id -> cell it was sent to
       
        self.orders: list[OrderType] = []
               
        self.stations: list[StationType] = []
        self.processes: list[ProcessType] = [] 
        
        self.station_zones: dict[str, int] = {}  # station_id -> zone number
        self.no_go_zones: dict[str, tuple[int, list[float], list[float]]] = {}  # station_id -> (zone number, bottom-left, top-right) of its permanent no-go fence
        self.fenced_zones: set[int] = set()  # Zones whose fence is built, the startup routine removes every fence
        self.commanded_xbots: dict[int, float] = {}  # xbot id -> time a move was sent, until its status shows it moving
        self.zone_id_offset = 0
        
        self.last_order_nr = -1
        
        self.load_and_match_processes()
        
        self.get_logger().info(f'Loaded {len(self.processes)} processes from processDescriptions.json')
        for process in self.processes:
            self.get_logger().info(f'Process {process.index}: {process.name}, preceded by {process.precededBy}')
        
        self.callback_group = ReentrantCallbackGroup()
        
        self.action_server = ActionServer(
            self,
            NewOrder,
            'new_order',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group,
        )
        
        self.xbot_sub = self.create_subscription(
            XbotStatusArray,
            '/xbot_status',
            self.xbot_status_callback,
            10,
            callback_group=self.callback_group
        )
        
        self.xbots: list[XbotStatus] = []
        
        self.last_transfer_index = -1
        
    
        
        self.local_transfers: list[list[TransferType]] = []
        self.active_transfers: list[TransferType] = []
        self.next_transfer_block: list[TransferType] = []
        
        self.station_subscribers = {}
        self.station_clients: dict[str, ActionClient] = {}  # station_id -> ActivateStation client
        self.station_updates_timer = self.create_timer(1.0, self.update_station_subscribers, callback_group=self.callback_group)
        
        self.exectuion_loop = self.create_timer(0.1, self.exectution_loop)

        self.get_logger().info('Planner node has been started.')
        
    def generate_non_station_grid(self):
        flyways = read_flyway_centres(self.TABLE_CONFIG_PATH)
        if len(flyways) == 0:
            return

        with self._lock:
            station_positions = [s.position for s in self.stations]
            no_go = list(self.no_go_zones.values())

            cells = []
            
            for flyway in flyways:
                if not any((s_pos for s_pos in station_positions if self.inSquare(s_pos, flyway, 0.24))):
                    
                    bottom_left = [flyway[0] - 0.06, flyway[1] - 0.06]
                    
                    cells.append(bottom_left)
                    cells.append([bottom_left[0] + 0.12, bottom_left[1]])
                    cells.append([bottom_left[0], bottom_left[1] + 0.12])
                    cells.append([bottom_left[0] + 0.12, bottom_left[1] + 0.12])

            # No parking where an xbot (120 mm) would overlap a permanent no-go fence: the autodrive would be rejected
            cells = [c for c in cells if not any(self.rects_overlap([c[0] - 0.06, c[1] - 0.06], [c[0] + 0.06, c[1] + 0.06], bl, tr) for _, bl, tr in no_go)]

            self.non_station_grid = cells
            self.get_logger().info(f'Generated non-station grid with {len(cells)} cells.')

        
    @staticmethod
    def rects_overlap(a_min: list[float], a_max: list[float], b_min: list[float], b_max: list[float]) -> bool:
        """Whether two axis-aligned rectangles overlap. Edges that only touch (within 1 µm) do not count."""
        eps = 1e-6
        return a_min[0] < b_max[0] - eps and a_max[0] > b_min[0] + eps and a_min[1] < b_max[1] - eps and a_max[1] > b_min[1] + eps

    def add_no_go_fence(self, station_id: str, fence: str, station_position: list[float], rotation_deg: float) -> None:
        """Define and fence a station's permanent no-go area, so no xbot is routed or parked inside it.

        fence is "x_min,y_min,x_max,y_max" in mm from the bottom-left corner of the station's flyway, in station
        coordinates, so it rotates with the station. The planner never takes this fence down (only the startup routine
        removes every fence, and the stations register again after it). Called under self._lock.
        """
        values = self.parse_position(fence, False)
        if len(values) != 4 or values[0] >= values[2] or values[1] >= values[3]:
            self.get_logger().error(f'Station {station_id} has an invalid no_go_fence "{fence}", expected "x_min,y_min,x_max,y_max" in mm with min < max. No fence built.')
            return

        # Shift from the flyway corner to the station centre (flyways are 240 mm), then rotate all four corners. With a
        # rotation that is not a multiple of 90 the area is no longer axis aligned, and the zone becomes its bounding box
        x_min, y_min, x_max, y_max = (v - 120 for v in values)
        angle = np.radians(rotation_deg)
        rotation_mat = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        corners = np.array([[x_min, y_min], [x_max, y_min], [x_min, y_max], [x_max, y_max]]) / 1000
        rotated = (rotation_mat @ corners.T).T + np.array(station_position)
        bottom_left = rotated.min(axis=0).tolist()
        top_right = rotated.max(axis=0).tolist()

        zone_id = 100 - self.zone_id_offset
        self.zone_id_offset += 1
        self.no_go_zones[station_id] = (zone_id, bottom_left, top_right)  # Kept even if the fence fails, so nothing is parked there

        centre = np.array(station_position)
        if self.rects_overlap((centre - 0.06).tolist(), (centre + 0.06).tolist(), bottom_left, top_right):
            self.get_logger().warning(f'The no-go fence of station {station_id} overlaps the station centre, xbots will not be able to reach the station.')
        inside = [x.xbot_id for x in self.xbots if self.rects_overlap(
            [x.position.pose.position.x - 0.06, x.position.pose.position.y - 0.06],
            [x.position.pose.position.x + 0.06, x.position.pose.position.y + 0.06], bottom_left, top_right)]
        if inside:
            self.get_logger().warning(f'Xbots {inside} overlap the no-go fence of station {station_id} while it is built, they may be stuck.')

        try:
            pmc.define_zone(zone_id, bottom_left[0], bottom_left[1], top_right[0], top_right[1])
            pmc.zone_fence_control(zone_id, pm.FENCEOPERATION.BUILD_FENCE)
            self.get_logger().info(f'Built permanent no-go fence (zone {zone_id}) for station {station_id}: ({bottom_left[0]:.3f}, {bottom_left[1]:.3f}) to ({top_right[0]:.3f}, {top_right[1]:.3f}).')
        except Exception as e:
            self.get_logger().error(f'Could not build the no-go fence (zone {zone_id}) for station {station_id}: {e}')

    def inSquare(self, pos: list[float], square_center: list[float], square_size: float) -> bool:
        return pos[0] >= square_center[0] - square_size/2 and pos[0] <= square_center[0] + square_size/2 and pos[1] >= square_center[1] - square_size/2 and pos[1] <= square_center[1] + square_size/2
    
    def generate_next_transfer_block(self,  current_order: OrderType) -> None:
        """Generate the next block of transfers for the current order."""
        
        next_transfer_index = next((t.index for t in current_order.plan if t.index > self.last_transfer_index), None)

        if next_transfer_index is None:
            # No blocks left in the plan, but the last ones may still be running. Keep last_transfer_index so the next
            # call still compares against an int, finish_order_if_done pops the order once everything has drained
            self.next_transfer_block = []  # Already triggered, it must not be triggered again
            return

        self.get_logger().info(f'Generating next transfer block for order {current_order.order_nr} after transfer index {self.last_transfer_index}.')

        self.next_transfer_block = [t for t in current_order.plan if t.index == next_transfer_index]
        
        for transfer in self.next_transfer_block:
            if transfer.local:
                local_transfer = list(filter(lambda t: t.phone_serial == transfer.phone_serial and t.local, self.next_transfer_block))
                self.local_transfers.append(local_transfer)
                for local in local_transfer:
                    self.next_transfer_block.remove(local)
                    
        self.last_transfer_index = next_transfer_index
        
        self.get_logger().info(f'Next transfer block for order {current_order.order_nr} has {len(self.next_transfer_block)} transfers (including {len(self.local_transfers)} local transfers).')
        for transfer in self.next_transfer_block:
            self.get_logger().info(f'  Transfer {transfer.index}: phone {transfer.phone_serial}, process {transfer.process_id}, xbot {transfer.xbot_id}, from {transfer.from_station} to {transfer.to_station}, local: {transfer.local}')
    
        
                    
    def update_new_phones_state(self, current_order: OrderType) -> None:
        """Update the state of phones that are starting processing in the current order."""
        
        for transfer in self.active_transfers:
            if transfer.local:
                continue
            
            phone = next((p for p in current_order.phones if p.serial_nr == transfer.phone_serial), None)
            if phone is None:
                self.get_logger().error(f'Phone {transfer.phone_serial} not found in order {current_order.order_nr}.')
                continue
            if phone not in current_order.processing and phone not in current_order.finished:
                current_order.processing.append(phone)
                current_order.queue.remove(phone)
                self.get_logger().info(f'Phone {phone.serial_nr} has started processing in order {current_order.order_nr}.')
            

            
    def trigger_autodrive_for_transfer_block(self, current_order: OrderType) -> bool:
        """Trigger autodriver for the current transfer block.

        Returns False without changing anything when the block cannot start yet, so it is retried on the next tick
        instead of skipping a transfer: no free cell to park an xbot that has to make room at a station, a station fence
        that will not come down, or the PMC rejecting the autodrive command.
        """

        # Work out every move, fence and parking cell before touching any state, so a block either starts completely or not at all
        pushes = self.plan_pushes()
        if pushes is None:
            return False

        block_xbots = [t.xbot_id for t in self.next_transfer_block]
        moves: dict[int, list[float]] = {}  # xbot id -> autodrive target, in command order
        planned: list[tuple[TransferType, StationType, StationType | None, list[float]]] = []  # transfer, target, old station, local offset

        for transfer in self.next_transfer_block:
            phone = next((p for p in current_order.phones if p.serial_nr == transfer.phone_serial), None)
            if(phone is None):
                self.get_logger().error(f'Phone {transfer.phone_serial} not found in order {current_order.order_nr}.')
                continue
            
            process = next((proc for proc in phone.processes if proc.id == transfer.process_id), None)
            if(process is None):
                self.get_logger().error(f'Process {transfer.process_id} not found for phone {phone.serial_nr} in order {current_order.order_nr}.')
                continue
            
            local_postion = process.parameters.get('pos', None)
            if(local_postion is not None):
                local_postion = self.parse_position(local_postion)
            else:   
                local_postion = [0, 0]
            
            target_station = next((s for s in self.stations if s.station_id == transfer.to_station), None)
            old_station = next((s for s in self.stations if s.station_id == transfer.from_station), None)
            
            if(target_station is None):
                self.get_logger().error(f'Target station {transfer.to_station} not found for transfer of phone {phone.serial_nr} in order {current_order.order_nr}.')
                continue
            
            occupant = target_station.xbot_id
            if occupant is not None and occupant != transfer.xbot_id and occupant not in block_xbots:
                if self.xbot_to_push(transfer, target_station) is None:
                    self.get_logger().error(f'Target station {transfer.to_station} is occupied by xbot {occupant}, cannot move phone {phone.serial_nr} in order {current_order.order_nr}.')
                    continue
                if occupant not in moves:
                    cell = pushes[occupant]  # plan_pushes picked a cell for every xbot that has to make room
                    self.get_logger().info(f"Xbot {occupant} at Station detected, moving out of the way to ({cell[0]:.3f}, {cell[1]:.3f})")
                    moves[occupant] = list(cell)

            moves[transfer.xbot_id] = list(target_station.position)
            planned.append((transfer, target_station, old_station, list(local_postion)))

        if len(moves) == 0:
            self.get_logger().info(f'No xbots to move in order {current_order.order_nr}.')
            return True

        # A fence keeps the autodriver away from an xbot working at its station. It comes down only when the xbot behind it
        # leaves in this block (or nobody is there). An xbot that is still working keeps its fence, even when the plan says
        # another xbot leaves that station, e.g. one that was pushed off it earlier
        fences_to_remove = set()
        for _, target_station, old_station, _ in planned:
            for station in (target_station, old_station):
                if station is not None and (station.xbot_id is None or station.xbot_id in moves):
                    fences_to_remove.add(station.station_id)
        removed = [self.remove_station_fence(station_id) for station_id in fences_to_remove]  # A list, so every fence is tried
        if not all(removed):
            return False  # An xbot would be fenced in or out and autodrive would fail with INVALIDPARAMS, try again next tick

        xbot_ids = list(moves)
        target_x_positions = [target[0] for target in moves.values()]
        target_y_positions = [target[1] for target in moves.values()]

        self.get_logger().info(f'Triggering autodriver for {len(xbot_ids)} xbots in order {current_order.order_nr}.')
        for xbot_id, target in moves.items():
            self.get_logger().info(f'  XBOT {xbot_id}: target position ({target[0]:.3f}, {target[1]:.3f})')

        # One attempt per tick: retrying here would hold the lock and freeze the node, and an INVALIDPARAMS does not fix itself
        try:
            autodrive(xbot_ids, target_x_positions, target_y_positions)
        except Exception as e:
            self.get_logger().error(f'Autodrive for xbots {xbot_ids} in order {current_order.order_nr} was rejected: {e}. Retrying next tick.', throttle_duration_sec=2.0)
            return False
        self.mark_commanded(xbot_ids)

        # The command is accepted, so the block has started: only now update the transfers and station claims
        for transfer, target_station, old_station, local_offset in planned:
            # The autodriver only brings the xbot to the station centre. get_arrived_unfinished_transfers rotates it there and
            # then drives it to the local position, using the station rotation at that moment
            transfer.local_offset = local_offset
            transfer.approach = TransferType.APPROACH_CENTRE
            transfer.state = TransferType.MOVING

            self.active_transfers.append(transfer)
            self.update_new_phones_state(current_order)

            if old_station is not None and old_station.xbot_id == transfer.xbot_id:
                old_station.xbot_id = None
            target_station.xbot_id = transfer.xbot_id

        return True

    def remove_station_fence(self, station_id: str) -> bool:
        """Take down the fence of a station's zone. True when the zone is unfenced afterwards (or the station has no zone).

        The PMC answers WRONG_ZONE_STATE both when the fence is already down, which is fine, and when it refuses the change,
        e.g. while an autodrive is running. So after an error the zone state decides.
        """
        zone_id = self.station_zones.get(station_id)
        if zone_id is None:
            return True
        try:
            pmc.zone_fence_control(zone_id, pm.FENCEOPERATION.REMOVE_FENCE)
            self.fenced_zones.discard(zone_id)
            return True
        except Exception as e:
            error = e

        try:
            status = pmc.get_zone_status(zone_id)
        except Exception as e:
            self.get_logger().warning(f'Could not remove fence of zone {zone_id} (station {station_id}): {error}. Reading the zone state failed too: {e}', throttle_duration_sec=2.0)
            return False
        if status.pmc_rtn == pm.PMCRTN.ALLOK and status.zone_state in (pm.ZONESTATE.ACTIVATED_UNFENCED, pm.ZONESTATE.UNDEFINED):
            self.fenced_zones.discard(zone_id)
            return True
        self.get_logger().warning(f'Could not remove fence of zone {zone_id} (station {station_id}): {error}, zone state {status.zone_state}. Retrying next tick.', throttle_duration_sec=2.0)
        return False

    def mark_commanded(self, xbot_ids: list[int]) -> None:
        """Remember that these xbots were just sent a move. They still report IDLE for a moment after the command, so
        xbots_ready_for_autodrive counts them as moving until their status shows it (or COMMAND_SETTLE_TIME passes)."""
        now = time.monotonic()
        for xbot_id in xbot_ids:
            self.commanded_xbots[xbot_id] = now

    def station_in_use(self, station: StationType) -> bool:
        """Whether the xbot at a station is still on its way there or being worked on, so it must not be pushed off and
        no other xbot may be sent in.

        The station status alone is not enough: it still says IDLE between sending the activation and the station
        starting the job. So the station also counts as in use while the transfer that brought its xbot there has not
        finished. A managing transfer stays unfinished until its local transfers are done, so those are covered too.
        """
        if station.status != Station.IDLE:
            return True
        if station.xbot_id is None:
            return False
        return any(
            t.xbot_id == station.xbot_id and t.to_station == station.station_id and t.state != TransferType.DONE
            for t in self.active_transfers
        )

    def xbot_to_push(self, transfer: TransferType, target_station: StationType) -> int | None:
        """The xbot that has to make room at the transfer's target station, or None if the station is free for it.

        Not pushed: the transfer's own xbot, an xbot that moves in this block anyway, and an xbot whose station is still
        in use (next_transfer_ready waits for that).
        """
        occupant = target_station.xbot_id
        if occupant is None or occupant == transfer.xbot_id or occupant in [t.xbot_id for t in self.next_transfer_block]:
            return None
        if self.station_in_use(target_station):
            return None
        return occupant

    def plan_pushes(self) -> dict[int, list[float]] | None:
        """Pick a parking cell for every xbot that has to make room at a target station in the next block.

        The free cells are worked out once, and each chosen cell is removed together with the cells next to it that an
        xbot parked there would overlap, so two xbots in one block never get the same or touching cells.
        Returns {xbot_id: [x, y]}, or None when there are not enough free cells (the block then waits).
        """
        free_cells = self.get_non_station_cells()
        pushes: dict[int, list[float]] = {}

        for transfer in self.next_transfer_block:
            target_station = next((s for s in self.stations if s.station_id == transfer.to_station), None)
            if target_station is None:
                continue
            occupant = self.xbot_to_push(transfer, target_station)
            if occupant is None or occupant in pushes:
                continue

            if len(free_cells) == 0:
                self.get_logger().info(f'No free cell to move xbot {occupant} away from station {target_station.station_id}, waiting.', throttle_duration_sec=2.0)
                return None

            cell = min(free_cells, key=lambda c: np.linalg.norm(np.array(c) - np.array(target_station.position)))
            free_cells = [c for c in free_cells if not self.inSquare(c, cell, .22)]
            pushes[occupant] = cell

        return pushes

    def park_all_xbots(self) -> None:
        """Move every xbot onto its own grid cell before the first block, so no xbot starts on a station.

        Xbots start wherever they were left (or at their home positions), which can be on a station the planner does not
        know is occupied. Called every tick until done: it sends the move once, then waits until every xbot is idle at
        its cell. Waiting for the position, not just IDLE, matters because the xbots still report IDLE for a moment
        right after the command is sent.
        """
        if self.parking_targets:
            positions = {x.xbot_id: (x.position.pose.position.x, x.position.pose.position.y, x.status) for x in self.xbots}
            arrived = all(
                xbot_id in positions
                and positions[xbot_id][2] == pm.XBOTSTATE.XBOT_IDLE
                and abs(positions[xbot_id][0] - cell[0]) < 0.002 and abs(positions[xbot_id][1] - cell[1]) < 0.002
                for xbot_id, cell in self.parking_targets.items()
            )
            if arrived:
                for station in self.stations:
                    station.xbot_id = None  # Every xbot is on a grid cell now, so no station is occupied
                self.xbots_parked = True
                self.get_logger().info('All xbots are parked on the grid, starting the first block.')
            return

        if not self.xbots_ready_for_autodrive():
            return
        if len(self.non_station_grid) == 0:
            self.get_logger().info('No grid cells yet, waiting for the stations before parking the xbots.', throttle_duration_sec=2.0)
            return
        if len(self.xbots) > 10:
            self.get_logger().error(f'Cannot park {len(self.xbots)} xbots in one autodrive command (max 10).', throttle_duration_sec=2.0)
            return

        # Every xbot moves in this command, so all cells are candidates, including ones an xbot stands on now. Each xbot
        # takes the free cell nearest to it, and that cell is removed so no two xbots get the same one
        free_cells = list(self.non_station_grid)
        targets: dict[int, list[float]] = {}
        for xbot in sorted(self.xbots, key=lambda x: x.xbot_id):
            if len(free_cells) == 0:
                self.get_logger().error(f'Not enough grid cells to park {len(self.xbots)} xbots ({len(self.non_station_grid)} cells).', throttle_duration_sec=2.0)
                return
            position = np.array([xbot.position.pose.position.x, xbot.position.pose.position.y])
            cell = min(free_cells, key=lambda c: np.linalg.norm(np.array(c) - position))
            free_cells = [c for c in free_cells if not self.inSquare(c, cell, .22)]
            targets[xbot.xbot_id] = cell

        xbot_ids = list(targets)
        self.get_logger().info(f'Parking {len(xbot_ids)} xbots on the grid before the first block.')
        for xbot_id, cell in targets.items():
            self.get_logger().info(f'  XBOT {xbot_id}: target position ({cell[0]:.3f}, {cell[1]:.3f})')

        autodrive(xbot_ids, [c[0] for c in targets.values()], [c[1] for c in targets.values()])
        self.mark_commanded(xbot_ids)
        self.parking_targets = targets

    def get_non_station_cells(self) -> list[list[float]] | None:
        cells = []
                
        for cell in self.non_station_grid:
            if not any(self.inSquare(xbot_pos, cell, .22) for xbot_pos in [[x.position.pose.position.x, x.position.pose.position.y] for x in self.xbots]):
                cells.append([cell[0], cell[1]])
                                            
        return cells

    def activate_station(self, current_order: OrderType, transfer: TransferType, station_id: str | None = None) -> bool:
        """Ask a station to run a process, without blocking.

        Uses the transfer's target station unless station_id is given (local transfers have no to_station).
        The transfer goes to PROCESSING when the station accepts the goal and DONE when it succeeds.
        Returns False if the goal could not be sent.
        """
        station_id = station_id if station_id is not None else transfer.to_station
        
        phone = next((p for p in current_order.phones if p.serial_nr == transfer.phone_serial), None)
        if phone is None:
            self.get_logger().error(f'Phone {transfer.phone_serial} not found in order {current_order.order_nr}.')
            return False
        process = next((proc for proc in phone.processes if proc.id == transfer.process_id), None)
        if process is None:
            self.get_logger().error(f'Process {transfer.process_id} not found for phone {phone.serial_nr} in order {current_order.order_nr}.')
            return False

        transfer.production_id = current_order.production_id
        transfer.operation_name = process.name
        transfer.operation_record_id = self.tracker.start_operation(
            current_order.production_id,
            phone.serial_nr,
            station_id,
            process.id,
            process.name,
        )

        client = self.station_clients.get(station_id)
        if client is None:
            self.get_logger().error(f'No action client for station {station_id}.')
            self.tracker.finish_operation(
                transfer.operation_record_id, False, 'No action client'
            )
            return False
        if not client.server_is_ready():
            self.get_logger().error(f'Action server of station {station_id} is not available.')
            self.tracker.finish_operation(
                transfer.operation_record_id, False, 'Station action server unavailable'
            )
            return False

        goal = ActivateStation.Goal()
        goal.activate = True
        goal.parameters = '{"operation_index":' + str(process.index) + '}'

        self.get_logger().info(f'Activating station {station_id}')
        future = client.send_goal_async(goal)
        future.add_done_callback(lambda f: self.station_goal_response_callback(f, transfer, station_id))
        return True
            
    def station_goal_response_callback(self, future, transfer: TransferType, station_id: str) -> None:
        """Station accepted or rejected the goal."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'Station {station_id} rejected {transfer.process_id}.')
            self.tracker.finish_operation(
                transfer.operation_record_id, False, 'Station rejected operation'
            )
            return

        with self._lock:
            transfer.state = TransferType.PROCESSING
        goal_handle.get_result_async().add_done_callback(lambda f: self.station_result_callback(f, transfer, station_id))

    def station_result_callback(self, future, transfer: TransferType, station_id: str) -> None:
        """Station finished the process."""
        result = future.result().result
        if not result.success:
            self.get_logger().error(f'Station {station_id} failed {transfer.process_id}: {result.message} (code {result.code})')
            self.tracker.finish_operation(transfer.operation_record_id, False, result.message)
            return
    
        with self._lock:
            if transfer.is_manager:
                transfer.locals_ready = True
            else:
                transfer.state = TransferType.DONE
        self.tracker.finish_operation(transfer.operation_record_id, True, result.message)
        self.get_logger().info(f'Station {station_id} finished {transfer.process_id}: {result.message}', )

    def update_local_transfers(self, current_order: OrderType) -> None:
        for i, local_block in enumerate(self.local_transfers):
            self.get_logger().info(f'This local transfer is managed by: {local_block[0].managed_by}', throttle_duration_sec=2.0)
            for transfer in self.active_transfers:
                if(transfer.is_manager):
                    self.get_logger().info(f'Found a transfer managing: {transfer.process_id}', throttle_duration_sec=2.0)
            managing_transfer = next((t for t in self.active_transfers if t.process_id == local_block[0].managed_by), None)
            self.get_logger().info(f'Found managing transfer {managing_transfer} for local transfer of phone {local_block[0].phone_serial}.',  throttle_duration_sec=2.0)
            if managing_transfer is None or managing_transfer.locals_ready is False:
                self.get_logger().info(f'Local transfer of phone {local_block[0].phone_serial} is waiting for managing transfer {local_block[0].managed_by} to finish.', throttle_duration_sec=2.0)
                continue  # The managing transfer is not done yet, so the local transfers cannot be done either
            
            current_local = local_block[0]
            current_xbot = next((x for x in self.xbots if x.xbot_id == current_local.xbot_id), None)
            current_station = next((s for s in self.stations if s.station_id == current_local.from_station), None)
            self.get_logger().info(f'Currrent avalible processes: {[(p.id, p.name) for p in self.processes]}', throttle_duration_sec=2.0)
            all_processes = []
            for phone in current_order.phones:
                all_processes.extend(phone.processes)
            current_process = next((p for p in all_processes if p.id == current_local.process_id), None)
            
            if(current_station is None):
                self.get_logger().error(f'Station {current_local.from_station} not found for local transfer of phone {current_local.phone_serial}.')
                continue
            if(current_process is None):
                self.get_logger().error(f'Process {current_local.process_id} not found for local transfer of phone {current_local.phone_serial}.')
                continue
            if current_xbot is None:
                self.get_logger().error(f'No status for xbot {current_local.xbot_id}.')
                continue
            
            if current_xbot.status == pm.XBOTSTATE.XBOT_IDLE and current_local.state == TransferType.NOT_STARTED:
                self.get_logger().info(f'Local transfer of phone {current_local.phone_serial} at station {current_local.from_station} is starting.', throttle_duration_sec=2.0)
                local_position = current_process.parameters.get('pos', None)
                if(local_position is None):
                    self.get_logger().error(f'Position not found for local transfer of phone {current_local.phone_serial}.')
                    continue
                
                current_local.local_offset = self.parse_position(local_position)
                local_target = self.local_target_position(current_station, current_local.local_offset)
                pmc.linear_motion_si(2, current_xbot.xbot_id, pm.POSITIONMODE.ABSOLUTE, pm.LINEARPATHTYPE.DIRECT, local_target[0], local_target[1], 0.0, 50, LINEAR_MAX_ACCELERATION, 0.0)
                self.mark_commanded([current_xbot.xbot_id])
                current_local.approach = TransferType.APPROACH_LOCAL
                current_local.state = TransferType.MOVING
                continue

            if current_local.state == TransferType.MOVING and current_local.approach == TransferType.APPROACH_LOCAL:
                # Check the position, not just IDLE: the xbot still reports IDLE for a moment after the move is sent, which
                # activated the station before the xbot got there. APPROACH_DONE makes sure the goal is sent only once, the
                # goal callbacks take the transfer on to PROCESSING and DONE
                xbot_position = [current_xbot.position.pose.position.x, current_xbot.position.pose.position.y]
                local_target = self.local_target_position(current_station, current_local.local_offset)
                if current_xbot.status == pm.XBOTSTATE.XBOT_IDLE and self.at_position(xbot_position, local_target):
                    current_local.approach = TransferType.APPROACH_DONE
                    if not self.activate_station(current_order, current_local, current_local.from_station):
                        current_local.approach = TransferType.APPROACH_LOCAL  # Retry the activation next tick
                continue
            
            if current_local.state == TransferType.DONE:
                self.get_logger().info(f'Local transfer of phone {current_local.phone_serial} at station {current_local.from_station} is done.')
                self.local_transfers[i].pop(0)
                if len(self.local_transfers[i]) == 0:
                    self.local_transfers.pop(i)         
                    managing_transfer.state = TransferType.DONE
                continue    
                
            
        
    
    def get_arrived_unfinished_transfers(self) -> list[TransferType]:
        """Return the transfers whose xbot is now ready at its target station. Each transfer is returned only once.

        A transfer goes through three stages:
        - APPROACH_CENTRE: the autodriver brings the xbot to the station centre. Once it is there, it is rotated to the station rotation.
        - APPROACH_LOCAL: the rotation is right, so the xbot is driven from the centre to the process's local position
          (e.g. a hole), rotated by the station rotation. A process without a local position stays at the centre.
        - APPROACH_DONE: the xbot is at the local position and the transfer is returned as arrived.
        Positions are checked, not just IDLE, because an xbot still reports IDLE for a moment after a command is sent.
        """
        arrived_transfers = []
        for transfer in self.active_transfers:
            if transfer.state != TransferType.MOVING or transfer.approach == TransferType.APPROACH_DONE:
                continue

            xbot_status = next((x for x in self.xbots if x.xbot_id == transfer.xbot_id), None)
            if xbot_status is None:
                self.get_logger().error(f'No status for xbot {transfer.xbot_id}.')
                continue

            target_station = next((s for s in self.stations if s.station_id == transfer.to_station), None)
            if target_station is None:
                self.get_logger().error(f'No status for station {transfer.to_station}.')
                continue

            if xbot_status.status != pm.XBOTSTATE.XBOT_IDLE:
                continue

            xbot_position = [xbot_status.position.pose.position.x, xbot_status.position.pose.position.y]
            local_target = self.local_target_position(target_station, transfer.local_offset)

            if transfer.approach == TransferType.APPROACH_CENTRE:
                if not self.at_position(xbot_position, target_station.position):
                    continue  # Still autodriving to the station centre

                rotation = target_station.rotation
                xbot_rotation = self.quat_to_yaw(xbot_status.position.pose.orientation)
                if abs(self.angle_difference(rotation, xbot_rotation)) > 0.1:
                    self.get_logger().info(f'Xbot {xbot_status.xbot_id} is at the centre of station {target_station.station_id} with rotation {xbot_rotation:.1f}°, rotating it to {rotation:.1f}°.', throttle_duration_sec=2.0)
                    pmc.rotary_motion_p2p(2, xbot_status.xbot_id, pm.ROTATIONMODE.NO_ANGLE_WRAP, float(np.radians(rotation)), 50, ROTARY_MAX_ACCELERATION, pm.POSITIONMODE.ABSOLUTE)
                    self.mark_commanded([xbot_status.xbot_id])
                    continue  # Wait for the rotation before driving to the local position

                transfer.approach = TransferType.APPROACH_LOCAL
                if not self.at_position(xbot_position, local_target):
                    self.get_logger().info(f'Xbot {xbot_status.xbot_id} is rotated at station {target_station.station_id}, driving to local position ({local_target[0]:.3f}, {local_target[1]:.3f}).')
                    pmc.linear_motion_si(2, xbot_status.xbot_id, pm.POSITIONMODE.ABSOLUTE, pm.LINEARPATHTYPE.DIRECT, local_target[0], local_target[1], 0.0, 50, LINEAR_MAX_ACCELERATION, 0.0)
                    self.mark_commanded([xbot_status.xbot_id])
                    continue

            if not self.at_position(xbot_position, local_target):
                continue  # Still driving to the local position

            transfer.approach = TransferType.APPROACH_DONE
            arrived_transfers.append(transfer)

        return arrived_transfers

    def local_target_position(self, station: StationType, local_offset: list[float]) -> list[float]:
        """Global position of a local offset (mm, station coordinates) at a station, rotated by the station rotation."""
        angle = np.radians(station.rotation)
        rot_matrix = np.array([[np.cos(angle), -np.sin(angle)],
                               [np.sin(angle), np.cos(angle)]])
        offset = rot_matrix @ np.array(local_offset, dtype=float)
        return (np.array(station.position) + offset / 1000).tolist()

    @staticmethod
    def at_position(position: list[float], target: list[float], tolerance: float = 0.002) -> bool:
        return abs(position[0] - target[0]) < tolerance and abs(position[1] - target[1]) < tolerance

    @staticmethod
    def angle_difference(a: float, b: float) -> float:
        """Smallest signed difference a - b in degrees, so 270 and -90 count as equal."""
        return (a - b + 180) % 360 - 180
        
    def process_finished_transfers(self, order: OrderType) -> None:
        finished = [t for t in self.active_transfers if t.state == TransferType.DONE]
        for transfer in finished:
            phone = next((p for p in order.phones if p.serial_nr == transfer.phone_serial), None)
            process = next((p for p in phone.processes if p.id == transfer.process_id), None) if phone else None
            if process is not None and process.index == Station.UNLOAD_PHONE and phone in order.processing:
                order.processing.remove(phone)
                order.finished.append(phone)
                self.tracker.finish_phone(order.production_id, phone.serial_nr)
        self.active_transfers = [t for t in self.active_transfers if t.state != TransferType.DONE]
        
    def finish_order_if_done(self, order: OrderType) -> bool:
        """Pop the order once the plan has no blocks left and every transfer, including the local ones, has finished."""
        has_next_block = any(t.index > self.last_transfer_index for t in order.plan)
        if has_next_block or self.next_transfer_block or self.active_transfers or self.local_transfers:
            return False

        self.get_logger().info(f'Order {order.order_nr} has completed all transfers.')
        self.tracker.finish_order(
            order.production_id, True, 'Production completed successfully'
        )
        self.orders.pop(0)
        self.last_transfer_index = -1
        return True

    def exectution_loop(self) -> None:
        """Main loop for executing orders and monitoring their progress."""
        with self._lock:
                    
            if len(self.orders) == 0:
                return
            
            current_order = self.orders[0]
            
            if(current_order.status == NewOrder.Feedback.QUEUED):
                current_order.status = NewOrder.Feedback.EXECUTING
                self.tracker.start_order_execution(current_order.production_id)
                
            if(current_order.status != NewOrder.Feedback.EXECUTING):
                return
            
            if current_order.order_nr != self.last_order_nr:
                self.get_logger().info(f'Starting execution of order {current_order.order_nr}.')
                self.park_all_xbots()
                self.last_order_nr = current_order.order_nr
                return
            
            if len(self.next_transfer_block) == 0:
                    if len(self.active_transfers) == 0 and not self.xbots_ready_for_autodrive():
                        return  # The first block is triggered right after it is generated, so wait until it can be
                    self.generate_next_transfer_block(current_order)
                    if len(self.next_transfer_block) > 0 and len(self.active_transfers) == 0:
                        if self.trigger_autodrive_for_transfer_block(current_order):
                            self.generate_next_transfer_block(current_order)
                        return
            
            arrived_transfers = self.get_arrived_unfinished_transfers()
            
            self.activate_zones(arrived_transfers)
            self.update_local_transfers(current_order)    
            self.process_finished_transfers(current_order)

            if self.finish_order_if_done(current_order):
                return

            for transfer in arrived_transfers:
                self.get_logger().info(f'Transfer {transfer.index} of phone {transfer.phone_serial} has arrived at station {transfer.to_station}.')
                if not self.activate_station(current_order, transfer):
                    self.get_logger().error(f'Failed to activate station {transfer.to_station} for transfer {transfer.index} of phone {transfer.phone_serial}.')
                    transfer.approach = TransferType.APPROACH_LOCAL  # Report it as arrived again next tick, so the activation is retried
                    continue
                
            finished_transfers = [t for t in self.active_transfers if t.state == TransferType.DONE]
        
            if self.next_transfer_ready(current_order) and self.xbots_ready_for_autodrive():
                self.get_logger().info(f'Previous transfers of all xbots in block {self.last_transfer_index} for order {current_order.order_nr} are done.', throttle_duration_sec=2.0)
                self.active_transfers = [t for t in self.active_transfers if t not in finished_transfers]
                if self.trigger_autodrive_for_transfer_block(current_order):
                    self.generate_next_transfer_block(current_order)
                return
            
            
    def activate_zones(self, arrived_transfers: list[TransferType]) -> None:
        for transfer in arrived_transfers:
            if transfer.local:
                continue
            
            station_id = transfer.to_station
            zone_id = self.station_zones.get(station_id)
            if zone_id is not None:
                tries = 0
                while tries < 10:
                    try:
                        pmc.zone_fence_control(zone_id, pm.FENCEOPERATION.BUILD_FENCE)
                        self.fenced_zones.add(zone_id)
                        self.get_logger().info(f'Activated zone {zone_id} for station {station_id} after transfer {transfer.index} of phone {transfer.phone_serial}.')
                        break
                    except Exception as e:
                        tries += 1
                        self.get_logger().error(f'Error activating zone {zone_id} for station {station_id}: {e}. Retrying ({tries}/3).')
                        #Delay before retrying
                        time.sleep(.5)
            else:
                # Stations without operation_margins (e.g. the cover stations) have no zone by design
                self.get_logger().debug(f'Station {station_id} has no zone, no fence to build.')
                
    
    def xbots_ready_for_autodrive(self) -> bool:
        """MOVEALL autodriving may move every xbot out of the way, so the PMC rejects it (WRONGXBOTSTATE) while any xbot is not idle.

        Xbots inside a fenced station zone are left out: they are busy at their station (e.g. local moves between holes)
        and the fence keeps the autodriver out of the zone, so they should not hold up every other xbot's transfer.
        """
        fenced_xbots = {
            s.xbot_id for s in self.stations
            if s.xbot_id is not None and self.station_zones.get(s.station_id) in self.fenced_zones
        }
        # An xbot that was just sent a move counts as moving even while its status still says IDLE. Otherwise the next block
        # starts a few ticks after the last one, while those xbots drive, and the PMC rejects the fence removal and autodrive
        now = time.monotonic()
        self.commanded_xbots = {i: t for i, t in self.commanded_xbots.items() if now - t < self.COMMAND_SETTLE_TIME}
        not_idle = [
            x.xbot_id for x in self.xbots
            if (x.status != pm.XBOTSTATE.XBOT_IDLE or x.xbot_id in self.commanded_xbots) and x.xbot_id not in fenced_xbots
        ]
        if not_idle:
            self.get_logger().info(f'Waiting for xbots {not_idle} to become idle before the next autodrive.', throttle_duration_sec=2.0)
            return False
        return len(self.xbots) > 0

    def previous_transfer_of_xbot(self, order: OrderType, transfer: TransferType) -> TransferType | None:
        """The transfer this transfer's xbot did right before it in the plan, or None if it is the xbot's first."""
        previous = [t for t in order.plan if t.xbot_id == transfer.xbot_id and not t.local and t.index < transfer.index]
        return max(previous, key=lambda t: t.index) if previous else None

    def next_transfer_ready(self, order: OrderType) -> bool:
        """True when every xbot in the next block has finished its previous transfer, so it can move on.

        Checked per xbot against the plan, not against active_transfers: a transfer that finished while an earlier
        block was waiting is pruned from active_transfers, but its state stays DONE in the plan. Per xbot also covers
        a reused xbot, whose new phone has no from_station while the xbot is still unloading the previous phone.
        """
        if len(self.next_transfer_block) == 0:
            return False

        block_xbots = {t.xbot_id for t in self.next_transfer_block}
        waiting = []
        for transfer in self.next_transfer_block:
            previous = self.previous_transfer_of_xbot(order, transfer)
            if previous is not None and previous.state != TransferType.DONE:
                waiting.append(f'xbot {transfer.xbot_id} (phone {previous.phone_serial} at {previous.to_station})')

            # The target station must be free, held by an xbot that moves in this block, or held by an xbot that can be
            # pushed out of the way (station idle). Otherwise trigger_autodrive_for_transfer_block would skip the transfer
            # and it would never finish, so wait for the station instead
            target_station = next((s for s in self.stations if s.station_id == transfer.to_station), None)
            if target_station is None:
                continue
            
            
            occupant = target_station.xbot_id
            if occupant is None or occupant == transfer.xbot_id or occupant in block_xbots:
                continue
            
            target_station_xbot = next((x for x in self.xbots if x.xbot_id == target_station.xbot_id), None)
            
            if target_station_xbot != None and target_station_xbot.status != pm.XBOTSTATE.XBOT_IDLE:
                waiting.append(f'Xbots not idle')
            
            if self.station_in_use(target_station):
                waiting.append(f'station {target_station.station_id} (busy with xbot {occupant}, needed by xbot {transfer.xbot_id})')
                
        if waiting:
            self.get_logger().info(f'Block {self.last_transfer_index} is waiting for {", ".join(waiting)} to finish.', throttle_duration_sec=2.0)
            return False
        return True
    
    def quat_to_yaw(self, quat: Quaternion) -> float:
        """Convert a quaternion to a yaw angle in degrees."""
        siny_cosp = 2 * (quat.w * quat.z + quat.x * quat.y)
        cosy_cosp = 1 - 2 * (quat.y * quat.y + quat.z * quat.z)
        yaw_rad = np.arctan2(siny_cosp, cosy_cosp)
        return np.degrees(yaw_rad)    
            
    def xbot_status_callback(self, msg: XbotStatusArray) -> None:
        """Handle incoming XBOT status messages."""
        with self._lock:
            self.xbots = msg.xbots
            for xbot in msg.xbots:
                if xbot.status != pm.XBOTSTATE.XBOT_IDLE:
                    self.commanded_xbots.pop(xbot.xbot_id, None)  # The move shows in the status now, it takes over from here

    def load_and_match_processes(self):
        try:
            with open('/home/ws/install/flextrix_bringup/share/flextrix_bringup/config/processDescriptions.json', 'r') as f:
                
                data = json.load(f)
                loaded_processes = data['processes']
                
                for process in loaded_processes:
                    self.processes.append(ProcessType(
                        index=process['index'],
                        name=process['name'],
                        precededBy=process['precededBy']
                    ))
        except Exception as e:
            self.get_logger().error(f"Failed to load process descriptions: {e}")
        
        
    def parse_position(self, position_str: str, is_2d: bool = True) -> list[float]:
        """Parse a position string into a list of coordinates."""
        try:
            # Split the string into coordinate pairs
            coordinate_pairs = position_str.split(',')
            # Floats, so local offsets like the fuse positions can have decimals (e.g. "0,-26.25")
            if(len(coordinate_pairs) != 2 and is_2d):
                raise ValueError("Position string must contain exactly two coordinate pairs.")
            return list(map(float, coordinate_pairs))
        except Exception as e:
            self.get_logger().error(f"Failed to parse position string '{position_str}': {e}")
            return []
        
    def update_station_subscribers(self):
        #get list of topic names for stations
        topic_names = self.get_topic_names_and_types()
        station_topics = [name for name, types in topic_names if any(t == 'flextrix_msgs/msg/Station' for t in types)]
        
        #create subscribers for new station topics
        for topic in station_topics:
            if topic not in self.station_subscribers:
                self.get_logger().info(f'Subscribing to new station topic: {topic}')
                subscriber = self.create_subscription(
                    Station,
                    topic,
                    lambda msg, topic=topic: self.station_callback(msg, topic),  # The topic tells where the station's action lives
                    10,
                    callback_group=self.callback_group
                )
                with self._lock:
                    self.station_subscribers[topic] = subscriber
            
            if topic in self.station_subscribers and self.count_publishers(topic) == 0:
                self.get_logger().info(f'Unsubscribing from station topic with no publishers: {topic}')
                with self._lock:
                    self.destroy_subscription(self.station_subscribers[topic])
                    del self.station_subscribers[topic]
    
    def station_callback(self, msg: Station, topic: str):
        """Handle incoming station status messages."""
        # Under the lock, status messages arrive on several threads and could otherwise create two clients for one station
        generate_grid = False
        
        with self._lock:
            if msg.station_id not in self.station_clients:
                # A station publishes <namespace>/status and serves its ActivateStation action at <namespace>/cmd
                action_name = topic.rsplit('/', 1)[0] + '/cmd'
                self.get_logger().info(f'Creating action client for station {msg.station_id} on {action_name}')
                self.station_clients[msg.station_id] = ActionClient(self, ActivateStation, action_name, callback_group=self.callback_group)

            if len(msg.capacity_keys) != len(msg.capacity_values):
                self.get_logger().error(f'Station {msg.station_id} sent {len(msg.capacity_keys)} capacity keys but {len(msg.capacity_values)} values, ignoring its capacity')
                capacity = {}
            else:
                capacity = {int(key): int(value) for key, value in zip(msg.capacity_keys, msg.capacity_values)}
            
            if any(s.station_id == msg.station_id for s in self.stations):
                
                station_position = self.parse_position(msg.position)      
                global_station_position = ((np.array(station_position) - 1) * .240 + .120).tolist()
                            
                for i, station in enumerate(self.stations):
                    if station.station_id == msg.station_id:
                        self.stations[i].station_id=msg.station_id
                        self.stations[i].status=msg.status
                        self.stations[i].rotation=msg.rotation
                        self.stations[i].position=global_station_position
                        self.stations[i].supported_operations=[int(op) for op in msg.supported_operations]
                        self.stations[i].cycle_time=msg.cycle_time
                        self.stations[i].capacity=capacity
                        
                        break
            else:
                self.get_logger().info(f'Adding new station {msg.station_id} with status {msg.status}')
                
                station_position = self.parse_position(msg.position)      
                global_station_position = ((np.array(station_position) - 1) * .240 + .120).tolist()
                if(msg.operation_margins != ""):
                    margins = self.parse_position(msg.operation_margins, False)
                    
                    rotation_deg = msg.rotation
                    rotation_mat = np.array([[np.cos(np.radians(rotation_deg)), -np.sin(np.radians(rotation_deg))],
                                            [np.sin(np.radians(rotation_deg)),  np.cos(np.radians(rotation_deg))]])
                    
                    bl_margin_cor = rotation_mat @ np.array([(-60 - margins[3]) / 1000, (-60 - margins[2]) / 1000]) 
                    tr_margin_cor = rotation_mat @ np.array([(60 + margins[1]) / 1000, (60 + margins[0]) / 1000])
                    
                    self.get_logger().info(f'Station {msg.station_id} margins: {margins}, rotation: {rotation_deg} deg, bl_correction: {bl_margin_cor}, tr_correction: {tr_margin_cor}')
                    
                    # Rotation can swap which corner is lowest on an axis, so take min/max per axis for the zone bounds
                    corner_a = np.array(global_station_position) + bl_margin_cor
                    corner_b = np.array(global_station_position) + tr_margin_cor
                    global_bl_margin = np.minimum(corner_a, corner_b).tolist()
                    global_tr_margin = np.maximum(corner_a, corner_b).tolist()
                    
                    zone_id = 100-self.zone_id_offset
                    self.zone_id_offset += 1
                    
                    self.station_zones[msg.station_id] = zone_id
                    
                    pmc.define_zone(zone_id, global_bl_margin[0], global_bl_margin[1], global_tr_margin[0], global_tr_margin[1])
                    #pmc.zone_fence_control(zone_id, pm.FENCEOPERATION.BUILD_FENCE)
                if msg.no_go_fence != "":
                    self.add_no_go_fence(msg.station_id, msg.no_go_fence, global_station_position, msg.rotation)
                self.stations.append(
                    StationType(
                        station_id=msg.station_id,
                        status=msg.status,
                        position=global_station_position,
                        rotation=msg.rotation,
                        supported_operations=[int(op) for op in msg.supported_operations],
                        cycle_time=msg.cycle_time,
                        capacity=capacity
                    )
                )

                generate_grid = True

            self.tracker.record_station_status(msg.station_id, msg.status, msg.cycle_time)
                
        if generate_grid:
            self.generate_non_station_grid()
                
            
    
    def goal_callback(self, goal_request: NewOrder.Goal) -> GoalResponse:
        """Decide whether to accept an incoming order."""
        # TODO: validate the order (e.g. non-empty, unique order_nr)
        self.get_logger().info(f'Received order {goal_request.order.order_nr}')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        """Decide whether an order may be cancelled."""
        # TODO: only allow cancel while the order is still queued
        return CancelResponse.ACCEPT

            
    def execute_callback(self, goal_handle: ServerGoalHandle) -> NewOrder.Result:
        
        order_nr = goal_handle.request.order.order_nr
        production_id = uuid.uuid4().hex
        self.tracker.start_order(order_nr, goal_handle.request.order.phones, production_id)
        try:
            order: OrderType = OrderType(
                order_nr=order_nr,
                priority=goal_handle.request.order.is_priority,
                phones=[PhoneType(phone, self.processes) for phone in goal_handle.request.order.phones],
                production_id=production_id,
            )
            
            self.get_logger().info(f'Planning order {order.order_nr} with {len(order.phones)} phones.')
            order.create_plan(self.stations, [xbot.xbot_id for xbot in self.xbots])
        except (RuntimeError, ValueError) as e:
            # ValueError: unknown colour or not enough station capacity, RuntimeError: planning stalled
            self.get_logger().error(str(e))
            self.tracker.finish_order(production_id, False, str(e))
            goal_handle.abort()
            return self.fail(goal_handle, None, str(e))  # order may not exist if building it failed
        
        self.get_logger().info(f'Order {order.order_nr} plan created with {len(order.plan)} transfers.')
        self.get_logger().info(order.format_plan())

        with self._lock:
            self.orders.append(order)
        self.tracker.set_order_queued(production_id)
            
        return self.monitor_order(order.order_nr, goal_handle)
    
    
    def monitor_order(self, order_nr: int , goal_handle: ServerGoalHandle) -> NewOrder.Result:
        """Monitor the progress of an order and publish feedback."""

        
        with self._lock:
            order = next((o for o in self.orders if o.order_nr == order_nr), None)
            
        if order is None:
            return self.make_result(False, NewOrder.Result.FAILURE, f"Order {order_nr} not found.")
            
        
        # Keep reporting until every phone has left the queue and finished processing
        while len(order.queue) or len(order.processing):
            with self._lock:
                order = next((o for o in self.orders if o.order_nr == order_nr), None)
            
            if order is None:
                return self.make_result(False, NewOrder.Result.FAILURE, f"Order {order_nr} not found.")
            
            feedback = NewOrder.Feedback()
            feedback.status = order.status
            feedback.est_time = order.estimated_time
            feedback.queue = [p.serial_nr for p in order.queue]
            feedback.processing = [p.serial_nr for p in order.processing]
            feedback.finished = [p.serial_nr for p in order.finished]
            
            goal_handle.publish_feedback(feedback)
            
            self.get_logger().info(f'Order {order_nr} status: {order.status}, estimated time: {order.estimated_time:.1f}s, queue: {[p.serial_nr for p in order.queue]}, processing: {[p.serial_nr for p in order.processing]}, finished: {[p.serial_nr for p in order.finished]}', throttle_duration_sec=2.0)
            time.sleep(0.5)  # Adjust the sleep duration as needed for your application
            
        
        goal_handle.succeed()
        return self.make_result(True, NewOrder.Result.SUCCESS, f"Order {order_nr} completed successfully.")    
            

    def estimate_time(self, order: Order) -> int:
        """Placeholder: estimate remaining time for the order."""
        # TODO: implement estimation
        return 0

    def publish_feedback(self, goal_handle, status: int, est_time: float) -> None:
        feedback = NewOrder.Feedback()
        feedback.status = status
        feedback.est_time = max(0, min(127, round(est_time)))
        # TODO: fill queue/processing/finished once the planner tracks order state
        goal_handle.publish_feedback(feedback)

    def fail(self, goal_handle, order: Order, message: str) -> NewOrder.Result:
        # for orders in (self.queue, self.processing):
        #     if order in orders:
        #         orders.remove(order)
        # self.publish_feedback(goal_handle, NewOrder.Goal.FAILURE)
        # goal_handle.abort()
        # self.get_logger().error(message)
        # return self.make_result(False, NewOrder.Goal.FAILURE, message)
        return self.make_result(False, NewOrder.Result.FAILURE, message)

    @staticmethod
    def make_result(success: bool, code: int, message: str) -> NewOrder.Result:
        result = NewOrder.Result()
        result.success = success
        result.code = code
        result.message = message
        return result


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Planner()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.tracker.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
