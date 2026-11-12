#!/usr/bin/env python3

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.action.server import ServerGoalHandle
from flextrix_msgs.msg import Order, Station, Phone, XbotStatusArray
from flextrix_msgs.action import ActivateStation, NewOrder

from pmclib import pmc_commands as pmc
from pmclib import pmc_types as pm

import numpy as np

import copy
import datetime
import time
import json
import threading

def run_start_up_routine(withMasterShip = True) -> bool:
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

        # all parts passed, return success
        return True


class StationType:
    """Represents a station in the system."""
    
    def __init__(self, station_id: str, status: int, position: list[int], supported_operations: list[int], cycle_time: float, capacity: dict[int, int] | None = None):
        self.station_id = station_id
        self.status = status
        self.position = position
        self.supported_operations = supported_operations
        self.cycle_time = cycle_time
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
            new_laser_process = new_process(Station.LASER)
            new_laser_process.parameters['pos'] = hole
            new_laser_process.id = f"{self.serial_nr}_laser_{hole}"
            processes.append(new_laser_process)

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
    
    def __init__(self, index: int, phone_serial: int, process_id: int, xbot_id: int, from_station = None, to_station = None, local = False):
        self.index = index  # Will be set when the transfer is added to an order's plan
        self.xbot_id = xbot_id
        self.process_id = process_id
        self.phone_serial = phone_serial
        self.from_station = from_station
        self.to_station = to_station
        self.state = TransferType.NOT_STARTED
        self.local = local
    
  
class OrderType:
    """Represents an order in the system."""
    
    def __init__(self, order_nr: int, priority: bool, phones: list[PhoneType]):
        self.order_nr = order_nr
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
                    
                    processes_added.append(next_process.index)
                    processes_added.extend(map(lambda p: p.index, local_processes))
                    
                    if chosen_station["capacity"].get(process_index, -1) != -1:
                        chosen_station["capacity"][process_index] -= 1 + len(local_processes)
                    
                    transfer = TransferType(
                        index=transfer_index,
                        phone_serial=phone["phone"].serial_nr,
                        process_id=process_id,
                        xbot_id=phone["xbot_id"],
                        from_station=previous_station["station"].station_id if previous_station is not None else None,
                        to_station=chosen_station["station"].station_id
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
        
        print(f"Plan created for order {self.order_nr} with {len(self.plan)} transfers.")
        
            
    
    def format_plan(self) -> str:
        """Readable plan, one line per transfer, grouped by step."""
        lines = [f"Plan for order {self.order_nr} ({len(self.plan)} transfers):"]
        for transfer in self.plan:
            if transfer.local:
                route = "at same station (local)"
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

    def __init__(self) -> None:
        super().__init__('planner')
        
        self._lock = threading.Lock()
        
        run_start_up_routine()
        
        self.executing = False
        
        self.orders: list[OrderType] = []
               
        self.stations: list[StationType] = []
        self.processes: list[ProcessType] = [] 
        
        self.station_zones: dict[str, int] = {}  # station_id -> zone number
        self.zone_id_offset = 0
        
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
        
        self.xbots = []
        
        self.last_transfer_index = -1
        
        self.local_transfers = []
        self.active_transfers = []
        self.next_transfer_block = []
        
        self.station_subscribers = {}
        self.station_clients: dict[str, ActionClient] = {}  # station_id -> ActivateStation client
        self.station_updates_timer = self.create_timer(1.0, self.update_station_subscribers, callback_group=self.callback_group)
        
        self.exectuion_loop = self.create_timer(0.1, self.exectution_loop)
        self.get_logger().info('Planner node has been started.')
        
    
    def generate_next_transfer_block(self,  current_order: OrderType) -> None:
        """Generate the next block of transfers for the current order."""
        
        self.get_logger().info(f'Generating next transfer block for order {current_order.order_nr} after transfer index {self.last_transfer_index}.')
        
        next_transfer_index = next((t.index for t in current_order.plan if t.index > self.last_transfer_index), None)
                    
        if next_transfer_index is None:
            self.get_logger().info(f'Order {current_order.order_nr} has completed all transfers.')
            self.orders.pop(0)
            self.last_transfer_index = -1
            return 
        
        self.next_transfer_block = [t for t in current_order.plan if t.index == next_transfer_index]
        self.local_transfers = []
        
        for transfer in self.next_transfer_block:
            if transfer.local:
                local_transfer = list(filter(lambda t: t.index == transfer.index and not t.local, self.next_transfer_block))
                self.local_transfers.append(local_transfer)
                for local in local_transfer:
                    self.next_transfer_block.remove(local)
                    
        self.last_transfer_index = next_transfer_index
        
        self.get_logger().info(f'Next transfer block for order {current_order.order_nr} has {len(self.next_transfer_block)} transfers (including {len(self.local_transfers)} local transfers).')
        for transfer in self.next_transfer_block:
            self.get_logger().info(f'  Transfer {transfer.index}: phone {transfer.phone_serial}, process {transfer.process_id}, xbot {transfer.xbot_id}, from {transfer.from_station} to {transfer.to_station}, local: {transfer.local}')
    
        
                    
    def update_new_phones_state(self, current_order) -> None:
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
            
    def trigger_autodrive_for_transfer_block(self, current_order: OrderType) -> None:
        """Trigger autodriver for the current transfer block."""
        
        xbot_ids = []
        target_x_positions = []
        target_y_positions = []
        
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
            if(target_station is None):
                self.get_logger().error(f'Target station {transfer.to_station} not found for transfer of phone {phone.serial_nr} in order {current_order.order_nr}.')
                continue
            
            # Station positions are 1-based flyway cells, each flyway is 0.240 m with its centre 0.120 m in from the corner.
            # The local position (e.g. a hole) is an offset in mm from that centre
            target_table_position = (np.array(target_station.position) + np.array(local_postion) / 1000).tolist()
            
            xbot_ids.append(transfer.xbot_id)
            target_x_positions.append(target_table_position[0])
            target_y_positions.append(target_table_position[1])
            
            transfer.state = TransferType.MOVING
            
            self.active_transfers.append(transfer)
            self.update_new_phones_state(current_order)
            
        
        self.get_logger().info(f'Triggering autodriver for {len(xbot_ids)} xbots in order {current_order.order_nr}.')
        for i, xbot_id in enumerate(xbot_ids):
            self.get_logger().info(f'  XBOT {xbot_id}: target position ({target_x_positions[i]:.3f}, {target_y_positions[i]:.3f})')
        
        
        pmc.auto_driving_motion_si(len(xbot_ids), pm.ASYNCOPTIONS.MOVEALL, xbot_ids, target_x_positions, target_y_positions, False)
        
            
    def activate_station(self, transfer: TransferType, station_id: str | None = None) -> bool:
        """Ask a station to run a process, without blocking.

        Uses the transfer's target station unless station_id is given (local transfers have no to_station).
        The transfer goes to PROCESSING when the station accepts the goal and DONE when it succeeds.
        Returns False if the goal could not be sent.
        """
        station_id = station_id if station_id is not None else transfer.to_station

        client = self.station_clients.get(station_id)
        if client is None:
            self.get_logger().error(f'No action client for station {station_id}.')
            return False
        if not client.server_is_ready():
            self.get_logger().error(f'Action server of station {station_id} is not available.')
            return False

        goal = ActivateStation.Goal()
        goal.activate = True

        self.get_logger().info(f'Activating station {station_id}')
        future = client.send_goal_async(goal)
        future.add_done_callback(lambda f: self.station_goal_response_callback(f, transfer, station_id))
        return True

    def station_goal_response_callback(self, future, transfer: TransferType, station_id: str) -> None:
        """Station accepted or rejected the goal."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'Station {station_id} rejected {transfer.process_id}.')
            return

        with self._lock:
            transfer.state = TransferType.PROCESSING
        goal_handle.get_result_async().add_done_callback(lambda f: self.station_result_callback(f, transfer, station_id))

    def station_result_callback(self, future, transfer: TransferType, station_id: str) -> None:
        """Station finished the process."""
        result = future.result().result
        if not result.success:
            self.get_logger().error(f'Station {station_id} failed {transfer.process_id}: {result.message} (code {result.code})')
            return

        with self._lock:
            transfer.state = TransferType.DONE
        self.get_logger().info(f'Station {station_id} finished {transfer.process_id}: {result.message}')

    def update_local_transfers(self) -> None:
        pass
    
    def get_arrived_unfinished_transfers(self) -> list[TransferType]:
        """Return a list of transfers that have arrived at their target station but are not yet done."""
        arrived_transfers = []
        for transfer in self.active_transfers:
            if transfer.state == TransferType.MOVING:
                xbot_status = next((x for x in self.xbots if x.xbot_id == transfer.xbot_id), None)
                if xbot_status is None:
                    self.get_logger().error(f'No status for xbot {transfer.xbot_id}.')
                    continue
                if xbot_status.status == pm.XBOTSTATE.XBOT_IDLE:
                    arrived_transfers.append(transfer)
        return arrived_transfers
        
        
    def exectution_loop(self) -> None:
        """Main loop for executing orders and monitoring their progress."""
        with self._lock:
            if len(self.orders) == 0:
                return
            
            current_order = self.orders[0]
            
            if(current_order.status == NewOrder.Feedback.QUEUED):
                current_order.status = NewOrder.Feedback.EXECUTING
                
            if(current_order.status != NewOrder.Feedback.EXECUTING):
                return
            
            if len(self.next_transfer_block) == 0:
                    self.generate_next_transfer_block(current_order)
                    if len(self.next_transfer_block) > 0 and len(self.active_transfers) == 0:
                        self.trigger_autodrive_for_transfer_block(current_order)
                        return
            
    
            arrived_transfers = self.get_arrived_unfinished_transfers()
            
            self.get_logger().info(f'Found {len(arrived_transfers)} arrived transfers for order {current_order.order_nr}.')

            
                        
            
            
    def xbot_status_callback(self, msg: XbotStatusArray) -> None:
        """Handle incoming XBOT status messages."""
        with self._lock:
            self.xbots = msg.xbots
        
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
        
        
    def parse_position(self, position_str: str, is_2d: bool = True) -> list[int]:
        """Parse a position string into a list of coordinates."""
        try:
            # Split the string into coordinate pairs
            coordinate_pairs = position_str.split(',')
            # Convert each pair into a list of integers
            if(len(coordinate_pairs) != 2 and is_2d):
                raise ValueError("Position string must contain exactly two coordinate pairs.")
            return list(map(int, coordinate_pairs))
        except Exception as e:
            self.get_logger().error(f"Failed to parse position string '{position_str}': {e}")
            return []
        
    def update_station_subscribers(self):
        #get list of topic names for stations
        topic_names = self.get_topic_names_and_types()
        station_topics = [name for name, types in topic_names if any(t.startswith('flextrix_msgs/msg/Station') for t in types)]
        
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
    
    def station_callback(self, msg: Station, topic: str):
        """Handle incoming station status messages."""
        # Under the lock, status messages arrive on several threads and could otherwise create two clients for one station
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
                    self.stations[i] = StationType(
                        station_id=msg.station_id,
                        status=msg.status,
                        position=global_station_position,
                        supported_operations=[int(op) for op in msg.supported_operations],
                        cycle_time=msg.cycle_time,
                        capacity=capacity
                    )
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
                
                pmc.define_zone(zone_id, global_bl_margin[0], global_bl_margin[1], global_tr_margin[0], global_tr_margin[1])
                pmc.zone_fence_control(zone_id, pm.FENCEOPERATION.BUILD_FENCE)
            self.stations.append(
                StationType(
                    station_id=msg.station_id,
                    status=msg.status,
                    position=global_station_position,
                    supported_operations=[int(op) for op in msg.supported_operations],
                    cycle_time=msg.cycle_time,
                    capacity=capacity
                )
            )
            
            
    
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
        try:
            order: OrderType = OrderType(
                order_nr=order_nr,
                priority=goal_handle.request.order.is_priority,
                phones=[PhoneType(phone, self.processes) for phone in goal_handle.request.order.phones]
            )
            
            self.get_logger().info(f'Planning order {order.order_nr} with {len(order.phones)} phones.')
            order.create_plan(self.stations, [xbot.xbot_id for xbot in self.xbots])
        except (RuntimeError, ValueError) as e:
            # ValueError: unknown colour or not enough station capacity, RuntimeError: planning stalled
            self.get_logger().error(str(e))
            goal_handle.abort()
            return self.fail(goal_handle, None, str(e))  # order may not exist if building it failed
        
        self.get_logger().info(f'Order {order.order_nr} plan created with {len(order.plan)} transfers.')
        self.get_logger().info(order.format_plan())

        with self._lock:
            self.orders.append(order)
            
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
            
            time.sleep(0.5)  # Adjust the sleep duration as needed for your application
            
        
        goal_handle.succeed()
        return self.make_result(True, NewOrder.Result.SUCCESS, f"Order {order_nr} completed successfully.")    
            
               
        
    def plan_order(self, order: Order):
        """Placeholder: compute a plan (station sequence / mover routes) for the order."""
        # TODO: implement planning
        return []

    def execute_plan(self, plan, goal_handle) -> bool:
        """Placeholder: execute the plan, publishing feedback along the way."""
        # TODO: implement execution, check goal_handle.is_cancel_requested between steps
        return True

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
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
