#!/usr/bin/env python3
"""Station test: run a station's actions once on every mover and log the cycle times.

Run it with only the station nodes up. It talks to the PMC itself, so the planner and pmc_node must not be running:

    ros2 run flextrix_pmc station_tester --ros-args -p namespace:=fuse_station

The movers are lined up in the top left of the table before and after the test for manual inspection, then the node
shuts down. Rerun it for another cycle.
"""

import csv
import datetime
import itertools
import json
import math
import os
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.wait_for_message import wait_for_message

from flextrix_msgs.action import ActivateStation
from flextrix_msgs.msg import Station

from pmclib import pmc_commands as pmc
from pmclib import pmc_types as pm

from flextrix_pmc.planner import LINEAR_MAX_ACCELERATION, autodrive, read_flyway_centres, run_start_up_routine, wait_for_xbots

TABLE_CONFIG_PATH = '/home/ws/src/flextrix_description/config/pmc_config.xml'
FUSE_OFFSETS = ['0,26.25', '0,40']  # mm in station coordinates, the two fuse positions in the web GUI (FUSES in app.js)
MOVE_TIMEOUT = 60.0  # s
BOTTOM_COVERS = range(Station.MOUNT_BACK_BLACK, Station.MOUNT_BACK_YELLOW + 1)
TOP_COVERS = range(Station.MOUNT_FRONT_BLACK, Station.MOUNT_FRONT_YELLOW + 1)


def station_steps(namespace: str, supported: list[int]) -> list[tuple[int, str]]:
    """The (operation, offset) actions every mover gets at this station. An empty offset is the station centre."""
    if namespace.startswith('loading_unload_station'):
        # Every cover, a bottom and a top at a time, each set unloaded before the next one goes on
        bottoms = sorted(op for op in supported if op in BOTTOM_COVERS)
        tops = sorted(op for op in supported if op in TOP_COVERS)
        steps = []
        for bottom, top in itertools.zip_longest(bottoms, tops):
            steps += [(op, '') for op in (bottom, top) if op is not None]
            steps.append((Station.UNLOAD_PHONE, ''))
        return steps
    if namespace.startswith('fuse_station'):
        return [(Station.MOUNT_FUSE, offset) for offset in FUSE_OFFSETS]
    return [(op, '') for op in supported]


def station_centre(station: Station) -> list[float]:
    """Station.position is "x,y" counted in flyways from 1, the planner reads it the same way."""
    x, y = (float(v) for v in station.position.split(','))
    return [(x - 1) * 0.24 + 0.12, (y - 1) * 0.24 + 0.12]


def offset_position(station: Station, offset: str) -> list[float]:
    """Table position of an "x,y" offset in mm, station coordinates, rotated with the station like the planner does.

    Only the position follows the station rotation, the mover itself is not turned. An empty offset is the centre.
    """
    x, y = station_centre(station)
    if not offset:
        return [x, y]
    dx, dy = (float(v) / 1000 for v in offset.split(','))
    angle = math.radians(station.rotation)
    return [x + dx * math.cos(angle) - dy * math.sin(angle), y + dx * math.sin(angle) + dy * math.cos(angle)]


def at_position(xbot, target: list[float]) -> bool:
    return abs(xbot.x_pos - target[0]) < 0.002 and abs(xbot.y_pos - target[1]) < 0.002


def move_linear(xbot_id: int, target: list[float]) -> None:
    """Straight move at the station, from the centre to an offset or between offsets, and wait until it is there."""
    if not wait_for_xbots(lambda x: True, MOVE_TIMEOUT):
        raise RuntimeError(f'Movers not idle after {MOVE_TIMEOUT:.0f}s')
    pmc.linear_motion_si(2, xbot_id, pm.POSITIONMODE.ABSOLUTE, pm.LINEARPATHTYPE.DIRECT, float(target[0]),
                         float(target[1]), 0.0, 50.0, LINEAR_MAX_ACCELERATION, 0.0)
    if not wait_for_xbots(lambda x: x.xbot_id != xbot_id or at_position(x, target), MOVE_TIMEOUT):
        raise RuntimeError(f'Mover {xbot_id} did not reach {target} within {MOVE_TIMEOUT:.0f}s')


def drive(targets: dict[int, list[float]]) -> None:
    """Autodrive the movers to their targets and wait until they are there."""
    # Autodrive may move any mover out of the way, so the PMC only takes it while every mover is idle
    if not wait_for_xbots(lambda x: True, MOVE_TIMEOUT):
        raise RuntimeError(f'Movers not idle after {MOVE_TIMEOUT:.0f}s')
    autodrive(list(targets), [t[0] for t in targets.values()], [t[1] for t in targets.values()])
    # The position is checked too: a mover still reports IDLE for a moment right after the command
    if not wait_for_xbots(lambda x: x.xbot_id not in targets or at_position(x, targets[x.xbot_id]), MOVE_TIMEOUT):
        raise RuntimeError(f'Movers {list(targets)} did not reach their targets within {MOVE_TIMEOUT:.0f}s')


def line_up_cells(xbot_ids: list[int], stations: list[Station]) -> dict[int, list[float]]:
    """A cell in the top left of the table for every mover, in id order, off the stations' flyways.

    Cells are the planner's grid, four per flyway. The top row fills first from the left, then the one below it.
    """
    centres = [station_centre(s) for s in stations]
    cells = [
        [fx + dx, fy + dy]
        for fx, fy in read_flyway_centres(TABLE_CONFIG_PATH)
        if not any(abs(cx - fx) < 0.12 and abs(cy - fy) < 0.12 for cx, cy in centres)
        for dx in (-0.06, 0.06) for dy in (-0.06, 0.06)
    ]
    if len(cells) < len(xbot_ids):
        raise RuntimeError(f'Only {len(cells)} cells off the stations for {len(xbot_ids)} movers')
    cells.sort(key=lambda c: (-round(c[1], 3), c[0]))
    return dict(zip(sorted(xbot_ids), cells))


class StationTester(Node):

    def __init__(self) -> None:
        super().__init__('station_tester')
        self.declare_parameter('namespace', '')  # The station's readable namespace, as in /station/<namespace>/status
        self.declare_parameter('csv_path', '')  # Empty = /home/ws/tests/station_tests/<namespace>_<date>_<time>.csv
        self.namespace = self.get_parameter('namespace').value.strip('/')
        self.csv_path = self.get_parameter('csv_path').value or \
            f'/home/ws/tests/station_tests/{self.namespace}_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv'
        self.pmc_connected = False

    def read_stations(self) -> dict[str, Station]:
        """Latest status of every station by its namespace. The others are needed so no mover is lined up on them."""
        time.sleep(1.0)  # Let the ROS graph fill in
        stations = {}
        for topic, types in self.get_topic_names_and_types():
            if 'flextrix_msgs/msg/Station' in types:
                received, msg = wait_for_message(Station, self, topic, time_to_wait=2.0)
                if received:
                    stations[topic.removeprefix('/station/').removesuffix('/status')] = msg
        return stations

    def activate(self, client: ActionClient, operation: int) -> tuple[bool, float, str]:
        """Run one station action. The time runs from sending the goal to the result, like the KPI tracker counts it."""
        goal = ActivateStation.Goal(activate=True, parameters=json.dumps({'operation_index': operation}))
        start = time.monotonic()
        goal_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, goal_future)
        goal_handle = goal_future.result()
        if not goal_handle.accepted:
            return False, time.monotonic() - start, 'Goal rejected'
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        return result.success, time.monotonic() - start, result.message

    def run(self) -> None:
        stations = self.read_stations()
        station = stations.get(self.namespace)
        if station is None:
            raise RuntimeError(f'No status on /station/{self.namespace}/status. Stations: {", ".join(sorted(stations)) or "none"}')
        if station.status != Station.IDLE:
            raise RuntimeError(f'Station {self.namespace} is not IDLE (status {station.status})')
        client = ActionClient(self, ActivateStation, f'/station/{self.namespace}/cmd')
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f'No action server on /station/{self.namespace}/cmd')

        steps = station_steps(self.namespace, [int(op) for op in station.supported_operations])
        centre = station_centre(station)
        self.get_logger().info(f'Testing {self.namespace}: operations {[op for op, _ in steps]} on every mover, '
                               f'configured cycle time {station.cycle_time:.2f}s')

        self.pmc_connected = True
        if not run_start_up_routine(TABLE_CONFIG_PATH):
            raise RuntimeError('PMC start-up failed')
        xbot_ids = [x.xbot_id for x in pmc.get_all_xbot_info(pm.ALLXBOTSFEEDBACKOPTION.POSITION).all_xbot_info_list]
        cells = line_up_cells(xbot_ids, list(stations.values()))
        drive(cells)
        self.get_logger().info('Movers lined up for inspection, starting the test')

        os.makedirs(os.path.dirname(os.path.abspath(self.csv_path)), exist_ok=True)
        with open(self.csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['timestamp', 'namespace', 'xbot_id', 'operation_index', 'offset_mm', 'success', 'cycle_time_s', 'message'])
            for xbot_id in sorted(cells):
                drive({xbot_id: centre})
                position = centre
                for operation, offset in steps:
                    target = offset_position(station, offset)
                    if target != position:
                        move_linear(xbot_id, target)
                        position = target
                    success, seconds, message = self.activate(client, operation)
                    log = self.get_logger().info if success else self.get_logger().error
                    log(f'Mover {xbot_id}, operation {operation}{f" at {offset}" if offset else ""}: {seconds:.2f}s, {message}')
                    writer.writerow([datetime.datetime.now().isoformat(timespec='seconds'), self.namespace, xbot_id,
                                     operation, offset, success, round(seconds, 3), message])
                    f.flush()
                drive(cells)  # Back in line, the others too if the autodrive pushed them aside

        self.get_logger().info(f'Done, movers lined up for inspection. Cycle times saved to {self.csv_path}')


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = StationTester()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        node.get_logger().warning('Interrupted')
    except Exception as e:
        node.get_logger().error(f'Station test stopped: {e}')
    finally:
        if node.pmc_connected:
            for command in (lambda: pmc.stop_motion(0), pmc.release_mastership):
                try:
                    command()
                except Exception:
                    pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
