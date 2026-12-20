#!/usr/bin/env python3
import json
import math
import time
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from pilot_navigation import STATION_BOARD_RADIUS_M, build_fleet_stations, intercept_seconds


@dataclass
class BoatMission:
    boat_id: str
    station_x: float
    station_y: float
    station_yaw: float
    outbound_direction: str = ''
    captains_onboard: int = 1
    max_captains: int = 2
    state: str = 'IDLE'  # IDLE, APPROACHING, TRANSFERRING, DEPARTING, RETURNING, RELOADING
    mission_type: str = 'NONE'  # BOARD_CAPTAIN (drop onto ship), DISEMBARK_CAPTAIN (pick up from ship), SHORE_PICKUP
    target_ship_id: str | None = None
    dock_side: str = 'port_dock'
    approach_start_time: float = 0.0
    best_approach_dist: float = math.inf
    last_progress_time: float = 0.0
    transfer_start_time: float = 0.0
    depart_start_time: float = 0.0
    reload_start_time: float = 0.0


class MissionPlannerNode(Node):
    """Assign outbound deliveries and recover pilots from tracked ships."""

    def __init__(self):
        super().__init__('mission_planner_node')

        self.declare_parameter('fleet_ids', ['pilot_boat_1', 'pilot_boat_2'])
        self.declare_parameter('transfer_dwell_real_sec', 4.0)
        self.declare_parameter('depart_clear_real_sec', 3.0)
        self.declare_parameter('shore_reload_real_sec', 3.5)
        self.declare_parameter('min_remaining_route_m', 1800.0)
        self.declare_parameter('pickup_window_m', 6500.0)
        self.declare_parameter('transit_midpoint_m', 9500.0)
        self.declare_parameter('approach_stall_timeout_sec', 18.0)

        self.fleet_ids = list(self.get_parameter('fleet_ids').value)
        self.transfer_dwell_sec = float(
            self.get_parameter('transfer_dwell_real_sec').value
        )
        self.depart_clear_sec = float(
            self.get_parameter('depart_clear_real_sec').value
        )
        self.shore_reload_sec = float(
            self.get_parameter('shore_reload_real_sec').value
        )
        self.min_remaining_m = float(
            self.get_parameter('min_remaining_route_m').value
        )
        self.pickup_window_m = float(self.get_parameter('pickup_window_m').value)
        self.transit_midpoint_m = float(
            self.get_parameter('transit_midpoint_m').value
        )
        self.approach_stall_timeout_sec = float(
            self.get_parameter('approach_stall_timeout_sec').value
        )

        stations = build_fleet_stations(self.fleet_ids)
        self.missions = {
            boat_id: BoatMission(
                boat_id,
                station.x,
                station.y,
                station.yaw,
                station.outbound_direction,
            )
            for boat_id, station in stations.items()
        }

        self.boarded_ships: set[str] = set()
        self.ships_with_captain: set[str] = set()
        self.completed_boardings = 0
        self.completed_disembarkations = 0
        self.world_state: dict = {}
        self.docking_status: dict = {}

        self.create_subscription(String, '/mapping/world_state', self._world_cb, 10)
        self.create_subscription(String, '/controller/docking_status', self._docking_cb, 10)
        self.assign_pub = self.create_publisher(String, '/planner/assignments', 10)
        self.timer = self.create_timer(0.1, self._plan_step)

        self.get_logger().info(
            'MissionPlannerNode active (Finite-Captain Conservation Mode)'
        )

    def _world_cb(self, msg: String):
        try:
            self.world_state = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _docking_cb(self, msg: String):
        try:
            self.docking_status = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _docking_confirmed(self, mission, now):
        report = self.docking_status.get(mission.boat_id, {})
        return (
            report.get('target_ship_id') == mission.target_ship_id
            and report.get('mission_type') == mission.mission_type
            and report.get('ready', False)
            and 0.0 <= now - report.get('sample_time', 0.0) < 0.35
        )

    def _select_best_ship(self, mission, boat, cargo_ships, reserved_ids):
        best = (math.inf, math.inf)
        choice = None, 'starboard_dock', 'NONE'
        start = (float(boat['x']), float(boat['y']))
        scale = float(self.world_state.get('time_scale', 10.0))

        for ship in cargo_ships:
            sid = ship['id']
            if sid in reserved_ids:
                continue
            remaining = float(ship['remaining_m'])
            if remaining < self.min_remaining_m:
                continue

            if (
                mission.captains_onboard > 0
                and sid not in self.boarded_ships
                and ship.get('needs_pilot', True)
                and float(ship['progress_m']) < self.transit_midpoint_m
            ):
                need = 'BOARD_CAPTAIN'
                priority = 1
            elif (
                mission.captains_onboard < mission.max_captains
                and sid in self.ships_with_captain
                and remaining <= self.pickup_window_m
            ):
                need = 'DISEMBARK_CAPTAIN'
                priority = 0
            else:
                continue

            # Both lanes in the current world have the other lane to port.
            dock = ship['starboard_dock']
            yaw = float(ship['yaw'])
            speed = float(ship['speed'])
            ux, uy = math.cos(yaw), math.sin(yaw)
            stern = (float(dock['x']) - 110.0 * ux, float(dock['y']) - 110.0 * uy)
            eta = intercept_seconds(start, stern, speed * ux, speed * uy, 11.0 * scale)
            # Reserve time for the stern approach, alignment and the transfer itself.
            if speed * (eta + self.transfer_dwell_sec + 12.0) >= remaining:
                continue

            if (priority, eta) < best:
                best = (priority, eta)
                choice = ship, 'starboard_dock', need

        return choice

    def _plan_step(self):
        if not self.world_state:
            return

        now = time.monotonic()
        boats_by_id = {
            b['id']: b for b in self.world_state.get('pilot_boats', [])
        }
        ships_by_id = {
            s['id']: s for s in self.world_state.get('cargo_ships', [])
        }
        cargo_list = list(ships_by_id.values())
        self.ships_with_captain.intersection_update(ships_by_id)
        self.boarded_ships.intersection_update(ships_by_id)

        reserved_ids = {
            m.target_ship_id
            for m in self.missions.values()
            if m.target_ship_id is not None
        }

        for bid, mission in self.missions.items():
            boat = boats_by_id.get(bid)
            if boat is None:
                continue

            bx, by = float(boat['x']), float(boat['y'])
            scale = max(0.1, float(self.world_state.get('time_scale', 10.0)))
            heading_error = math.remainder(float(boat['yaw']) - mission.station_yaw, math.tau)
            stopped_at_station = (
                math.hypot(mission.station_x - bx, mission.station_y - by) <= STATION_BOARD_RADIUS_M
                and abs(heading_error) <= math.radians(4.0)
                and abs(float(boat['speed'])) / scale <= 0.2
                and abs(float(boat['yaw_rate'])) / scale <= math.radians(2.0)
                and 0.0 <= now - float(boat.get('sample_time', 0.0)) < 0.35
            )

            # Abort if target vessel exited the channel
            if (
                mission.target_ship_id is not None
                and mission.target_ship_id not in ships_by_id
            ):
                self.get_logger().info(
                    f'[{bid}] Target {mission.target_ship_id} left channel -> RETURNING'
                )
                mission.target_ship_id = None
                mission.mission_type = 'NONE'
                mission.state = 'RETURNING'

            if mission.state == 'IDLE':
                ship, side, need = self._select_best_ship(
                    mission, boat, cargo_list, reserved_ids
                )
                if ship is not None:
                    mission.target_ship_id = ship['id']
                    mission.dock_side = side
                    mission.mission_type = need
                    mission.state = 'APPROACHING'
                    mission.approach_start_time = now
                    mission.last_progress_time = now
                    mission.best_approach_dist = math.hypot(
                        float(ship['x']) - bx, float(ship['y']) - by
                    )
                    reserved_ids.add(ship['id'])
                    self.get_logger().info(
                        f'[{bid} | captains={mission.captains_onboard}] '
                        f'Assigned {need} on {ship["id"]} ({side})'
                    )
                elif mission.captains_onboard == 0:
                    # Must return to shore pier to pick up a captain from land
                    mission.mission_type = 'SHORE_PICKUP'
                    mission.state = 'RETURNING'
                    self.get_logger().info(
                        f'[{bid} | captains=0] No captains onboard -> Returning to shore pier to pick up captain'
                    )

            elif mission.state == 'APPROACHING':
                target = ships_by_id.get(mission.target_ship_id)
                if target is not None:
                    dist = math.hypot(float(target['x']) - bx, float(target['y']) - by)
                    if dist + 25.0 < mission.best_approach_dist:
                        mission.best_approach_dist = dist
                        mission.last_progress_time = now
                    elif now - mission.last_progress_time >= self.approach_stall_timeout_sec:
                        self.get_logger().warn(
                            f'[{bid}] Approach to {mission.target_ship_id} stalled -> Releasing lock'
                        )
                        reserved_ids.discard(mission.target_ship_id)
                        mission.target_ship_id = None
                        mission.mission_type = 'NONE'
                        mission.state = 'RETURNING'
                        continue

                if self._docking_confirmed(mission, now):
                    mission.state = 'TRANSFERRING'
                    mission.transfer_start_time = now
                    self.get_logger().info(f'[{bid}] Alongside {mission.target_ship_id} -> TRANSFERRING')

            elif mission.state == 'TRANSFERRING':
                if not self._docking_confirmed(mission, now):
                    mission.state = 'APPROACHING'
                    mission.transfer_start_time = 0.0
                    mission.last_progress_time = now
                elif now - mission.transfer_start_time >= self.transfer_dwell_sec:
                    finished_id = mission.target_ship_id
                    if mission.mission_type == 'BOARD_CAPTAIN':
                        self.boarded_ships.add(finished_id)
                        self.ships_with_captain.add(finished_id)
                        mission.captains_onboard -= 1
                        self.completed_boardings += 1
                    elif mission.mission_type == 'DISEMBARK_CAPTAIN':
                        self.ships_with_captain.remove(finished_id)
                        mission.captains_onboard += 1
                        self.completed_disembarkations += 1

                    mission.state = 'DEPARTING'
                    mission.depart_start_time = now
                    self.get_logger().info(
                        f'[{bid}] {mission.mission_type} complete on {finished_id} | '
                        f'Captains onboard={mission.captains_onboard} -> DEPARTING'
                    )

            elif mission.state == 'DEPARTING':
                if (now - mission.depart_start_time) >= self.depart_clear_sec:
                    mission.target_ship_id = None
                    mission.mission_type = (
                        'SHORE_PICKUP' if mission.captains_onboard == 0 else 'NONE'
                    )
                    mission.state = 'RETURNING'

            elif mission.state == 'RETURNING':
                ship, side, need = self._select_best_ship(
                    mission, boat, cargo_list, reserved_ids
                )
                if ship is not None:
                    mission.target_ship_id = ship['id']
                    mission.dock_side = side
                    mission.mission_type = need
                    mission.state = 'APPROACHING'
                    mission.approach_start_time = now
                    mission.last_progress_time = now
                    mission.best_approach_dist = math.hypot(
                        float(ship['x']) - bx, float(ship['y']) - by
                    )
                    reserved_ids.add(ship['id'])
                    self.get_logger().info(
                        f'[{bid} | captains={mission.captains_onboard}] '
                        f'Intercepting {ship["id"]} for {need}'
                    )
                    continue

                if stopped_at_station:
                    if mission.captains_onboard == 0:
                        mission.state = 'RELOADING'
                        mission.reload_start_time = now
                        self.get_logger().info(
                            f'[{bid}] Arrived at shore station -> Picking up captain from land...'
                        )
                    else:
                        mission.mission_type = 'NONE'
                        mission.state = 'IDLE'
                        self.get_logger().info(
                            f'[{bid} | captains={mission.captains_onboard}] On station -> IDLE'
                        )

            elif mission.state == 'RELOADING':
                if not stopped_at_station:
                    mission.state = 'RETURNING'
                elif now - mission.reload_start_time >= self.shore_reload_sec:
                    mission.captains_onboard = 1
                    mission.mission_type = 'NONE'
                    mission.state = 'IDLE'
                    self.get_logger().info(
                        f'[{bid}] Shore captain embarked (captains=1) -> Ready (IDLE)'
                    )

        assignments = {}
        for bid, m in self.missions.items():
            target_ship = (
                ships_by_id.get(m.target_ship_id) if m.target_ship_id else None
            )
            assignments[bid] = {
                'boat_id': bid,
                'state': m.state,
                'mission_type': m.mission_type,
                'captains_onboard': m.captains_onboard,
                'target_ship_id': m.target_ship_id,
                'dock_side': m.dock_side,
                'target_ship': target_ship,
                'station': {
                    'x': m.station_x,
                    'y': m.station_y,
                    'yaw': m.station_yaw,
                },
            }

        out = String()
        out.data = json.dumps({
            'completed_boardings': self.completed_boardings,
            'completed_disembarkations': self.completed_disembarkations,
            'serviced_count': self.completed_boardings,
            'ships_with_captain': sorted(self.ships_with_captain),
            'assignments': assignments,
        })
        self.assign_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = MissionPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()