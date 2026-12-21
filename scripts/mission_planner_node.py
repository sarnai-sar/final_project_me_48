#!/usr/bin/env python3
import json
import math
import time
from dataclasses import dataclass, field
from collections import Counter

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from approach_progress import INTERCEPT, ALIGN, DOCK, ProgressWatch
from run_events import RunEvents

from pilot_navigation import station_capture_contains, build_fleet_stations, intercept_seconds


@dataclass
class BoatMission:
    boat_id: str
    station_x: float
    station_y: float
    station_yaw: float
    outbound_direction: str = ''
    captains_onboard: int = 1
    max_captains: int = 2
    state: str = 'IDLE'  # IDLE, APPROACHING, TRANSFERRING, DEPARTING, RETURNING, STATION_LOCKING, RELOADING
    mission_type: str = 'NONE'  # BOARD_CAPTAIN (drop onto ship), DISEMBARK_CAPTAIN (pick up from ship), SHORE_PICKUP
    target_ship_id: str | None = None
    dock_side: str = 'port_dock'
    approach_start_time: float = 0.0
    attempt_id: int = 0
    progress: ProgressWatch = field(default_factory=ProgressWatch)
    last_report_time: float = 0.0
    transfer_start_time: float = 0.0
    depart_start_time: float = 0.0
    reload_start_time: float = 0.0
    station_lock_id: int = 0
    last_lock_notice: float = 0.0


class MissionPlannerNode(Node):
    """Assign outbound deliveries and recover pilots from tracked ships."""

    def __init__(self):
        super().__init__('mission_planner_node')
        self.events = RunEvents('mission_planner_node')
        self.counters = Counter()
        self.attempt_serial = 0
        # (boat, ship, mission) -> (failed attempts, retry eligible monotonic timestamp)
        self.retry_history = {}
        self.get_logger().info(f'Event log: {self.events.path or self.events.error}')

        self.declare_parameter('fleet_ids', ['pilot_boat_1', 'pilot_boat_2'])
        self.declare_parameter('transfer_dwell_real_sec', 4.0)
        self.declare_parameter('depart_clear_real_sec', 3.0)
        self.declare_parameter('shore_reload_real_sec', 3.5)
        self.declare_parameter('min_remaining_route_m', 1800.0)
        self.declare_parameter('pickup_window_m', 6500.0)
        # Permit an early intercept, not an early transfer.
        self.declare_parameter('recovery_lookahead_m', 2000.0)
        self.declare_parameter('transit_midpoint_m', 9500.0)
        self.declare_parameter('approach_stall_timeout_sec', 20.0)
        self.declare_parameter('intercept_stall_timeout_sec', 30.0)
        self.declare_parameter('align_stall_timeout_sec', 25.0)
        self.declare_parameter('attempt_timeout_sec', 180.0)
        self.declare_parameter('retry_cooldown_sec', 20.0)
        self.declare_parameter('max_failed_attempts_per_pair', 3)
        self.declare_parameter('report_timeout_sec', 8.0)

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
        self.recovery_lookahead_m = max(0.0, float(
            self.get_parameter('recovery_lookahead_m').value
        ))
        self.transit_midpoint_m = float(
            self.get_parameter('transit_midpoint_m').value
        )
        self.approach_stall_timeout_sec = float(
            self.get_parameter('approach_stall_timeout_sec').value
        )

        self.phase_timeouts = {
            INTERCEPT: float(self.get_parameter('intercept_stall_timeout_sec').value),
            'STATION_EXIT': float(self.get_parameter('intercept_stall_timeout_sec').value),
            ALIGN: float(self.get_parameter('align_stall_timeout_sec').value),
            DOCK: self.approach_stall_timeout_sec,
        }
        self.attempt_timeout_sec = float(self.get_parameter('attempt_timeout_sec').value)
        self.retry_cooldown_sec = float(self.get_parameter('retry_cooldown_sec').value)
        self.max_failed_attempts = int(self.get_parameter('max_failed_attempts_per_pair').value)
        self.report_timeout_sec = float(self.get_parameter('report_timeout_sec').value)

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
        self.disembarked_ships: set[str] = set()
        self.ships_with_captain: set[str] = set()
        self.completed_boardings = 0
        self.completed_disembarkations = 0
        self.world_state: dict = {}
        self.docking_status: dict = {}
        self.hold_status: dict = {}

        self.create_subscription(String, '/mapping/world_state', self._world_cb, 10)
        self.create_subscription(String, '/controller/docking_status', self._docking_cb, 10)
        self.create_subscription(String, '/physics/station_hold', self._hold_cb, 10)
        self.assign_pub = self.create_publisher(String, '/planner/assignments', 10)
        self.timer = self.create_timer(0.1, self._plan_step)

        self.events.emit(
            'mission_policy_config', policy='recovery_first_deadline_slack',
            pickup_window_m=self.pickup_window_m,
            recovery_lookahead_m=self.recovery_lookahead_m,
            min_remaining_route_m=self.min_remaining_m,
            preempt_active_missions=False,
        )
        self.get_logger().info(
            'MissionPlannerNode active (B0 Recovery-First + Deadline Slack + Lookahead)'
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

    def _hold_cb(self, msg: String):
        try:
            self.hold_status = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _confirmed_station_lock(self, mission, now):
        report = self.hold_status.get(mission.boat_id, {})
        return bool(
            report.get('held') and report.get('pose_confirmed')
            and report.get('lock_id') == mission.station_lock_id
            and 0 <= now-report.get('sample_time', 0.0) < 0.5
            and station_capture_contains(report.get('x', math.inf), report.get('y', math.inf),
                                         mission.station_x, mission.station_y, mission.station_yaw)
            and all(report.get(k) == 0.0 for k in ('speed_mps', 'yaw_rate_rad_s',
                                                  'command_speed_mps', 'command_rudder_rad'))
        )

    def _fresh_report(self, mission, now):
        report = self.docking_status.get(mission.boat_id, {})
        if (report.get('target_ship_id') == mission.target_ship_id
                and report.get('mission_type') == mission.mission_type
                and report.get('attempt_id') == mission.attempt_id
                and 0.0 <= now - report.get('sample_time', 0.0) < 0.5):
            return report
        return None

    def _docking_confirmed(self, mission, now):
        report = self._fresh_report(mission, now)
        return bool(report and now-report['sample_time'] < 0.35
                    and report.get('phase') == DOCK and report.get('ready', False))

    def _start_mission(self, mission, ship, side, need, now, reserved_ids, returning):
        self.attempt_serial += 1
        mission.attempt_id = self.attempt_serial
        mission.target_ship_id = ship['id']
        mission.dock_side = side
        mission.mission_type = need
        mission.state = 'APPROACHING'
        mission.approach_start_time = now
        mission.last_report_time = now
        mission.progress.reset(now)
        reserved_ids.add(ship['id'])
        self.counters['mission_assigned'] += 1
        failures, _ = self.retry_history.get((mission.boat_id, ship['id'], need), (0, 0.0))
        self.events.emit('mission_assigned', boat_id=mission.boat_id, ship_id=ship['id'],
                         mission_type=need, attempt_id=mission.attempt_id,
                         captains_onboard=mission.captains_onboard, dock_side=side,
                         ship_remaining_m=ship['remaining_m'], previous_failures=failures,
                         recovery_lookahead_assignment=(
                             need == 'DISEMBARK_CAPTAIN'
                             and float(ship['remaining_m']) > self.pickup_window_m),
                         time_to_route_exit_s=(
                             float(ship['remaining_m']) / float(ship['speed'])
                             if float(ship['speed']) > 0 else None))
        prefix = f'[{mission.boat_id} | captains={mission.captains_onboard}] '
        text = f'Intercepting {ship["id"]} for {need}' if returning else f'Assigned {need} on {ship["id"]} ({side})'
        self.get_logger().info(prefix + text + f' | attempt={mission.attempt_id}')

    def _fail_mission(self, mission, now, reserved_ids, reason, report):
        sid = mission.target_ship_id
        key = (mission.boat_id, sid, mission.mission_type)
        old, _ = self.retry_history.get(key, (0, 0.0))
        failures = old + 1
        self.retry_history[key] = (failures, now + self.retry_cooldown_sec)
        self.counters['mission_failed'] += 1
        self.counters[reason] += 1
        self.events.emit('mission_failed', boat_id=mission.boat_id, ship_id=sid,
                         mission_type=mission.mission_type, attempt_id=mission.attempt_id,
                         failure_reason=reason, failure_count=failures,
                         retry_cooldown_s=self.retry_cooldown_sec,
                         permanently_blocked_for_boat=failures >= self.max_failed_attempts,
                         phase=mission.progress.phase, best_progress=mission.progress.best,
                         no_progress_s=mission.progress.elapsed(now),
                         elapsed_s=now-mission.approach_start_time,
                         controller_report=report)
        self.get_logger().warn(
            f'[{mission.boat_id}] Approach to {sid} stalled -> Releasing lock | '
            f'reason={reason} phase={mission.progress.phase} '
            f'controller={report.get("reason") if report else "NO_FRESH_REPORT"} '
            f'failures={failures}/{self.max_failed_attempts} cooldown={self.retry_cooldown_sec:.0f}s'
        )
        reserved_ids.discard(sid)
        mission.target_ship_id = None
        mission.mission_type = 'NONE'
        mission.state = 'RETURNING'

    def _select_best_ship(self, mission, boat, cargo_ships, reserved_ids):
        best = (math.inf, math.inf, math.inf)
        choice = None, 'starboard_dock', 'NONE'
        start = (float(boat['x']), float(boat['y']))
        scale = float(self.world_state.get('time_scale', 10.0))
        now = time.monotonic()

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
                and ship['captains_needed'] == 1
                and ship['captains_onboard'] == 0
                and float(ship['progress_m']) < self.transit_midpoint_m
            ):
                need = 'BOARD_CAPTAIN'
                priority = 1
            elif (
                mission.captains_onboard < mission.max_captains
                and sid in self.ships_with_captain
                and sid not in self.disembarked_ships
                and ship['captains_needed'] == 0
                and ship['captains_onboard'] == 1
                and remaining <= self.pickup_window_m + self.recovery_lookahead_m
            ):
                need = 'DISEMBARK_CAPTAIN'
                priority = 0
            else:
                continue

            failures, retry_after = self.retry_history.get((mission.boat_id, sid, need), (0, 0.0))
            if failures >= self.max_failed_attempts or now < retry_after:
                continue

            # Both lanes in the current world have the other lane to port.
            dock = ship['starboard_dock']
            yaw = float(ship['yaw'])
            speed = float(ship['speed'])
            ux, uy = math.cos(yaw), math.sin(yaw)
            sx = float(ship.get('x', float(dock['x']) + 15.0*ux - 21.5*uy))
            sy = float(ship.get('y', float(dock['y']) + 15.0*uy + 21.5*ux))
            # Same -150 m longitudinal / 40 m starboard target as the controller.
            stern = (sx - 150.0*ux + 40.0*uy, sy - 150.0*uy - 40.0*ux)
            eta = intercept_seconds(start, stern, speed * ux, speed * uy, 11.0 * scale)
            # Reject infeasible missions before assigning any priority.
            # Ship speed is already scaled (metres per host/wall second).
            if not math.isfinite(eta) or speed <= 0:
                continue
            time_to_exit = remaining / speed
            slack = time_to_exit - (eta + self.transfer_dwell_sec + 12.0)
            if slack <= 0:
                continue

            # Look ahead only if the predicted stern interception falls inside
            # the original recovery window. Transfer itself is gated separately.
            if (need == 'DISEMBARK_CAPTAIN' and remaining > self.pickup_window_m
                    and remaining - speed * eta > self.pickup_window_m):
                continue

            score = eta + 10.0 * failures
            # Recovery remains ahead of delivery. Among feasible recoveries,
            # service the ship with least time margin first; ETA/retry score
            # breaks ties. Preserve the original delivery ranking.
            rank = (priority, slack if need == 'DISEMBARK_CAPTAIN' else score, score)
            if rank < best:
                best = rank
                choice = ship, 'starboard_dock', need

        return choice

    def _recovery_window_open(self, mission, target):
        return (mission.mission_type != 'DISEMBARK_CAPTAIN'
                or (target is not None
                    and float(target['remaining_m']) <= self.pickup_window_m))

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
        self.retry_history = {k: v for k, v in self.retry_history.items() if k[1] in ships_by_id}
        self.boarded_ships.intersection_update(ships_by_id)
        self.disembarked_ships.intersection_update(ships_by_id)
        # Reconcile from traffic telemetry, including on planner restart.
        # Never undo a locally completed transfer while telemetry catches up.
        for sid, ship in ships_by_id.items():
            if ship['captains_needed'] == 0 or ship['captains_onboard'] == 1:
                self.boarded_ships.add(sid)
            if ship['captains_needed'] == 0 and ship['captains_onboard'] == 0:
                self.disembarked_ships.add(sid)
        self.ships_with_captain = self.boarded_ships - self.disembarked_ships

        reserved_ids = {
            m.target_ship_id
            for m in self.missions.values()
            if m.target_ship_id is not None
        }

        for bid, mission in self.missions.items():
            boat = boats_by_id.get(bid)
            if boat is None:
                if mission.state == 'RELOADING':
                    mission.reload_start_time = 0.0
                continue

            bx, by = float(boat['x']), float(boat['y'])
            scale = max(0.1, float(self.world_state.get('time_scale', 10.0)))
            stopped_at_station = (
                station_capture_contains(bx, by, mission.station_x, mission.station_y, mission.station_yaw)
                and abs(float(boat['speed'])) <= 1e-6
                and abs(float(boat['yaw_rate'])) <= 1e-6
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
                self.counters['target_left'] += 1
                self.events.emit('target_left', boat_id=bid, ship_id=mission.target_ship_id,
                                 attempt_id=mission.attempt_id, mission_type=mission.mission_type)
                reserved_ids.discard(mission.target_ship_id)
                mission.target_ship_id = None
                mission.mission_type = 'NONE'
                mission.state = 'RETURNING'

            if mission.state == 'IDLE':
                ship, side, need = self._select_best_ship(
                    mission, boat, cargo_list, reserved_ids
                )
                if ship is not None:
                    self._start_mission(mission, ship, side, need, now, reserved_ids, False)
                elif mission.captains_onboard == 0:
                    # Must return to shore pier to pick up a captain from land
                    mission.mission_type = 'SHORE_PICKUP'
                    mission.state = 'RETURNING'
                    self.get_logger().info(
                        f'[{bid} | captains=0] No captains onboard -> Returning to shore pier to pick up captain'
                    )

            elif mission.state == 'APPROACHING':
                target = ships_by_id.get(mission.target_ship_id)
                report = self._fresh_report(mission, now)
                if report:
                    mission.last_report_time = now
                    mission.progress.observe(report.get('phase', 'UNKNOWN'),
                                             report.get('progress_unit', 'm'),
                                             report.get('progress_value'), now)
                docking_ready = self._docking_confirmed(mission, now)
                if (docking_ready and not self._recovery_window_open(mission, target)
                        and now-mission.approach_start_time < self.attempt_timeout_sec):
                    # A boat that arrived early continues safe alongside tracking.
                    # Do not count waiting at a confirmed dock as approach stall.
                    mission.progress.last_progress_at = now
                    continue
                if docking_ready and self._recovery_window_open(mission, target):
                    mission.state = 'TRANSFERRING'
                    mission.transfer_start_time = now
                    self.events.emit('transfer_start', boat_id=bid, ship_id=mission.target_ship_id,
                                     attempt_id=mission.attempt_id, mission_type=mission.mission_type,
                                     controller_report=report)
                    self.get_logger().info(f'[{bid}] Alongside {mission.target_ship_id} -> TRANSFERRING')
                else:
                    reason = None
                    timeout = self.phase_timeouts.get(mission.progress.phase, self.approach_stall_timeout_sec)
                    if now-mission.approach_start_time >= self.attempt_timeout_sec:
                        reason = 'ATTEMPT_TIMEOUT'
                    elif target and float(target['remaining_m']) < float(target['speed'])*(self.transfer_dwell_sec+2.0):
                        reason = 'INSUFFICIENT_REMAINING_ROUTE'
                    elif now-mission.last_report_time >= self.report_timeout_sec:
                        reason = 'NO_FRESH_CONTROLLER_REPORT'
                    elif mission.progress.elapsed(now) >= timeout:
                        reason = 'PHASE_NO_PROGRESS'
                    if reason:
                        self._fail_mission(mission, now, reserved_ids, reason, report)

            elif mission.state == 'TRANSFERRING':
                if not self._docking_confirmed(mission, now):
                    self.events.emit('transfer_interrupted', boat_id=bid, ship_id=mission.target_ship_id,
                                     attempt_id=mission.attempt_id, mission_type=mission.mission_type,
                                     transfer_elapsed_s=now-mission.transfer_start_time,
                                     controller_report=self._fresh_report(mission, now))
                    self.counters['transfer_interrupted'] += 1
                    mission.state = 'APPROACHING'
                    mission.transfer_start_time = 0.0
                    mission.last_report_time = now
                    mission.progress.reset(now)
                elif now - mission.transfer_start_time >= self.transfer_dwell_sec:
                    finished_id = mission.target_ship_id
                    if mission.mission_type == 'BOARD_CAPTAIN':
                        self.boarded_ships.add(finished_id)
                        self.ships_with_captain.add(finished_id)
                        mission.captains_onboard -= 1
                        self.completed_boardings += 1
                    elif mission.mission_type == 'DISEMBARK_CAPTAIN':
                        self.disembarked_ships.add(finished_id)
                        self.ships_with_captain.discard(finished_id)
                        mission.captains_onboard += 1
                        self.completed_disembarkations += 1

                    self.counters['mission_completed'] += 1
                    self.events.emit('transfer_complete', boat_id=bid, ship_id=finished_id,
                                     mission_type=mission.mission_type, attempt_id=mission.attempt_id,
                                     captains_onboard=mission.captains_onboard,
                                     elapsed_s=now-mission.approach_start_time)
                    mission.state = 'DEPARTING'
                    mission.depart_start_time = now
                    self.get_logger().info(
                        f'[{bid}] {mission.mission_type} complete on {finished_id} | '
                        f'Captains onboard={mission.captains_onboard} -> DEPARTING'
                    )

            elif mission.state == 'DEPARTING':
                if (now - mission.depart_start_time) >= self.depart_clear_sec:
                    self.events.emit('departure_complete', boat_id=bid, ship_id=mission.target_ship_id,
                                     attempt_id=mission.attempt_id)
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
                    self._start_mission(mission, ship, side, need, now, reserved_ids, True)
                    continue

                if stopped_at_station:
                    if mission.captains_onboard == 0:
                        mission.state = 'STATION_LOCKING'
                        mission.station_lock_id += 1
                        mission.reload_start_time = 0.0
                        mission.last_lock_notice = now
                        self.events.emit('shore_lock_requested', boat_id=bid,
                                         lock_id=mission.station_lock_id)
                        self.get_logger().info(
                            f'[{bid}] At berth -> STATION_LOCKING (waiting for physics/Gazebo)'
                        )
                    else:
                        mission.mission_type = 'NONE'
                        mission.state = 'IDLE'
                        self.get_logger().info(
                            f'[{bid} | captains={mission.captains_onboard}] On station -> IDLE'
                        )

            elif mission.state == 'STATION_LOCKING':
                if stopped_at_station and self._confirmed_station_lock(mission, now):
                    mission.state = 'RELOADING'
                    mission.reload_start_time = now
                    self.events.emit('shore_hold_confirmed', boat_id=bid,
                                     lock_id=mission.station_lock_id, speed_mps=0.0,
                                     yaw_rate_rad_s=0.0)
                    self.events.emit('shore_reload_start', boat_id=bid)
                    self.get_logger().info(
                        f'[{bid}] STATION_LOCKING confirmed -> RELOADING (all motion zero)'
                    )
                elif now-mission.last_lock_notice >= 5.0:
                    mission.last_lock_notice = now
                    self.events.emit('shore_lock_wait', boat_id=bid,
                                     lock_id=mission.station_lock_id,
                                     physics_report=self.hold_status.get(bid))
                    self.get_logger().warn(f'[{bid}] Waiting for station lock confirmation')

            elif mission.state == 'RELOADING':
                # Remain locked even if data become stale; no re-approach.
                if not stopped_at_station or not self._confirmed_station_lock(mission, now):
                    if mission.reload_start_time != 0.0:
                        self.events.emit('shore_reload_paused', boat_id=bid,
                                         reason='WAITING_FOR_CONFIRMED_HOLD')
                    mission.reload_start_time = 0.0
                elif mission.reload_start_time == 0.0:
                    mission.reload_start_time = now
                    self.events.emit('shore_hold_confirmed', boat_id=bid,
                                     lock_id=mission.station_lock_id, speed_mps=0.0,
                                     yaw_rate_rad_s=0.0)
                elif now - mission.reload_start_time >= self.shore_reload_sec:
                    mission.captains_onboard = 1
                    self.counters['shore_pickup'] += 1
                    self.events.emit('shore_pickup', boat_id=bid, captains_onboard=1)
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
                'station_hold': m.state in ('STATION_LOCKING', 'RELOADING', 'IDLE'),
                'station_lock_id': m.station_lock_id,
                'attempt_id': m.attempt_id,
                'approach_phase': m.progress.phase,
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
            # Completed-event histories are republished for traffic synchronization.
            'boarded_ships': sorted(self.boarded_ships),
            'disembarked_ships': sorted(self.disembarked_ships),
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
        node.events.emit('planner_summary', counters=dict(node.counters),
                         completed_boardings=node.completed_boardings,
                         completed_disembarkations=node.completed_disembarkations,
                         boats={bid: {'state': m.state, 'captains_onboard': m.captains_onboard,
                                      'target_ship_id': m.target_ship_id, 'attempt_id': m.attempt_id}
                                for bid, m in node.missions.items()})
        node.events.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()