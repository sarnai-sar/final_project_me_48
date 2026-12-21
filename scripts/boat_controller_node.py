#!/usr/bin/env python3
import json
import math
import time

from geometry_msgs.msg import Vector3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from boat_dynamics import (DEFAULT_K, DEFAULT_T, DEFAULT_LENGTH_M,
                           DEFAULT_MIN_STEERING_MPS, DEFAULT_SURGE_TAU,
                           DEFAULT_MIN_FORWARD_MPS, nomoto_coefficients, forward_speed_command)
from approach_progress import INTERCEPT, ALIGN, DOCK, advance_phase
from run_events import RunEvents, clean

from pilot_navigation import (
    CargoHull,
    HULL_CLEARANCE_M,
    SHORE_CLEARANCE_M,
    STATION_APPROACH_RADIUS_M,
    station_capture_contains,
    STATION_STOP_RADIUS_M,
    OrientedBox2D,
    WaterRoutes,
    build_fleet_stations,
    intercept_seconds,
)


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


class BoatControllerNode(Node):
    def __init__(self):
        super().__init__('boat_controller_node')
        self.events = RunEvents('boat_controller_node')
        self.approach_phases = {}
        self.last_diagnostics = {}
        self.station_geometry = {}
        self.get_logger().info(f'Event log: {self.events.path or self.events.error}')

        self.declare_parameter('fleet_ids', ['pilot_boat_1', 'pilot_boat_2'])
        self.declare_parameter('max_cruise_speed_mps', 12.0)
        self.declare_parameter('max_rudder_rad', 0.6109)
        self.declare_parameter('nomoto_K', DEFAULT_K)
        self.declare_parameter('nomoto_T', DEFAULT_T)
        self.declare_parameter('boat_length_m', DEFAULT_LENGTH_M)
        self.declare_parameter('min_steering_speed_mps', DEFAULT_MIN_STEERING_MPS)
        self.declare_parameter('surge_tau', DEFAULT_SURGE_TAU)
        self.declare_parameter('min_forward_speed_mps', DEFAULT_MIN_FORWARD_MPS)
        self.declare_parameter('kp_heading', 2.8)
        self.declare_parameter('kd_yaw', 10.0)
        self.declare_parameter('shore_clearance_m', SHORE_CLEARANCE_M)

        self.fleet_ids = list(self.get_parameter('fleet_ids').value)
        self.stations = build_fleet_stations(self.fleet_ids)
        self.max_speed = float(self.get_parameter('max_cruise_speed_mps').value)
        self.max_rudder = float(self.get_parameter('max_rudder_rad').value)
        self.nomoto_K = float(self.get_parameter('nomoto_K').value)
        self.nomoto_T = max(0.05, float(self.get_parameter('nomoto_T').value))
        self.boat_length = max(0.1, float(self.get_parameter('boat_length_m').value))
        self.min_steering_speed = max(0.1, float(self.get_parameter('min_steering_speed_mps').value))
        self.surge_tau = max(0.05, float(self.get_parameter('surge_tau').value))
        self.min_forward_speed = max(0.0, float(self.get_parameter('min_forward_speed_mps').value))
        self.kp_yaw = float(self.get_parameter('kp_heading').value)
        self.kd_yaw = float(self.get_parameter('kd_yaw').value)
        self.shore_clearance_m = max(
            HULL_CLEARANCE_M + 5.0, float(self.get_parameter('shore_clearance_m').value)
        )

        self.world_state: dict = {}
        self.assignments: dict = {}
        self.obstacle_data = []
        self.shore_final_approaches: set[str] = set()
        self.water_routes = WaterRoutes([], self.shore_clearance_m)
        self.docking_pub = self.create_publisher(String, '/controller/docking_status', 10)

        self.cmd_pubs = {
            bid: self.create_publisher(Vector3, f'/{bid}/cmd_actuator', 10)
            for bid in self.fleet_ids
        }

        self.create_subscription(String, '/mapping/world_state', self._world_cb, 10)
        self.create_subscription(
            String, '/planner/assignments', self._assign_cb, 10
        )

        self.timer = self.create_timer(0.04, self._control_loop)
        self.get_logger().info('BoatControllerNode active (Mandatory Astern + Alignment + Docking + Speed-dependent Nomoto prediction + Consistent shoreline clearance)')
        self.events.emit('controller_dynamics_config', model='speed_dependent_nomoto',
                         nomoto_K=self.nomoto_K, nomoto_T=self.nomoto_T,
                         boat_length_m=self.boat_length, min_steering_speed_mps=self.min_steering_speed,
                         surge_tau=self.surge_tau, min_forward_speed_mps=self.min_forward_speed,
                         kp_heading=self.kp_yaw, kd_yaw=self.kd_yaw)

    def _world_cb(self, msg: String):
        try:
            self.world_state = json.loads(msg.data)
            obstacles = self.world_state.get('static_obstacles', [])
            if obstacles != self.obstacle_data:
                self.obstacle_data = obstacles
                self.water_routes = WaterRoutes(
                    (OrientedBox2D(o['cx'], o['cy'], o['hx'], o['hy'], o['yaw'])
                     for o in obstacles),
                    self.shore_clearance_m,
                )
                # Static geometry: do not repeat 360-degree berth-exit searches at 25 Hz.
                self.station_geometry = {
                    bid: (station.offshore_point(self.shore_clearance_m, self.water_routes),
                          station.entry_pose(self.water_routes))
                    for bid, station in self.stations.items()
                }
        except json.JSONDecodeError:
            pass

    def _assign_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.assignments = data.get('assignments', {})
        except json.JSONDecodeError:
            pass

    def _forward_speed_command(self, throttle, yaw_error, allow_minimum):
        return forward_speed_command(throttle, yaw_error, self.min_forward_speed, allow_minimum)

    def _cargo_collision_time(self, start, motion, heading, throttle, cargo_hulls, target_id,
                              terminal=False, allow_minimum=False):
        yaw, speed, yaw_rate, time_scale = motion
        position = start
        step = 0.1
        dt = step * time_scale
        surge_response = 1.0 - math.exp(-dt / self.surge_tau)
        horizon_steps = 8 if terminal else 26
        for index in range(horizon_steps):
            turn = wrap_angle(heading - yaw)
            command = self._forward_speed_command(throttle, turn, allow_minimum)
            rudder = clamp(self.kp_yaw * turn - self.kd_yaw * yaw_rate,
                           -self.max_rudder, self.max_rudder)
            speed += (command - speed) * surge_response
            current_k, current_t = nomoto_coefficients(
                speed, self.nomoto_K, self.nomoto_T, self.boat_length, self.min_steering_speed)
            yaw_response = 1.0 - math.exp(-dt / current_t)
            yaw_rate += (current_k * rudder - yaw_rate) * yaw_response
            travel_yaw = yaw + 0.5 * yaw_rate * dt
            end = (position[0] + speed * dt * math.cos(travel_yaw),
                   position[1] + speed * dt * math.sin(travel_yaw))
            hit = math.inf
            for ship in cargo_hulls:
                relative_start = ship.relative(position, index * step)
                relative_end = ship.relative(end, (index + 1) * step)
                if ship.ship_id == target_id:
                    margin = 0.20 if terminal else 2.5
                    bow_ext = 0.0 if terminal else 220.0
                else:
                    margin = 4.5
                    bow_ext = 280.0
                a = ship.pilot_exclusion(yaw, margin, bow_extension=bow_ext)
                b = ship.pilot_exclusion(yaw + yaw_rate * dt, margin, bow_extension=bow_ext)
                exclusion = OrientedBox2D(a.cx, a.cy, max(a.hx, b.hx), max(a.hy, b.hy), a.yaw)
                contact = exclusion.entry_fraction(relative_start, relative_end)
                if contact is not None:
                    hit = min(hit, contact)
            if hit < math.inf:
                return (index + hit) * step
            position = end
            yaw = wrap_angle(yaw + yaw_rate * dt)
        return math.inf

    def _stern_pass_bias(self, start, heading, cargo_hulls, target_id, terminal):
        """Prefer passing astern of nearby cargo vessels rather than crossing ahead of the bow."""
        if terminal or not cargo_hulls:
            return 0.0
        hx, hy = math.cos(heading), math.sin(heading)
        bias = 0.0
        for ship in cargo_hulls:
            if ship.ship_id == target_id:
                continue
            dx = ship.box.cx - start[0]
            dy = ship.box.cy - start[1]
            dist = math.hypot(dx, dy)
            if dist > 650.0 or dist < 1.0:
                continue
            v_norm = math.hypot(ship.vx, ship.vy)
            if v_norm < 0.1:
                continue
            svx, svy = ship.vx / v_norm, ship.vy / v_norm
            # Positive dot product with -sv means heading points astern of the ship's motion
            astern_align = -(hx * svx + hy * svy)
            weight = (650.0 - dist) / 650.0
            bias += 0.06 * weight * astern_align
        return bias

    def _safe_heading(self, start, nominal_yaw, lookahead, shore_margin,
                      motion, throttle, cargo_hulls, target_id, terminal=False, allow_minimum=False):
        headings = []
        # Cap the shoreline ray check so wide buffers never block open-water transit
        shore_ray = min(lookahead, 45.0)
        # Finer terminal candidates avoid getting stuck a few degrees / metres
        # outside the docking tolerance when the nominal heading is unsafe.
        offsets = ((0, -2, 2, -4, 4, -6, 6, -8, 8, -10, 10, -15, 15, -20, 20, -35, 35, -55, 55, -80, 80, -110, 110)
                   if terminal else (0, -10, 10, -20, 20, -35, 35, -55, 55, -80, 80, -110, 110))
        for offset in offsets:
            heading = wrap_angle(nominal_yaw + math.radians(offset))
            end = (start[0] + shore_ray * math.cos(heading),
                   start[1] + shore_ray * math.sin(heading))
            if self.water_routes.clear(start, end, shore_margin):
                base_scale = 1.0 - 0.004 * abs(offset)
                bias = self._stern_pass_bias(start, heading, cargo_hulls, target_id, terminal)
                headings.append((heading, base_scale, base_scale + bias))
        if not headings:
            return nominal_yaw, 0.0, False, False
        if not cargo_hulls:
            heading, scale, _ = headings[0]
            return heading, scale, True, allow_minimum

        # Order candidate headings so stern-passing routes are evaluated first
        ordered_headings = sorted(headings, key=lambda item: item[2], reverse=True)

        # Test both proceeding and yielding. A stopped boat can still be struck.
        for use_minimum in ((True, False) if allow_minimum else (False,)):
            best_heading, best_scale, longest_time = nominal_yaw, 0.0, -1.0
            for speed_scale in (1.0, 0.55, 0.0):
                for heading, turn_scale, _ in ordered_headings:
                    scale = speed_scale * turn_scale
                    collision_time = self._cargo_collision_time(
                        start, motion, heading, throttle * scale, cargo_hulls, target_id,
                        terminal=terminal, allow_minimum=use_minimum,
                    )
                    if collision_time == math.inf:
                        return heading, scale, True, use_minimum
                    if collision_time > longest_time:
                        best_heading, best_scale, longest_time = heading, scale, collision_time
        return best_heading, best_scale, False, False

    def _control_loop(self):
        if not self.world_state or not self.assignments:
            return

        now = time.monotonic()
        boats_by_id = {b['id']: b for b in self.world_state.get('pilot_boats', [])}
        ships_by_id = {s['id']: s for s in self.world_state.get('cargo_ships', [])}
        time_scale = max(0.1, float(self.world_state.get('time_scale', 10.0)))
        docking_reports = {}

        for bid, pub in self.cmd_pubs.items():
            boat = boats_by_id.get(bid)
            task = self.assignments.get(bid)
            cmd = Vector3()
            if not task:
                pub.publish(cmd)
                continue
            target_id = task['target_ship_id']
            report = {
                'target_ship_id': target_id,
                'mission_type': task['mission_type'],
                'attempt_id': task.get('attempt_id'),
                'sample_time': now,
                'ready': False,
                'phase': task['state'],
                'progress_value': None,
                'progress_unit': 'm',
                'reason': 'TRACKING',
            }
            if boat:
                report.update(boat_x=boat['x'], boat_y=boat['y'],
                              boat_yaw_rad=boat['yaw'], boat_speed_mps=boat['speed']/time_scale,
                              boat_yaw_rate_rad_s=boat['yaw_rate']/time_scale)
            if task['state'] in ('STATION_LOCKING', 'RELOADING', 'IDLE'):
                # Never enter navigation / steering while the station hold is latched.
                # Vector3() has zero speed/rudder; the physics node independently
                # zeroes instantaneous velocity and yaw rate.
                self.approach_phases.pop(bid, None)
                report.update(phase='STATION_HOLD', reason='SHORE_STATION_HOLD',
                              station_hold=True, progress_value=0.0)
            elif not boat:
                report.update(phase='WAITING_DATA', reason='NO_BOAT_ODOMETRY')
            elif not self.water_routes.boxes:
                report.update(phase='WAITING_DATA', reason='NO_STATIC_MAP')
            elif now - boat['sample_time'] > 0.35:
                report.update(phase='WAITING_DATA', reason='STALE_BOAT_ODOMETRY',
                              boat_sample_age_s=now-boat['sample_time'])
            else:
                ship = ships_by_id.get(target_id)
                report['ready'] = self._steer(
                    cmd, boat, task, ship, ships_by_id, now, time_scale, report
                )
            report.update(command_speed_mps=cmd.x, command_rudder_rad=cmd.y)
            docking_reports[bid] = report
            # Save reduced-rate diagnostics and every navigation phase change.
            if task['state'] in ('APPROACHING', 'TRANSFERRING', 'DEPARTING', 'RETURNING', 'STATION_LOCKING', 'RELOADING', 'IDLE'):
                signature = (report['attempt_id'], report['phase'])
                previous, last = self.last_diagnostics.get(bid, (None, -math.inf))
                if signature != previous:
                    self.events.emit('navigation_phase', boat_id=bid, **report)
                    self.last_diagnostics[bid] = (signature, now)
                    self.get_logger().info(
                        f"[{bid}] phase={report['phase']} target={target_id} reason={report['reason']}"
                    )
                elif now - last >= 1.0:
                    self.events.emit('navigation_diagnostic', boat_id=bid, **report)
                    self.last_diagnostics[bid] = (signature, now)
            pub.publish(cmd)

        status = String()
        status.data = json.dumps(clean(docking_reports), allow_nan=False)
        self.docking_pub.publish(status)

    def _steer(self, cmd, boat, task, ship, ships_by_id, now, time_scale, report):
        if task['state'] in ('STATION_LOCKING', 'RELOADING', 'IDLE'):
            cmd.x = cmd.y = cmd.z = 0.0
            report.update(phase='STATION_HOLD', reason='SHORE_STATION_HOLD',
                          station_hold=True, progress_value=0.0)
            return False
        bx, by, byaw = boat['x'], boat['y'], boat['yaw']
        start = bx, by
        # Extrapolate both vehicles from their samples to a common time.
        boat_age = clamp(now - boat['sample_time'], 0.0, 0.25)
        speed = float(boat['speed']) / time_scale
        body_yaw_rate = float(boat['yaw_rate']) / time_scale
        yaw_advance = float(boat['yaw_rate']) * boat_age
        travel_yaw = byaw + 0.5 * yaw_advance
        bx += float(boat['speed']) * boat_age * math.cos(travel_yaw)
        by += float(boat['speed']) * boat_age * math.sin(travel_yaw)
        byaw = wrap_angle(byaw + yaw_advance)
        position = bx, by

        state = task['state']
        station = task['station']
        berth = float(station['x']), float(station['y'])
        distance_to_berth = math.dist(position, berth)
        station_yaw = float(station['yaw'])
        capture_eligible = station_capture_contains(*start, *berth, station_yaw)
        report.update(station_distance_m=math.dist(start, berth),
                      station_capture_eligible=capture_eligible)
        if state == 'RETURNING' and capture_eligible:
            cmd.x = cmd.y = cmd.z = 0.0
            report.update(phase='STATION_CAPTURE', reason='BERTH_REACHED',
                          progress_value=0.0, station_hold=True)
            return False
        near_station = distance_to_berth <= STATION_APPROACH_RADIUS_M
        own_station = self.stations[boat['id']]
        geometry = self.station_geometry.get(boat['id'])
        if geometry is None:
            geometry = (own_station.offshore_point(self.shore_clearance_m, self.water_routes),
                        own_station.entry_pose(self.water_routes))
        offshore, station_entry = geometry
        goal = berth
        target_id = task['target_ship_id']
        dock_ready = False
        terminal = False
        cargo_hulls = []

        for obstacle in ships_by_id.values():
            if now - obstacle['sample_time'] > 0.45:
                continue
            age = clamp(now - obstacle['sample_time'], 0.0, 0.45)
            hull = CargoHull.at_sample_age(obstacle, age)
            reach = 2.6 * (self.max_speed * time_scale + math.hypot(hull.vx, hull.vy)) + 320.0
            if math.hypot(hull.box.cx - bx, hull.box.cy - by) <= reach:
                cargo_hulls.append(hull)

        min_obstacle_dist = min(
            (box.distance(*position) for box in self.water_routes.boxes),
            default=self.shore_clearance_m,
        )
        inflation_clearance = min(
            (box.inflation_clearance(*position) for box in self.water_routes.boxes),
            default=self.shore_clearance_m,
        )
        shore_margin = HULL_CLEARANCE_M + 5.0
        returning = state in ('RETURNING', 'RELOADING', 'IDLE')
        leaving_station = (
            not returning and near_station
            and min_obstacle_dist < self.shore_clearance_m + 15.0
            and self.water_routes.clear(position, offshore, shore_margin)
        )
        report.update(shore_clearance_m=min_obstacle_dist,
                      shore_inflation_clearance_m=inflation_clearance,
                      nearby_cargo_count=len(cargo_hulls))
        bid = boat['id']

        if state in ('APPROACHING', 'TRANSFERRING', 'DEPARTING'):
            if not ship or now - ship['sample_time'] > 0.45:
                report.update(phase='WAITING_DATA', reason='NO_TARGET' if not ship else 'STALE_TARGET')
                return False
            syaw = float(ship['yaw'])
            fx, fy = math.cos(syaw), math.sin(syaw)
            shift = float(ship['speed']) * clamp(now - ship['sample_time'], 0.0, 0.3)
            sx, sy = ship['x'] + shift * fx, ship['y'] + shift * fy
            side_sign = 1.0 if task['dock_side'] == 'port_dock' else -1.0
            dock = ship[task['dock_side']]
            dx, dy = dock['x'] + shift * fx - bx, dock['y'] + shift * fy - by
            e_along, e_cross = dx * fx + dy * fy, dy * fx - dx * fy
            rel_along = (bx - sx) * fx + (by - sy) * fy
            side_m = ((by - sy) * fx - (bx - sx) * fy) * side_sign
            v_ship = float(ship['base_speed'])
            heading_error = wrap_angle(byaw - syaw)
            speed_error = speed - v_ship
            stage = (sx - 150.0 * fx - side_sign * 40.0 * fy,
                     sy - 150.0 * fy + side_sign * 40.0 * fx)
            stage_distance = math.dist(position, stage)
            report.update(
                ship_x=sx, ship_y=sy, ship_speed_mps=v_ship, ship_remaining_m=ship['remaining_m'],
                relative_along_m=rel_along, side_distance_m=side_m,
                docking_along_error_m=e_along, docking_cross_error_m=e_cross,
                heading_error_deg=math.degrees(heading_error), speed_error_mps=speed_error,
                astern_distance_m=stage_distance,
            )

            key = (task.get('attempt_id'), target_id, task['mission_type'])
            old_key, phase = self.approach_phases.get(bid, (None, INTERCEPT))
            if key != old_key:
                phase = INTERCEPT
            if state == 'DEPARTING':
                goal = (bx + 100.0 * math.cos(syaw + side_sign * 1.15),
                        by + 100.0 * math.sin(syaw + side_sign * 1.15))
                u_cmd = 7.5
                report['phase'] = 'DEPARTING'
            elif leaving_station:
                u_cmd = 5.0
                report.update(phase='STATION_EXIT', progress_value=math.dist(position, offshore))
                self.approach_phases[bid] = (key, INTERCEPT)
            else:
                phase = advance_phase(
                    phase, rel_along, side_m, heading_error, speed_error, stage_distance
                )
                self.approach_phases[bid] = (key, phase)
                report['phase'] = phase
                if phase == INTERCEPT:
                    ship_speed = float(ship['speed'])
                    eta = intercept_seconds(position, stage, ship_speed * fx, ship_speed * fy,
                                            self.max_speed * time_scale)
                    if not math.isfinite(eta):
                        report.update(reason='INTERCEPT_NOT_FEASIBLE', progress_value=None)
                        return False
                    lead = min(eta * ship_speed, max(0.0, float(ship['remaining_m']) - 350.0))
                    goal = stage[0] + lead * fx, stage[1] + lead * fy
                    u_cmd = self.max_speed
                    report.update(progress_value=eta, progress_unit='s', interception_eta_s=eta,
                                  reference_x=stage[0], reference_y=stage[1])
                elif phase == ALIGN:
                    # Match the vessel outside its stern before proceeding alongside.
                    along_error = -145.0 - rel_along
                    cross_error = side_sign * (40.0 - side_m)
                    correction = clamp(math.atan2(cross_error, 40.0), -0.35, 0.35)
                    desired_yaw = wrap_angle(syaw + correction)
                    u_cmd = clamp(v_ship + 0.08 * along_error,
                                  max(1.0, v_ship - 3.0), self.max_speed)
                    goal = (bx + 36.0 * math.cos(desired_yaw), by + 36.0 * math.sin(desired_yaw))
                    report.update(progress_value=math.hypot(along_error, cross_error,
                                                           40.0 * heading_error, 5.0 * speed_error),
                                  reference_x=sx-145.0*fx-side_sign*40.0*fy,
                                  reference_y=sy-145.0*fy+side_sign*40.0*fx)
                else:  # DOCK: reachable only after the mandatory astern and alignment gates.
                    terminal = True
                    dock_ready = (
                        abs(e_along) <= 12.0 and abs(e_cross) <= 4.0
                        and abs(heading_error) <= math.radians(8.0)
                        and abs(speed_error) <= 0.75
                    )
                    alignment_distance = max(30.0, v_ship * 4.5)
                    correction = clamp(math.atan2(e_cross, alignment_distance), -0.42, 0.42)
                    desired_yaw = wrap_angle(syaw + correction)
                    u_cmd = clamp(v_ship + 0.11 * e_along,
                                  max(1.0, v_ship - 3.0), self.max_speed)
                    goal = (bx + 36.0 * math.cos(desired_yaw), by + 36.0 * math.sin(desired_yaw))
                    report.update(progress_value=math.hypot(e_along, e_cross,
                                                           30.0*heading_error, 5.0*speed_error),
                                  reference_x=dock['x']+shift*fx, reference_y=dock['y']+shift*fy)
        else:
            self.approach_phases.pop(bid, None)
            u_cmd = self.max_speed

        rest_yaw = float(station['yaw'])
        approach_target = berth
        if returning and near_station:
            entry, entry_yaw = station_entry
            if (station_capture_contains(*position, *berth, station_yaw)
                    or math.dist(position, entry) <= 5.0):
                self.shore_final_approaches.add(boat['id'])
            if boat['id'] not in self.shore_final_approaches:
                approach_target = entry
                rest_yaw = entry_yaw
        else:
            self.shore_final_approaches.discard(boat['id'])

        final_approach = (
            returning and near_station
            and self.water_routes.clear(position, approach_target, shore_margin)
        )
        if final_approach:
            path = [approach_target]
            distance = math.dist(position, approach_target)
            u_cmd = min(3.0, 0.45 * distance) if distance > STATION_STOP_RADIUS_M else 0.0
        elif leaving_station:
            # Take the station's seaward exit before routing to a cargo ship.
            path = [offshore]
            u_cmd = min(u_cmd, 5.0)
            dock_ready = False
        else:
            if returning:
                goal = offshore
            path = self.water_routes.route(position, goal)
            # Use the SAME rectangular inflation metric as WaterRoutes.clear.
            # Euclidean corner distance can overestimate available box margin:
            # every heading then fails because its start is already inside the
            # inflated box, despite the boat being in navigable water.
            shore_margin = clamp(
                inflation_clearance - 15.0,
                HULL_CLEARANCE_M + 5.0,
                self.shore_clearance_m,
            )
            # A drifted boat already inside the additional 5 m buffer must
            # be able to leave it. Never shrink below the hard hull clearance.
            if not self.water_routes.clear(position, position, shore_margin):
                if self.water_routes.clear(position, position, HULL_CLEARANCE_M):
                    shore_margin = HULL_CLEARANCE_M
        report['shore_check_margin_m'] = shore_margin
        if not path:
            report.update(reason='NO_WATER_ROUTE', goal_x=goal[0], goal_y=goal[1])
            return False
        wp = path[0]
        report.update(waypoint_x=wp[0], waypoint_y=wp[1], route_waypoints=len(path))
        dx, dy = wp[0] - bx, wp[1] - by
        nominal_yaw = math.atan2(dy, dx) if u_cmd > 0.0 else rest_yaw
        lookahead = min(math.hypot(dx, dy), clamp(20.0 + 5.0 * abs(speed), 25.0, 95.0))
        motion = byaw, speed, body_yaw_rate, time_scale
        if (u_cmd == 0.0 and cargo_hulls
                and self._cargo_collision_time(
                    position, motion, nominal_yaw, 0.0, cargo_hulls, target_id, terminal=terminal
                ) < math.inf):
            # Yield if a cargo ship will sweep across a boat holding position.
            u_cmd = min(self.max_speed, 7.5)
            lookahead = 45.0
        safe, clear_scale, use_minimum = True, 1.0, False
        # F4 has explicit alignment and berth entry/exit phases. Do not force
        # ahead thrust in these precise or shore-constrained maneuvers.
        allow_minimum = (not terminal and not final_approach and not leaving_station
                         and not near_station and report.get('phase') != ALIGN)
        if u_cmd > 0.0:
            desired_yaw, clear_scale, safe, use_minimum = self._safe_heading(
                position, nominal_yaw, lookahead, shore_margin,
                motion, u_cmd, cargo_hulls, target_id, terminal=terminal,
                allow_minimum=allow_minimum,
            )
            u_cmd *= clear_scale
            if not safe:
                report['reason'] = 'NO_COLLISION_FREE_HEADING'
            elif clear_scale < 0.92:
                report['reason'] = 'COLLISION_AVOIDANCE_YIELD'
            dock_ready = dock_ready and terminal and len(path) == 1 and clear_scale >= 0.92 and safe
        else:
            desired_yaw = nominal_yaw

        # Check available room along the current heading before applying more thrust.
        braking_distance = abs(speed) * 2.0 + 2.0
        coast = bx + braking_distance * math.cos(byaw), by + braking_distance * math.sin(byaw)
        if not self.water_routes.clear(start, coast, HULL_CLEARANCE_M):
            u_cmd = 0.0
            dock_ready = False
            report['reason'] = 'SHORE_BRAKING_GUARD'

        yaw_err = wrap_angle(desired_yaw - byaw)
        cmd.x = self._forward_speed_command(u_cmd, yaw_err, use_minimum)
        if report['reason'] == 'TRACKING' and u_cmd > 0.0 and cmd.x < 0.2:
            report['reason'] = 'TURNING_BEFORE_THRUST'
        report.update(safe_heading=safe, speed_scale=clear_scale,
                      minimum_speed_enabled=bool(use_minimum and u_cmd > 0.0),
                      desired_heading_rad=desired_yaw, heading_command_error_rad=yaw_err)
        cmd.y = clamp(
            self.kp_yaw * yaw_err - self.kd_yaw * body_yaw_rate,
            -self.max_rudder, self.max_rudder,
        )
        return dock_ready


def main(args=None):
    rclpy.init(args=args)
    node = BoatControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.events.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()