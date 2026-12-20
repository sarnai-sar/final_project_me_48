#!/usr/bin/env python3
import json
import math
import time

from geometry_msgs.msg import Vector3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from pilot_navigation import (
    CargoHull,
    HULL_CLEARANCE_M,
    SHORE_CLEARANCE_M,
    STATION_APPROACH_RADIUS_M,
    STATION_BOARD_RADIUS_M,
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

        self.declare_parameter('fleet_ids', ['pilot_boat_1', 'pilot_boat_2'])
        self.declare_parameter('max_cruise_speed_mps', 12.0)
        self.declare_parameter('max_rudder_rad', 0.6109)
        self.declare_parameter('nomoto_K', 0.36)
        self.declare_parameter('nomoto_T', 1.35)
        self.declare_parameter('boat_length_m', 18.0)
        self.declare_parameter('min_steering_speed_mps', 3.0)
        self.declare_parameter('min_forward_speed_mps', 2.0)
        self.declare_parameter('kp_heading', 2.8)
        self.declare_parameter('kd_yaw', 0.70)
        self.declare_parameter('shore_clearance_m', SHORE_CLEARANCE_M)

        self.fleet_ids = list(self.get_parameter('fleet_ids').value)
        self.stations = build_fleet_stations(self.fleet_ids)
        self.max_speed = float(self.get_parameter('max_cruise_speed_mps').value)
        self.max_rudder = float(self.get_parameter('max_rudder_rad').value)
        self.nomoto_K = float(self.get_parameter('nomoto_K').value)
        self.nomoto_T = max(0.05, float(self.get_parameter('nomoto_T').value))
        self.boat_length = max(0.1, float(self.get_parameter('boat_length_m').value))
        self.min_steering_speed = max(
            0.1, float(self.get_parameter('min_steering_speed_mps').value)
        )
        self.min_forward_speed = max(
            0.0, float(self.get_parameter('min_forward_speed_mps').value)
        )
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
        self.get_logger().info('BoatControllerNode active (Fairway + Hull-Safe Docking)')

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
        except json.JSONDecodeError:
            pass

    def _assign_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.assignments = data.get('assignments', {})
        except json.JSONDecodeError:
            pass

    def _forward_speed_command(self, throttle, yaw_error, allow_minimum):
        forward_speed = throttle * max(0.0, math.cos(yaw_error))
        if allow_minimum and throttle > 0.0:
            return min(throttle, max(self.min_forward_speed, forward_speed))
        return forward_speed

    def _cargo_collision_time(self, start, motion, heading, throttle, cargo_hulls,
                              target_id, terminal=False, allow_minimum=False):
        yaw, speed, yaw_rate, time_scale = motion
        position = start
        step = 0.1
        dt = step * time_scale
        surge_response = 1.0 - math.exp(-dt / 1.5)
        horizon_steps = 8 if terminal else 26
        for index in range(horizon_steps):
            turn = wrap_angle(heading - yaw)
            command = self._forward_speed_command(throttle, turn, allow_minimum)
            rudder = clamp(self.kp_yaw * turn - self.kd_yaw * yaw_rate,
                           -self.max_rudder, self.max_rudder)
            speed += (command - speed) * surge_response
            steering_speed = max(abs(speed), self.min_steering_speed)
            speed_sign = -1.0 if speed < -0.05 else 1.0
            current_T = self.nomoto_T * self.boat_length / steering_speed
            current_K = self.nomoto_K * speed_sign * steering_speed / self.boat_length
            yaw_response = 1.0 - math.exp(-dt / current_T)
            yaw_rate += (current_K * rudder - yaw_rate) * yaw_response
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
                      motion, throttle, cargo_hulls, target_id,
                      terminal=False, allow_minimum=False):
        headings = []
        # Cap the shoreline ray check so wide buffers never block open-water transit
        shore_ray = min(lookahead, 45.0)
        for offset in (0, -10, 10, -20, 20, -35, 35, -55, 55, -80, 80, -110, 110):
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

        # Evaluate stern-passing headings first
        ordered_headings = sorted(headings, key=lambda item: item[2], reverse=True)

        # If the minimum-speed maneuver is unsafe, retry without the floor.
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
            if (not boat or not task or not self.water_routes.boxes
                    or now - boat['sample_time'] > 0.35):
                pub.publish(cmd)
                continue

            target_id = task['target_ship_id']
            ship = ships_by_id.get(target_id)
            dock_ready = self._steer(cmd, boat, task, ship, ships_by_id, now, time_scale)
            docking_reports[bid] = {
                'target_ship_id': target_id,
                'mission_type': task['mission_type'],
                'sample_time': now,
                'ready': dock_ready,
            }
            pub.publish(cmd)

        status = String()
        status.data = json.dumps(docking_reports)
        self.docking_pub.publish(status)

    def _steer(self, cmd, boat, task, ship, ships_by_id, now, time_scale):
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
        near_station = distance_to_berth <= STATION_APPROACH_RADIUS_M
        own_station = self.stations[boat['id']]
        offshore = own_station.offshore_point(self.shore_clearance_m, self.water_routes)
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

        if state in ('APPROACHING', 'TRANSFERRING', 'DEPARTING'):
            if not ship or now - ship['sample_time'] > 0.45:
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

            if state == 'DEPARTING':
                goal = (bx + 100.0 * math.cos(syaw + side_sign * 1.15),
                        by + 100.0 * math.sin(syaw + side_sign * 1.15))
                u_cmd = 7.5
            elif 17.5 <= side_m and -350.0 < rel_along < 35.0 and abs(e_cross) < 95.0:
                terminal = True
                dock_ready = (
                    abs(e_along) <= 12.0 and abs(e_cross) <= 4.0
                    and abs(wrap_angle(byaw - syaw)) <= math.radians(8.0)
                    and abs(speed - v_ship) <= 0.75
                )
                # Use unscaled ship speed (m/s) so lateral closure is responsive on both lanes
                alignment_distance = max(30.0, v_ship * 4.5)
                correction = clamp(math.atan2(e_cross, alignment_distance), -0.42, 0.42)
                desired_yaw = wrap_angle(syaw + correction)
                u_cmd = clamp(v_ship + 0.11 * e_along, max(1.0, v_ship - 3.0), self.max_speed)
                goal = (bx + 36.0 * math.cos(desired_yaw), by + 36.0 * math.sin(desired_yaw))
            else:
                # Intercept a point behind and outboard of the moving stern.
                stage = sx - 150.0 * fx - side_sign * 40.0 * fy, sy - 150.0 * fy + side_sign * 40.0 * fx
                ship_speed = float(ship['speed'])
                eta = intercept_seconds(position, stage, ship_speed * fx, ship_speed * fy,
                                        self.max_speed * time_scale)
                lead = min(eta * ship_speed, max(0.0, float(ship['remaining_m']) - 350.0))
                goal = stage[0] + lead * fx, stage[1] + lead * fy
                u_cmd = self.max_speed
        else:
            u_cmd = self.max_speed

        min_obstacle_dist = min(
            (box.distance(*position) for box in self.water_routes.boxes),
            default=self.shore_clearance_m,
        )
        shore_margin = HULL_CLEARANCE_M + 5.0
        returning = state in ('RETURNING', 'RELOADING', 'IDLE')
        rest_yaw = float(station['yaw'])
        approach_target = berth
        if returning and near_station:
            entry, entry_yaw = own_station.entry_pose(self.water_routes)
            if (distance_to_berth <= STATION_BOARD_RADIUS_M
                    or (math.dist(position, entry) <= STATION_BOARD_RADIUS_M
                        and abs(wrap_angle(byaw - entry_yaw)) <= math.radians(3.0)
                        and abs(speed) <= 0.2)):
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
        leaving_station = (
            not returning and near_station
            and min_obstacle_dist < self.shore_clearance_m + 15.0
            and self.water_routes.clear(position, offshore, shore_margin)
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
            # Smoothly scale shore_margin by actual obstacle distance instead of a binary jump
            shore_margin = clamp(
                min_obstacle_dist - 15.0,
                HULL_CLEARANCE_M + 5.0,
                self.shore_clearance_m,
            )
        if not path:
            return False
        wp = path[0]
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
        if u_cmd > 0.0:
            desired_yaw, clear_scale, safe, use_minimum = self._safe_heading(
                position, nominal_yaw, lookahead, shore_margin,
                motion, u_cmd, cargo_hulls, target_id,
                terminal=terminal,
                allow_minimum=not terminal and not final_approach,
            )
            u_cmd *= clear_scale
            dock_ready = dock_ready and terminal and len(path) == 1 and clear_scale >= 0.92 and safe
        else:
            desired_yaw = nominal_yaw
            use_minimum = False

        # Check available room along the current heading before applying more thrust.
        braking_distance = abs(speed) * 2.0 + 2.0
        coast = bx + braking_distance * math.cos(byaw), by + braking_distance * math.sin(byaw)
        if not self.water_routes.clear(start, coast, HULL_CLEARANCE_M):
            u_cmd = 0.0
            dock_ready = False

        yaw_err = wrap_angle(desired_yaw - byaw)
        cmd.x = self._forward_speed_command(u_cmd, yaw_err, use_minimum)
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
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()