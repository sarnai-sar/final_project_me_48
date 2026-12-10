#!/usr/bin/env python3
import json
import os
import random
import subprocess
import time
from dataclasses import dataclass

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# Native Gazebo Harmonic Python bindings for smooth 25 Hz pose updates without CLI overhead
try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.pose_pb2 import Pose as GzPose
    from gz.msgs10.boolean_pb2 import Boolean as GzBoolean
    GZ_PYTHON_AVAILABLE = True
except ImportError:
    GZ_PYTHON_AVAILABLE = False


@dataclass
class RouteConfig:
    name: str
    direction: str
    start_x: float
    start_y: float
    start_z: float
    yaw: float
    qz: float
    qw: float
    ux: float
    uy: float
    length_m: float


@dataclass
class CargoShip:
    ship_id: str
    route: RouteConfig
    base_speed: float
    effective_speed: float
    x: float
    y: float
    progress_m: float
    spawn_time: float
    needs_pilot: bool = True


class TrafficManagerNode(Node):
    def __init__(self):
        super().__init__('traffic_manager_node')

        pkg_share = get_package_share_directory('final_project_me_48')
        default_sdf_path = os.path.join(pkg_share, 'models', 'cargo_ship', 'model.sdf')

        # Configurable ROS 2 parameters
        self.declare_parameter('world_name', 'bosporus_south_entrance')
        self.declare_parameter('model_sdf_path', default_sdf_path)
        self.declare_parameter('time_scale', 10.0)      # !!!!! the time factor
        self.declare_parameter('base_spawn_interval_sec', 360.0)  # 6 min real-time mean interval
        self.declare_parameter('base_spawn_jitter_sec', 60.0)     # +/- 1 min random variation
        # Minimum center-to-center separation preserved along the entire route
        # (leaves ~925 m of open water between 175 m hulls for safe pilot boat docking maneuvers)
        self.declare_parameter('min_maneuver_gap_m', 1100.0)
        self.declare_parameter('base_min_speed_mps', 5.5)         # ~10.7 knots real-time
        self.declare_parameter('base_max_speed_mps', 7.5)         # ~14.6 knots real-time

        self.world_name = self.get_parameter('world_name').value
        self.model_sdf_path = self.get_parameter('model_sdf_path').value
        self.time_scale = max(0.1, float(self.get_parameter('time_scale').value))
        self.mean_interval = float(self.get_parameter('base_spawn_interval_sec').value) / self.time_scale
        self.jitter = float(self.get_parameter('base_spawn_jitter_sec').value) / self.time_scale
        self.min_maneuver_gap = float(self.get_parameter('min_maneuver_gap_m').value)
        self.min_speed = float(self.get_parameter('base_min_speed_mps').value)
        self.max_speed = float(self.get_parameter('base_max_speed_mps').value)

        # Initialize Gazebo Transport node
        self.set_pose_service = f'/world/{self.world_name}/set_pose'
        if GZ_PYTHON_AVAILABLE:
            self.gz_node = GzNode()
            self.get_logger().info('Using native gz.transport13 for 25 Hz set_pose updates.')
        else:
            self.gz_node = None
            self.get_logger().warn('gz.transport13 not found - falling back to gz CLI subprocess.')

        # Linear Bosporus transit routes (~20.3 km total):
        # - South boundary extended deep into the Marmara Sea (y = -14000.0)
        # - North boundary kept at the First Bosporus Bridge (y = 5650.0)
        # - Southbound lane shifted +220 m east toward channel center to clear the Fatih peninsula
        self.routes = {
            'northbound': RouteConfig(
                name='Route 1: Northbound (Deep Marmara Sea -> First Bridge)',
                direction='northbound',
                start_x=-3018.8,
                start_y=-14000.0,
                start_z=0.0,
                yaw=1.3200,
                qz=0.6131,
                qw=0.7900,
                ux=0.2482,
                uy=0.9687,
                length_m=20285.0,
            ),
            'southbound': RouteConfig(
                name='Route 2: Southbound (First Bridge -> Deep Marmara Sea)',
                direction='southbound',
                start_x=1770.9,
                start_y=5650.0,
                start_z=0.0,
                yaw=-1.8216,
                qz=-0.7900,
                qw=0.6131,
                ux=-0.2482,
                uy=-0.9687,
                length_m=20285.0,
            ),
        }

        self.active_ships: dict[str, CargoShip] = {}
        self.ship_counter = 0

        now = time.monotonic()
        self.next_spawn_time = {
            'northbound': now,
            'southbound': now + 5.0,
        }

        # JSON telemetry publisher for pilot boat planner and monitoring
        self.traffic_pub = self.create_publisher(String, '/traffic/ships', 10)

        # 25 Hz (dt = 0.04 s) loop for smooth kinematic pose updates
        self.dt = 0.04
        self.tick_count = 0
        self.control_timer = self.create_timer(self.dt, self.update_loop)

        self.get_logger().info(
            f'TrafficManager active | time_scale={self.time_scale}x | '
            f'Interval={self.mean_interval:.1f}s +/- {self.jitter:.1f}s | '
            f'Min maneuver gap={self.min_maneuver_gap:.0f}m (constant speed)'
        )

    def _schedule_next_spawn(self, direction: str, now: float):
        delta = max(15.0, self.mean_interval + random.uniform(-self.jitter, self.jitter))
        self.next_spawn_time[direction] = now + delta
        self.get_logger().info(f'Next {direction} ship scheduled in {delta:.1f}s.')

    def _compute_safe_constant_speed(self, direction: str, desired_base_speed: float) -> float | None:
        """
        Ensures a newly spawned ship maintains a strictly constant speed while
        guaranteeing at least `min_maneuver_gap_m` separation from the preceding
        vessel at every point along the entire route (from entry to exit).
        Returns a safe constant real-time speed, or None if the spawn must wait.
        """
        route = self.routes[direction]
        lane_ships = [
            s for s in self.active_ships.values() if s.route.direction == direction
        ]
        if not lane_ships:
            return desired_base_speed

        # Most recently spawned (trailing) vessel on this lane
        leader = min(lane_ships, key=lambda s: s.progress_m)

        # 1. Guarantee minimum maneuver gap at the entry point
        if leader.progress_m < self.min_maneuver_gap:
            return None

        # 2. Remaining real-time seconds until the leader exits the route
        remaining_leader_m = route.length_m - leader.progress_m
        time_leader_to_exit = remaining_leader_m / leader.base_speed

        # 3. Guarantee minimum maneuver gap all the way to the route exit
        max_allowed_speed = (route.length_m - self.min_maneuver_gap) / time_leader_to_exit

        if max_allowed_speed < self.min_speed:
            return None

        return round(min(desired_base_speed, max_allowed_speed), 2)

    def _spawn_ship(self, direction: str, now: float):
        desired_base_speed = round(random.uniform(self.min_speed, self.max_speed), 2)
        safe_base_speed = self._compute_safe_constant_speed(direction, desired_base_speed)

        if safe_base_speed is None:
            # Preceding ship needs more lead distance -> retry in 10 seconds
            self.next_spawn_time[direction] = now + 10.0
            return

        self.ship_counter += 1
        route = self.routes[direction]
        ship_id = f'cargo_{direction}_{self.ship_counter:03d}'
        effective_speed = round(safe_base_speed * self.time_scale, 2)

        req_str = (
            f'sdf_filename: "{self.model_sdf_path}", '
            f'name: "{ship_id}", '
            f'pose: {{'
            f'position: {{x: {route.start_x}, y: {route.start_y}, z: {route.start_z}}}, '
            f'orientation: {{x: 0.0, y: 0.0, z: {route.qz}, w: {route.qw}}}'
            f'}}'
        )

        cmd = [
            'gz', 'service',
            '-s', f'/world/{self.world_name}/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '2000',
            '--req', req_str,
        ]

        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=3.0)
            if 'data: true' in res.stdout:
                ship = CargoShip(
                    ship_id=ship_id,
                    route=route,
                    base_speed=safe_base_speed,
                    effective_speed=effective_speed,
                    x=route.start_x,
                    y=route.start_y,
                    progress_m=0.0,
                    spawn_time=now,
                    needs_pilot=True,
                )
                self.active_ships[ship_id] = ship
                self._set_pose(ship)
                self.get_logger().info(
                    f'Spawned: {ship_id} | Lane: {direction} | '
                    f'Constant speed: {effective_speed} m/s ({safe_base_speed} m/s real-time)'
                )
                self._schedule_next_spawn(direction, now)
            else:
                self.get_logger().warn(
                    f'Spawn waiting for Gazebo (is simulation playing?): {res.stdout.strip()}'
                )
                self.next_spawn_time[direction] = now + 5.0
        except Exception as exc:
            self.get_logger().error(f'Spawn error: {exc}')
            self.next_spawn_time[direction] = now + 5.0

    def _set_pose(self, ship: CargoShip):
        if self.gz_node is not None:
            pose_msg = GzPose()
            pose_msg.name = ship.ship_id
            pose_msg.position.x = ship.x
            pose_msg.position.y = ship.y
            pose_msg.position.z = ship.route.start_z
            pose_msg.orientation.x = 0.0
            pose_msg.orientation.y = 0.0
            pose_msg.orientation.z = ship.route.qz
            pose_msg.orientation.w = ship.route.qw
            self.gz_node.request(
                self.set_pose_service, pose_msg, GzPose, GzBoolean, 50
            )
        else:
            req_str = (
                f'name: "{ship.ship_id}", '
                f'position: {{x: {ship.x:.3f}, y: {ship.y:.3f}, z: {ship.route.start_z:.3f}}}, '
                f'orientation: {{x: 0.0, y: 0.0, z: {ship.route.qz}, w: {ship.route.qw}}}'
            )
            cmd = [
                'gz', 'service', '-s', self.set_pose_service,
                '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                '--timeout', '200', '--req', req_str,
            ]
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def _remove_ship(self, ship_id: str):
        req_str = f'name: "{ship_id}", type: MODEL'
        cmd = [
            'gz', 'service',
            '-s', f'/world/{self.world_name}/remove',
            '--reqtype', 'gz.msgs.Entity',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '2000',
            '--req', req_str,
        ]
        subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.get_logger().info(f'Route completed - despawned ship: {ship_id}')

    def update_loop(self):
        now = time.monotonic()
        self.tick_count += 1

        # 1. Check scheduled spawns for both lanes
        for direction in ('northbound', 'southbound'):
            if now >= self.next_spawn_time[direction]:
                self._spawn_ship(direction, now)

        # 2. Advance active ships at constant speed and update Gazebo poses at 25 Hz
        finished_ids = []
        ship_list_payload = []
        publish_telemetry = (self.tick_count % 5 == 0)  # Publish ROS 2 telemetry at 5 Hz

        for ship_id, ship in self.active_ships.items():
            ship.progress_m += ship.effective_speed * self.dt
            ship.x = ship.route.start_x + ship.progress_m * ship.route.ux
            ship.y = ship.route.start_y + ship.progress_m * ship.route.uy

            if ship.progress_m >= ship.route.length_m:
                self._remove_ship(ship_id)
                finished_ids.append(ship_id)
                continue

            self._set_pose(ship)

            if publish_telemetry:
                ship_list_payload.append({
                    'id': ship.ship_id,
                    'direction': ship.route.direction,
                    'x': round(ship.x, 2),
                    'y': round(ship.y, 2),
                    'z': ship.route.start_z,
                    'yaw': ship.route.yaw,
                    'speed': ship.effective_speed,
                    'base_speed': ship.base_speed,
                    'progress_m': round(ship.progress_m, 1),
                    'remaining_m': round(ship.route.length_m - ship.progress_m, 1),
                    'needs_pilot': ship.needs_pilot,
                })

        for ship_id in finished_ids:
            del self.active_ships[ship_id]

        # 3. Publish active vessel list as JSON on /traffic/ships
        if publish_telemetry:
            msg = String()
            msg.data = json.dumps({
                'timestamp': round(now, 2),
                'time_scale': self.time_scale,
                'active_count': len(ship_list_payload),
                'ships': ship_list_payload,
            })
            self.traffic_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrafficManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()