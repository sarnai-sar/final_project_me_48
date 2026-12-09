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

        # Automatischen Pfad zum installierten cargo_ship-Modell ermitteln
        pkg_share = get_package_share_directory('final_project_me_48')
        default_sdf_path = os.path.join(pkg_share, 'models', 'cargo_ship', 'model.sdf')

        # ROS-2-Parameter (beim Start per --ros-args -p ... anpassbar)
        self.declare_parameter('world_name', 'bosporus_south_entrance')
        self.declare_parameter('model_sdf_path', default_sdf_path)
        self.declare_parameter('time_scale', 3.0)               # 3.0 = 3x Zeitraffer, 1.0 = Echtzeit
        self.declare_parameter('base_spawn_interval_sec', 180.0) # Echtzeit-Mittelwert (3 Min.)
        self.declare_parameter('base_spawn_jitter_sec', 35.0)    # Echtzeit-Variation (+/- 35 s)
        self.declare_parameter('min_headway_m', 600.0)           # Mindestabstand am Startpunkt
        self.declare_parameter('base_min_speed_mps', 5.5)        # ~10.7 kn in Echtzeit
        self.declare_parameter('base_max_speed_mps', 7.5)        # ~14.6 kn in Echtzeit

        self.world_name = self.get_parameter('world_name').value
        self.model_sdf_path = self.get_parameter('model_sdf_path').value
        self.time_scale = max(0.1, float(self.get_parameter('time_scale').value))
        self.mean_interval = float(self.get_parameter('base_spawn_interval_sec').value) / self.time_scale
        self.jitter = float(self.get_parameter('base_spawn_jitter_sec').value) / self.time_scale
        self.min_headway = float(self.get_parameter('min_headway_m').value)
        self.min_speed = float(self.get_parameter('base_min_speed_mps').value)
        self.max_speed = float(self.get_parameter('base_max_speed_mps').value)

        # Lineare Bosporus-Routen
        self.routes = {
            'northbound': RouteConfig(
                name='Route 1: Nordwaerts (Schwarzes Meer)',
                direction='northbound',
                start_x=-969.5,
                start_y=-6000.0,
                start_z=0.0,
                yaw=1.3200,
                qz=0.6131,
                qw=0.7900,
                ux=0.2482,
                uy=0.9687,
                length_m=12026.0,
            ),
            'southbound': RouteConfig(
                name='Route 2: Suedwaerts (Mittelmeer)',
                direction='southbound',
                start_x=1550.9,
                start_y=5650.0,
                start_z=0.0,
                yaw=-1.8216,
                qz=-0.7900,
                qw=0.6131,
                ux=-0.2482,
                uy=-0.9687,
                length_m=12026.0,
            ),
        }

        self.active_ships: dict[str, CargoShip] = {}
        self.ship_counter = 0

        now = time.monotonic()
        # Direkt zum Start je ein Schiff pro Richtung spawnen
        self.next_spawn_time = {
            'northbound': now,
            'southbound': now + 3.0,
        }

        # JSON-Telemetrie für Lotsenboot-Regler & Monitoring
        self.traffic_pub = self.create_publisher(String, '/traffic/ships', 10)

        # Steuer- & Telemetrie-Takt (5 Hz für saubere Positions-Updates bei skaliertem Speed)
        self.dt = 0.2
        self.control_timer = self.create_timer(self.dt, self.update_loop)

        self.get_logger().info(
            f'TrafficManager aktiv | time_scale={self.time_scale}x | '
            f'Intervall={self.mean_interval:.1f}s +/- {self.jitter:.1f}s | '
            f'SDF={self.model_sdf_path}'
        )

    def _schedule_next_spawn(self, direction: str, now: float):
        delta = max(8.0, self.mean_interval + random.uniform(-self.jitter, self.jitter))
        self.next_spawn_time[direction] = now + delta
        self.get_logger().info(f'Naechstes Schiff ({direction}) in {delta:.1f}s geplant.')

    def _is_entry_clear(self, direction: str) -> bool:
        for ship in self.active_ships.values():
            if ship.route.direction == direction and ship.progress_m < self.min_headway:
                return False
        return True

    def _spawn_ship(self, direction: str, now: float):
        if not self._is_entry_clear(direction):
            self.next_spawn_time[direction] = now + 5.0
            return

        self.ship_counter += 1
        route = self.routes[direction]
        ship_id = f'cargo_{direction}_{self.ship_counter:03d}'
        base_speed = round(random.uniform(self.min_speed, self.max_speed), 2)
        effective_speed = round(base_speed * self.time_scale, 2)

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
                    base_speed=base_speed,
                    effective_speed=effective_speed,
                    x=route.start_x,
                    y=route.start_y,
                    progress_m=0.0,
                    spawn_time=now,
                    needs_pilot=True,
                )
                self.active_ships[ship_id] = ship
                self._send_velocity(ship_id, effective_speed)
                self.get_logger().info(
                    f'Gespawnt: {ship_id} | Spur: {direction} | '
                    f'Speed: {effective_speed} m/s ({base_speed} m/s Echtzeit)'
                )
                self._schedule_next_spawn(direction, now)
            else:
                self.get_logger().warn(
                    f'Spawn wartet auf Gazebo (laeuft Play?): {res.stdout.strip()}'
                )
                self.next_spawn_time[direction] = now + 5.0
        except Exception as exc:
            self.get_logger().error(f'Spawn-Fehler: {exc}')
            self.next_spawn_time[direction] = now + 5.0

    def _send_velocity(self, ship_id: str, speed: float):
        cmd = [
            'gz', 'topic',
            '-t', f'/model/{ship_id}/cmd_vel',
            '-m', 'gz.msgs.Twist',
            '-p', f'linear: {{x: {speed}, y: 0.0, z: 0.0}}, angular: {{z: 0.0}}',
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
        self.get_logger().info(f'Streckenende erreicht - Schiff entfernt: {ship_id}')

    def update_loop(self):
        now = time.monotonic()

        # 1. Spawns prüfen
        for direction in ('northbound', 'southbound'):
            if now >= self.next_spawn_time[direction]:
                self._spawn_ship(direction, now)

        # 2. Aktive Schiffe bewegen, prüfen und Telemetrie sammeln
        finished_ids = []
        ship_list_payload = []

        for ship_id, ship in self.active_ships.items():
            ship.progress_m += ship.effective_speed * self.dt
            ship.x = ship.route.start_x + ship.progress_m * ship.route.ux
            ship.y = ship.route.start_y + ship.progress_m * ship.route.uy

            if ship.progress_m >= ship.route.length_m:
                self._remove_ship(ship_id)
                finished_ids.append(ship_id)
                continue

            self._send_velocity(ship_id, ship.effective_speed)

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

        # 3. JSON auf /traffic/ships senden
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