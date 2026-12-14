#!/usr/bin/env python3
import json
import math
import os
import random
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from pilot_navigation import CargoHull, HULL_CLEARANCE_M, STATIONS, OrientedBox2D

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.pose_pb2 import Pose as GzPose
    from gz.msgs10.boolean_pb2 import Boolean as GzBoolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory as GzEntityFactory
    GZ_PYTHON_AVAILABLE = True
except ImportError:
    GZ_PYTHON_AVAILABLE = False


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class PilotBoatState:
    boat_id: str
    x: float
    y: float
    z: float
    yaw: float
    u: float = 0.0
    r: float = 0.0
    u_cmd: float = 0.0
    delta_cmd: float = 0.0
    ready: bool = False
    pose_in_flight: bool = False
    last_pose_req_time: float = 0.0


def parse_pose(pose_text: str | None) -> tuple[float, float, float, float]:
    if not pose_text:
        return 0.0, 0.0, 0.0, 0.0
    vals = [float(v) for v in pose_text.strip().split()]
    vals += [0.0] * (6 - len(vals))
    return vals[0], vals[1], vals[2], vals[5]


def compose_2d(px: float, py: float, pyaw: float, cx: float, cy: float, cyaw: float):
    wx = px + cx * math.cos(pyaw) - cy * math.sin(pyaw)
    wy = py + cx * math.sin(pyaw) + cy * math.cos(pyaw)
    wyaw = wrap_angle(pyaw + cyaw)
    return wx, wy, wyaw


class BoatPhysicsNode(Node):
    def __init__(self):
        super().__init__('boat_physics_node')

        pkg_share = get_package_share_directory('final_project_me_48')
        default_sdf_path = os.path.join(pkg_share, 'models', 'pilot_boat', 'model.sdf')
        default_world_path = os.path.join(pkg_share, 'worlds', 'bosporus_world.sdf')

        self.declare_parameter('world_name', 'bosporus_south_entrance')
        self.declare_parameter('model_sdf_path', default_sdf_path)
        self.declare_parameter('world_sdf_path', default_world_path)
        self.declare_parameter('time_scale', 10.0)
        self.declare_parameter('nomoto_K', 0.36)
        self.declare_parameter('nomoto_T', 1.35)
        self.declare_parameter('boat_length_m', 18.0)
        self.declare_parameter('min_steering_speed_mps', 3.0)
        self.declare_parameter('surge_tau', 1.5)
        self.declare_parameter('max_speed_mps', 12.5)
        self.declare_parameter('min_speed_mps', -3.0)
        self.declare_parameter('max_rudder_rad', 0.6109)

        self.world_name = self.get_parameter('world_name').value
        self.model_sdf_path = self.get_parameter('model_sdf_path').value
        self.world_sdf_path = self.get_parameter('world_sdf_path').value
        self.time_scale = max(0.1, float(self.get_parameter('time_scale').value))
        self.K = float(self.get_parameter('nomoto_K').value)
        self.T = max(0.05, float(self.get_parameter('nomoto_T').value))
        self.boat_length = max(0.1, float(self.get_parameter('boat_length_m').value))
        self.min_steering_speed = max(
            0.1, float(self.get_parameter('min_steering_speed_mps').value)
        )
        self.tau_u = max(0.05, float(self.get_parameter('surge_tau').value))
        self.max_u = float(self.get_parameter('max_speed_mps').value)
        self.min_u = float(self.get_parameter('min_speed_mps').value)
        self.max_delta = float(self.get_parameter('max_rudder_rad').value)

        self.land_boxes = self._load_land_boxes(self.world_sdf_path)
        if not self.land_boxes:
            raise RuntimeError(f'No shoreline collision boxes in {self.world_sdf_path}')
        self.active_ships: list[dict] = []
        self.traffic_sample_time = 0.0

        self.set_pose_service = f'/world/{self.world_name}/set_pose'
        self.create_service = f'/world/{self.world_name}/create'
        if not GZ_PYTHON_AVAILABLE:
            raise RuntimeError('Boat physics requires gz.transport13 and gz.msgs10')
        self.gz_node = GzNode()

        with open(self.model_sdf_path, 'r', encoding='utf-8') as f:
            self.static_sdf_xml = f.read().replace(
                '<static>false</static>', '<static>true</static>'
            )

        self.boats = {}
        for boat_id, station in STATIONS.items():
            point = (station.x, station.y)
            if any(box.intersects(point, point, HULL_CLEARANCE_M) for box in self.land_boxes):
                raise ValueError(f'Station for {boat_id} is inside a shoreline exclusion zone')
            self.boats[boat_id] = PilotBoatState(
                boat_id=boat_id, x=station.x, y=station.y, z=0.0, yaw=station.yaw,
            )

        self.odom_pubs = {}
        for boat_id in self.boats:
            self.odom_pubs[boat_id] = self.create_publisher(
                Odometry, f'/{boat_id}/odom', 10
            )
            self.create_subscription(
                Vector3,
                f'/{boat_id}/cmd_actuator',
                lambda msg, bid=boat_id: self._actuator_cb(bid, msg),
                10,
            )
            self.create_subscription(
                Twist,
                f'/{boat_id}/cmd_vel',
                lambda msg, bid=boat_id: self._twist_cb(bid, msg),
                10,
            )

        self.create_subscription(String, '/traffic/ships', self._traffic_cb, 10)

        for boat in self.boats.values():
            self._ensure_spawned(boat)

        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.step_physics)
        self.get_logger().info(
            f'BoatPhysicsNode active | Land colliders={len(self.land_boxes)}'
        )

    def _traffic_cb(self, msg: String):
        try:
            traffic = json.loads(msg.data)
            self.traffic_sample_time = float(traffic.get('timestamp', time.monotonic()))
            self.active_ships = traffic.get('ships', [])
        except json.JSONDecodeError:
            pass

    def _load_land_boxes(self, sdf_path: str) -> list[OrientedBox2D]:
        boxes: list[OrientedBox2D] = []
        if not os.path.exists(sdf_path):
            return boxes
        root = ET.parse(sdf_path).getroot()
        for model in root.findall('.//model'):
            if model.attrib.get('name', '') == 'sea_surface':
                continue
            mx, my, mz, myaw = parse_pose(model.findtext('pose'))
            for link in model.findall('link'):
                lx, ly, lz, lyaw = parse_pose(link.findtext('pose'))
                bx, by, byaw = compose_2d(mx, my, myaw, lx, ly, lyaw)
                bz = mz + lz
                for col in link.findall('collision'):
                    cx, cy, cz, cyaw = parse_pose(col.findtext('pose'))
                    st = col.findtext('geometry/box/size')
                    if not st:
                        continue
                    sx, sy, sz = [float(v) for v in st.strip().split()]
                    if (bz + cz) - 0.5 * sz > 15.0:
                        continue
                    wx, wy, wyaw = compose_2d(bx, by, byaw, cx, cy, cyaw)
                    boxes.append(OrientedBox2D(wx, wy, 0.5 * sx, 0.5 * sy, wyaw))
        return boxes

    def _enforce_hard_boundaries(self, boat: PilotBoatState, previous_position, cargo_hulls=()):
        for hull in cargo_hulls:
            end = (boat.x, boat.y)
            relative_end = hull.relative(end, self.dt)
            exclusion = hull.pilot_exclusion(boat.yaw, margin=0.25)
            contact = exclusion.entry_fraction(previous_position, relative_end)
            if contact is None:
                continue

            hit = (previous_position[0] + contact * (relative_end[0] - previous_position[0]),
                   previous_position[1] + contact * (relative_end[1] - previous_position[1]))
            lx, ly = exclusion.local(*hit)
            if exclusion.hx - abs(lx) < exclusion.hy - abs(ly):
                lx = math.copysign(exclusion.hx + 0.05, lx)
            else:
                ly = math.copysign(exclusion.hy + 0.05, ly)

            c, s = math.cos(exclusion.yaw), math.sin(exclusion.yaw)
            boat.x = exclusion.cx + lx * c - ly * s + hull.vx * self.dt
            boat.y = exclusion.cy + lx * s + ly * c + hull.vy * self.dt
            boat.u = 0.0
            self.get_logger().warn(
                f'[{boat.boat_id}] Cargo hull guard: {hull.ship_id} at '
                f'x={boat.x:.1f}, y={boat.y:.1f}', throttle_duration_sec=1.0
            )

        end = (boat.x, boat.y)
        if any(box.intersects(previous_position, end, HULL_CLEARANCE_M)
               for box in self.land_boxes):
            boat.x, boat.y = previous_position
            boat.u = 0.0

    def _ensure_spawned(self, boat: PilotBoatState):
        qz = math.sin(boat.yaw / 2.0)
        qw = math.cos(boat.yaw / 2.0)
        req = GzEntityFactory()
        req.sdf = self.static_sdf_xml
        req.name = boat.boat_id
        req.allow_renaming = False
        req.pose.position.x = boat.x
        req.pose.position.y = boat.y
        req.pose.position.z = boat.z
        req.pose.orientation.z = qz
        req.pose.orientation.w = qw

        ok, rep = self.gz_node.request(
            self.create_service, req, GzEntityFactory, GzBoolean, 2000
        )
        if ok and rep.data:
            boat.ready = True
            self._set_gz_pose(boat)
            return

        # A node restart can leave the named boat in the running world.
        ok, rep = self.gz_node.request(
            self.set_pose_service, self._pose_message(boat), GzPose, GzBoolean, 50
        )
        boat.ready = bool(ok and rep.data)

    def _actuator_cb(self, boat_id: str, msg: Vector3):
        boat = self.boats[boat_id]
        boat.u_cmd = max(self.min_u, min(self.max_u, float(msg.x)))
        boat.delta_cmd = max(-self.max_delta, min(self.max_delta, float(msg.y)))

    def _twist_cb(self, boat_id: str, msg: Twist):
        boat = self.boats[boat_id]
        boat.u_cmd = max(self.min_u, min(self.max_u, float(msg.linear.x)))
        delta_equiv = float(msg.angular.z) / max(0.01, self.K)
        boat.delta_cmd = max(-self.max_delta, min(self.max_delta, delta_equiv))

    def _pose_message(self, boat: PilotBoatState):
        pose = GzPose()
        pose.name = boat.boat_id
        pose.position.x = boat.x
        pose.position.y = boat.y
        pose.position.z = boat.z
        pose.orientation.z = math.sin(boat.yaw / 2.0)
        pose.orientation.w = math.cos(boat.yaw / 2.0)
        return pose

    def _set_gz_pose(self, boat: PilotBoatState):
        now = time.monotonic()
        if boat.pose_in_flight and (now - boat.last_pose_req_time) < 0.05:
            return

        pose_msg = self._pose_message(boat)
        if hasattr(self.gz_node, 'request_async'):
            boat.pose_in_flight = True
            boat.last_pose_req_time = now

            def _done_cb(*_args, b=boat):
                b.pose_in_flight = False

            self.gz_node.request_async(
                self.set_pose_service, pose_msg, GzPose, GzBoolean, _done_cb
            )
        else:
            self.gz_node.request(
                self.set_pose_service, pose_msg, GzPose, GzBoolean, 15
            )

    def _publish_odom(self, boat: PilotBoatState):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.child_frame_id = f'{boat.boat_id}/base_link'
        msg.pose.pose.position.x = boat.x
        msg.pose.pose.position.y = boat.y
        msg.pose.pose.position.z = boat.z
        msg.pose.pose.orientation.z = math.sin(boat.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(boat.yaw / 2.0)
        msg.twist.twist.linear.x = boat.u * self.time_scale
        msg.twist.twist.angular.z = boat.r * self.time_scale
        self.odom_pubs[boat.boat_id].publish(msg)

    def step_physics(self):
        dt_sim = self.dt * self.time_scale
        age = min(0.45, max(0.0, time.monotonic() - self.traffic_sample_time - self.dt))
        cargo_hulls = [CargoHull.at_sample_age(ship, age) for ship in self.active_ships]
        for boat in self.boats.values():
            if not boat.ready:
                self._ensure_spawned(boat)
                continue

            du = (boat.u_cmd - boat.u) / self.tau_u
            boat.u += du * dt_sim

            steering_speed = max(abs(boat.u), self.min_steering_speed)
            speed_sign = -1.0 if boat.u < -0.05 else 1.0
            current_T = self.T * self.boat_length / steering_speed
            current_K = self.K * speed_sign * steering_speed / self.boat_length
            dr = (current_K * boat.delta_cmd - boat.r) / current_T
            boat.r += dr * dt_sim

            # Add some random noise to the boat's position and yaw to simulate environmental effects
            noise_speed_factor = min(abs(boat.u) / 1.0, 1.0)
            boat.r += math.sqrt(dt_sim) * random.gauss(
                0.0, math.radians(0.15) * noise_speed_factor
            )
            boat.u += math.sqrt(dt_sim) * random.gauss(0.0, 0.05)

            previous_position = (boat.x, boat.y)
            boat.yaw = wrap_angle(boat.yaw + boat.r * dt_sim)
            boat.x += boat.u * math.cos(boat.yaw) * dt_sim
            boat.y += boat.u * math.sin(boat.yaw) * dt_sim

            self._enforce_hard_boundaries(boat, previous_position, cargo_hulls)
            self._set_gz_pose(boat)
            self._publish_odom(boat)


def main(args=None):
    rclpy.init(args=args)
    node = BoatPhysicsNode()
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
