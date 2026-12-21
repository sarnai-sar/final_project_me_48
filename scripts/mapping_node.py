#!/usr/bin/env python3
import json
import math
import os
import time
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from run_events import RunEvents


@dataclass
class OrientedBox2D:
    model_name: str
    box_name: str
    cx: float
    cy: float
    hx: float
    hy: float
    yaw: float


def quat_to_yaw(qz: float, qw: float) -> float:
    return math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)


def parse_pose(pose_text: str | None) -> tuple[float, float, float, float]:
    if not pose_text:
        return 0.0, 0.0, 0.0, 0.0
    vals = [float(v) for v in pose_text.strip().split()]
    vals += [0.0] * (6 - len(vals))
    return vals[0], vals[1], vals[2], vals[5]


def compose_pose_2d(
    px: float, py: float, pyaw: float, cx: float, cy: float, cyaw: float
) -> tuple[float, float, float]:
    wx = px + cx * math.cos(pyaw) - cy * math.sin(pyaw)
    wy = py + cx * math.sin(pyaw) + cy * math.cos(pyaw)
    wyaw = (pyaw + cyaw + math.pi) % (2.0 * math.pi) - math.pi
    return wx, wy, wyaw


class MappingNode(Node):
    """
    Parses static Bosporus shoreline/island collision geometry from bosporus_world.sdf
    and fuses /traffic/ships with /pilot_boat_i/odom into /mapping/world_state.
    """

    def __init__(self):
        super().__init__('mapping_node')
        self.events = RunEvents('mapping_node')

        pkg_share = get_package_share_directory('final_project_me_48')
        default_world_path = os.path.join(pkg_share, 'worlds', 'bosporus_world.sdf')

        self.declare_parameter('world_sdf_path', default_world_path)
        self.declare_parameter('fleet_ids', ['pilot_boat_1', 'pilot_boat_2'])
        # Cargo ship yellow boarding zone offset: x = -15.0 m, hull half-beam = 16.0 m + 5.5 m clearance
        self.declare_parameter('boarding_x_offset', -15.0)
        self.declare_parameter('boarding_y_offset', 21.5)

        self.world_sdf_path = self.get_parameter('world_sdf_path').value
        self.fleet_ids = list(self.get_parameter('fleet_ids').value)
        self.dock_dx = float(self.get_parameter('boarding_x_offset').value)
        self.dock_dy = float(self.get_parameter('boarding_y_offset').value)

        self.static_obstacles: list[OrientedBox2D] = self._load_world_obstacles(
            self.world_sdf_path
        )
        self.pilot_boats: dict[str, dict] = {}
        self.cargo_ships: list[dict] = []
        self.time_scale: float = 10.0

        self.create_subscription(String, '/traffic/ships', self._traffic_cb, 10)
        for bid in self.fleet_ids:
            self.create_subscription(
                Odometry,
                f'/{bid}/odom',
                lambda msg, boat_id=bid: self._odom_cb(boat_id, msg),
                10,
            )

        self.map_pub = self.create_publisher(String, '/mapping/world_state', 10)
        self.timer = self.create_timer(0.1, self._publish_world_state)  # 10 Hz

        self.events.emit('map_loaded', obstacle_count=len(self.static_obstacles), fleet_ids=self.fleet_ids)
        self.get_logger().info(
            f'MappingNode active | Loaded {len(self.static_obstacles)} shoreline boxes | '
            f'Tracking fleet={self.fleet_ids}'
        )

    def _load_world_obstacles(self, sdf_path: str) -> list[OrientedBox2D]:
        obstacles: list[OrientedBox2D] = []
        if not os.path.exists(sdf_path):
            self.get_logger().error(f'World SDF not found: {sdf_path}')
            return obstacles

        tree = ET.parse(sdf_path)
        root = tree.getroot()
        for model in root.findall('.//model'):
            m_name = model.attrib.get('name', 'unknown')
            if m_name == 'sea_surface':
                continue
            mx, my, mz, myaw = parse_pose(model.findtext('pose'))

            for link in model.findall('link'):
                lx, ly, lz, lyaw = parse_pose(link.findtext('pose'))
                base_x, base_y, base_yaw = compose_pose_2d(mx, my, myaw, lx, ly, lyaw)
                base_z = mz + lz

                for col in link.findall('collision'):
                    c_name = col.attrib.get('name', 'col')
                    cx, cy, cz, cyaw = parse_pose(col.findtext('pose'))
                    size_txt = col.findtext('geometry/box/size')
                    if not size_txt:
                        continue
                    sx, sy, sz = [float(v) for v in size_txt.strip().split()]
                    world_z_bottom = (base_z + cz) - 0.5 * sz
                    # Ignore elevated bridge decks high above vessel mast clearance
                    if world_z_bottom > 15.0:
                        continue

                    wx, wy, wyaw = compose_pose_2d(
                        base_x, base_y, base_yaw, cx, cy, cyaw
                    )
                    obstacles.append(
                        OrientedBox2D(
                            model_name=m_name,
                            box_name=c_name,
                            cx=round(wx, 2),
                            cy=round(wy, 2),
                            hx=round(0.5 * sx, 2),
                            hy=round(0.5 * sy, 2),
                            yaw=round(wyaw, 4),
                        )
                    )
        return obstacles

    def _odom_cb(self, boat_id: str, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quat_to_yaw(q.z, q.w)
        self.pilot_boats[boat_id] = {
            'id': boat_id,
            'sample_time': time.monotonic(),
            'x': round(p.x, 2),
            'y': round(p.y, 2),
            'yaw': round(yaw, 4),
            'speed': round(msg.twist.twist.linear.x, 2),
            'yaw_rate': round(msg.twist.twist.angular.z, 4),
        }

    def _traffic_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        self.time_scale = float(data.get('time_scale', 10.0))
        enriched = []
        for s in data.get('ships', []):
            sx = float(s['x'])
            sy = float(s['y'])
            syaw = float(s['yaw'])
            c, sn = math.cos(syaw), math.sin(syaw)

            # Port (+y) and Starboard (-y) yellow boarding zone docking targets
            port_x = sx + self.dock_dx * c - self.dock_dy * sn
            port_y = sy + self.dock_dx * sn + self.dock_dy * c
            stbd_x = sx + self.dock_dx * c - (-self.dock_dy) * sn
            stbd_y = sy + self.dock_dx * sn + (-self.dock_dy) * c

            ship_entry = dict(s)
            ship_entry['sample_time'] = float(data.get('timestamp', time.monotonic()))
            ship_entry['port_dock'] = {'x': round(port_x, 2), 'y': round(port_y, 2)}
            ship_entry['starboard_dock'] = {'x': round(stbd_x, 2), 'y': round(stbd_y, 2)}
            enriched.append(ship_entry)

        self.cargo_ships = enriched

    def _publish_world_state(self):
        payload = {
            'time_scale': self.time_scale,
            'pilot_boats': list(self.pilot_boats.values()),
            'cargo_ships': self.cargo_ships,
            'static_obstacles': [asdict(o) for o in self.static_obstacles],
        }
        out = String()
        out.data = json.dumps(payload)
        self.map_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = MappingNode()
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
