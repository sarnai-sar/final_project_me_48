#!/usr/bin/env python3
import rclpy
from rclpy.node import Node


class BoatPhysicsNode(Node):
    def __init__(self):
        super().__init__('boat_physics')
        self.get_logger().info('Boat Physics Node erfolgreich gestartet!')

        # Beispiel: Timer, der alle 0.05s (20 Hz) die Physik berechnet
        self.timer = self.create_timer(0.05, self.update_physics)

    def update_physics(self):
        # Hier kommt eure Physik-Berechnung rein
        pass


def main(args=None):
    rclpy.init(args=args)
    node = BoatPhysicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()