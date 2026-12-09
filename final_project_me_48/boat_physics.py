#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import random
import math


class BoatPhysicsNode(Node):
    def __init__(self):
        super().__init__('boat_physics')

        # Declare parameters
        self.declare_parameter('boat_length', 8.0) # Length of the boat in meters
        self.declare_parameter('T_nomoto', 1.0) # Time constant for Nomoto model
        self.declare_parameter('K_nomoto', 1.6) # Gain for Nomoto model
        self.declare_parameter('T_throttle', 1.0) # Time constant for throttle response
        self.declare_parameter('time_step', 0.05) # Time step for physics update

        self.declare_parameter('cmd_topic', 'boat_cmd')
        self.declare_parameter('gazebo_topic', 'cmd_vel')
        self.declare_parameter('sim_speedup_factor', 10) # Factor for speeding up the simulated physics

        # Retrieve parameters
        self.boat_length = self.get_parameter('boat_length').value
        self.T_nomoto = self.get_parameter('T_nomoto').value
        self.K_nomoto = self.get_parameter('K_nomoto').value
        self.T_throttle = self.get_parameter('T_throttle').value
        self.dt = self.get_parameter('time_step').value
        
        cmd_topic = self.get_parameter('cmd_topic').value
        gazebo_topic = self.get_parameter('gazebo_topic').value
        self.sim_speedup_factor = self.get_parameter('sim_speedup_factor').value

        # Subscriber to receive commands for the boat
        self.command_subscription = self.create_subscription(
            Twist,
            cmd_topic,
            self.cmd_callback,
            10
        )

        # Publisher to send the updated velocity/yaw_rate to Gazebo
        self.gazebo_publisher = self.create_publisher(
            Twist,
            gazebo_topic,
            10
        )

        self.current_ruder_angle = 0.0
        self.current_throttle = 0.0
        self.current_velocity = 0.0
        self.current_yaw_rate = 0.0

        self.timer = self.create_timer(self.dt, self.update_physics)

        self.get_logger().info(
            f'BoatPhysicsNode gestartet (L={self.boat_length}m, T={self.T_nomoto}, K={self.K_nomoto})'
        )

    
    def update_physics(self):
        # Calculate current speeds T_nomoto and K_nomoto
        current_T_nomoto = self.T_nomoto * self.boat_length / max(abs(self.current_velocity), 0.1)  # Avoid division by zero
        current_K_nomoto = self.K_nomoto * self.current_velocity / self.boat_length

        # Update yaw rate and velocity with Euler integration
        yaw_rate = self.current_yaw_rate + self.sim_speedup_factor * self.dt * 1/current_T_nomoto * (current_K_nomoto * self.current_ruder_angle - self.current_yaw_rate)
        velocity = self.current_velocity + self.sim_speedup_factor * self.dt * 1/self.T_throttle * (self.current_throttle - self.current_velocity)

        # Add noise to the yaw rate and velocity to simulate disturbances
        yaw_disturbance_std = math.radians(0.15)  
        vel_disturbance_std = 0.05

        yaw_noise = math.sqrt(self.sim_speedup_factor * self.dt) * random.gauss(0, yaw_disturbance_std)
        vel_noise = math.sqrt(self.sim_speedup_factor * self.dt) * random.gauss(0, vel_disturbance_std)

        self.current_yaw_rate = yaw_rate + yaw_noise
        self.current_velocity = velocity + vel_noise


        # Publish the updated state to Gazebo
        output_msg = Twist()
        output_msg.linear.x = float(self.current_velocity)
        output_msg.angular.z = float(self.current_yaw_rate)
        self.gazebo_publisher.publish(output_msg)


    def cmd_callback(self, msg: Twist):
        self.current_ruder_angle = msg.angular.z
        self.current_throttle = msg.linear.x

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