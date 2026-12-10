#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from ros_gz_interfaces.srv import SpawnEntity
from ament_index_python.packages import get_package_share_directory
import os

import random
import math
import numbers
import xml.etree.ElementTree as ET


class BoatPhysicsNode(Node):
    def __init__(self):
        super().__init__('boat_physics')

        # Declare parameters
        self.declare_parameter('boat_name', 'boat')
        self.declare_parameter('world_name', 'bosporus_south_entrance')
        default_sdf = os.path.join(
                get_package_share_directory('final_project_me_48'),
                'models', 'pilot_boat', 'model.sdf')
        self.declare_parameter('sdf_path', default_sdf)
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_yaw', 0.0)

        self.declare_parameter('boat_length', 8.0) # Length of the boat in meters
        self.declare_parameter('T_nomoto', 1.0) # Time constant for Nomoto model
        self.declare_parameter('K_nomoto', 1.6) # Gain for Nomoto model
        self.declare_parameter('T_throttle', 1.0) # Time constant for throttle response
        self.declare_parameter('time_step', 0.05) # Time step for physics update

        self.declare_parameter('cmd_topic', 'boat_cmd')
        self.declare_parameter('gazebo_topic', '')
        self.declare_parameter('sim_speedup_factor', 10.0) # Factor for speeding up the simulated physics

        # Retrieve parameters
        self.boat_name = self.get_parameter('boat_name').value
        self.world_name = self.get_parameter('world_name').value

        self.boat_length = self.get_parameter('boat_length').value
        self.T_nomoto = self.get_parameter('T_nomoto').value
        self.K_nomoto = self.get_parameter('K_nomoto').value
        self.T_throttle = self.get_parameter('T_throttle').value
        self.dt = self.get_parameter('time_step').value
        
        cmd_topic = self.get_parameter('cmd_topic').value
        gazebo_topic = self.get_parameter('gazebo_topic').value
        if not gazebo_topic:
            gazebo_topic = f'/model/{self.boat_name}/cmd_vel'
        self.gazebo_topic = gazebo_topic
        self.sim_speedup_factor = self.get_parameter('sim_speedup_factor').value

        self.boat_length = self._validated_positive_parameter(
            'boat_length', self.boat_length)
        self.T_nomoto = self._validated_positive_parameter(
            'T_nomoto', self.T_nomoto)
        self.T_throttle = self._validated_positive_parameter(
            'T_throttle', self.T_throttle)
        self.dt = self._validated_positive_parameter(
            'time_step', self.dt)
        self.sim_speedup_factor = self._validated_positive_parameter(
            'sim_speedup_factor', self.sim_speedup_factor)

        if not isinstance(self.K_nomoto, numbers.Real) or not math.isfinite(
                float(self.K_nomoto)):
            raise ValueError(
                'Parameter K_nomoto must be a finite number')
        self.K_nomoto = float(self.K_nomoto)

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

        # Spawn the boat in Gazebo
        if not self.spawn_boat():
            self.get_logger().error('Spawning the boat failed')

        # Set up a timer to update the physics at regular intervals    
        self.timer = self.create_timer(self.dt, self.update_physics)

        self.get_logger().info(
            f'BoatPhysicsNode started: '
            f'(L={self.boat_length}m, T={self.T_nomoto}, K={self.K_nomoto}, '
            f'Faktor={self.sim_speedup_factor})'
        )

    def _validated_positive_parameter(self, name, value):
        if (not isinstance(value, numbers.Real)
                or not math.isfinite(float(value))
                or float(value) <= 0.0):
            raise ValueError(
                f'Parameter {name} must be a finite number greater than zero')
        return float(value)

    def spawn_boat(self):
        client = self.create_client(SpawnEntity, f'/world/{self.world_name}/create')
        if not client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('Spawn service not available (is the bridge running?)')
            return False

        yaw = self.get_parameter('spawn_yaw').value
        req = SpawnEntity.Request()
        req.entity_factory.name = self.boat_name
        sdf_path = self.get_parameter('sdf_path').value
        sdf_root = ET.parse(sdf_path).getroot()
        velocity_plugin = next(
            (plugin for plugin in sdf_root.iter('plugin')
             if plugin.get('name') == 'gz::sim::systems::VelocityControl'),
            None,
        )
        if velocity_plugin is None or velocity_plugin.find('topic') is None:
            raise RuntimeError(
                f'VelocityControl plugin/topic not found in SDF: {sdf_path}')
        velocity_plugin.find('topic').text = self.gazebo_topic
        req.entity_factory.sdf = ET.tostring(sdf_root, encoding='unicode')
        req.entity_factory.pose.position.x = self.get_parameter('spawn_x').value
        req.entity_factory.pose.position.y = self.get_parameter('spawn_y').value
        req.entity_factory.pose.orientation.z = math.sin(yaw / 2.0)
        req.entity_factory.pose.orientation.w = math.cos(yaw / 2.0)
        req.entity_factory.allow_renaming = False

        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        result = future.result()
        return result is not None and result.success

    
    def update_physics(self):
        # Calculate current speeds T_nomoto and K_nomoto
        current_T_nomoto = self.T_nomoto * self.boat_length / max(abs(self.current_velocity), 0.1)  # Avoid division by zero
        current_K_nomoto = self.K_nomoto * self.current_velocity / self.boat_length

        # Update yaw rate and velocity with Euler integration
        effective_dt = self.sim_speedup_factor * self.dt
        yaw_rate = self.current_yaw_rate + effective_dt / current_T_nomoto * (
            current_K_nomoto * self.current_ruder_angle
            - self.current_yaw_rate
        )
        velocity = self.current_velocity + effective_dt / self.T_throttle * (
            self.current_throttle - self.current_velocity
        )

        # Add noise to the yaw rate and velocity to simulate disturbances
        yaw_disturbance_std = math.radians(0.15)  
        vel_disturbance_std = 0.05

        disturbance_speed_factor = min(abs(self.current_velocity) / 1.0, 1.0) # Suppress noise at low speeds
        yaw_disturbance_std *= disturbance_speed_factor

        yaw_noise = math.sqrt(self.sim_speedup_factor * self.dt) * random.gauss(0, yaw_disturbance_std)
        vel_noise = math.sqrt(self.sim_speedup_factor * self.dt) * random.gauss(0, vel_disturbance_std)

        self.current_yaw_rate = yaw_rate + yaw_noise
        self.current_velocity = velocity + vel_noise


        # Publish the updated state to Gazebo
        output_msg = Twist()
        output_msg.linear.x = float(self.sim_speedup_factor * self.current_velocity)
        output_msg.angular.z = float(self.sim_speedup_factor * self.current_yaw_rate)
        self.gazebo_publisher.publish(output_msg)


    def cmd_callback(self, msg: Twist):
        rudder_angle = float(msg.angular.z)
        throttle = float(msg.linear.x)

        if math.isfinite(rudder_angle) and math.isfinite(throttle):
            self.current_ruder_angle = rudder_angle
            self.current_throttle = throttle
        else:
            self.get_logger().warn(
                'Ignoring command containing NaN or infinite values')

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