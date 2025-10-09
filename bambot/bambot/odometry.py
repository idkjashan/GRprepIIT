#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import math
from scipy.spatial.transform import Rotation

from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
import tf2_ros

class KiwiWheelOdometryNode(Node):
    """
    Calculates and publishes wheel odometry for a 3-wheeled Kiwi drive robot.
    This version includes a choice of Euler or Runge-Kutta 2 integration methods
    to improve mathematical accuracy.
    """
    def __init__(self):
        super().__init__('kiwi_wheel_odometry_node')
        self.get_logger().info("Starting Kiwi Wheel Odometry Node...")

        # --- Parameters ---
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('robot_radius', 0.277)
        self.declare_parameter('wheel_names', ['right_wheel_joint', 'back_wheel_joint', 'left_wheel_joint'])
        self.declare_parameter('odom_frame_id', 'odomwheel')
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('integration_method', 'runge_kutta2') # Options: 'euler', 'runge_kutta2'

        self.wheel_radius = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.robot_radius = self.get_parameter('robot_radius').get_parameter_value().double_value
        self.wheel_names = self.get_parameter('wheel_names').get_parameter_value().string_array_value
        self.odom_frame = self.get_parameter('odom_frame_id').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame_id').get_parameter_value().string_value
        self.publish_tf = self.get_parameter('publish_tf').get_parameter_value().bool_value
        self.integration_method = self.get_parameter('integration_method').get_parameter_value().string_value

        self.get_logger().info(f"Using '{self.integration_method}' integration method.")

        # --- Kinematics ---
        c60 = math.cos(math.radians(60))
        s60 = math.sin(math.radians(60))
        c300 = math.cos(math.radians(300))
        s300 = math.sin(math.radians(300))
        ik_matrix = np.array([[0.5773, 0.333, 0.333], [-0.5773, 0.333, 0.333], [0, -0.667, 0.333]])

        try:
            self.fk_matrix = np.linalg.inv(ik_matrix)
            self.get_logger().info("Forward Kinematics Matrix (FK):\n" + str(self.fk_matrix))
        except np.linalg.LinAlgError:
            self.get_logger().error("Could not compute inverse of IK matrix. Is it singular?")
            rclpy.shutdown()
            return

        # --- State Variables ---
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_time = self.get_clock().now()
        self.wheel_indices = None

        # --- ROS 2 Interfaces ---
        self.odom_pub = self.create_publisher(Odometry, '/wheel_odom', 10)
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10)
        
        if self.publish_tf:
            self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.get_logger().info("Odometry node initialized successfully.")

    def joint_state_callback(self, msg):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        if self.wheel_indices is None:
            try:
                self.wheel_indices = [msg.name.index(name) for name in self.wheel_names]
                self.get_logger().info(f"Wheel joints found in JointState message: {self.wheel_names}")
            except ValueError as e:
                self.get_logger().error(f"A wheel joint name was not found in JointState message: {e}")
                return

        try:
            w1, w2, w3 = [msg.velocity[i] for i in self.wheel_indices]
        except IndexError:
            self.get_logger().warn("JointState message velocity array out of bounds.")
            return

        wheel_linear_velocities = np.array([w1, w2, w3]) * self.wheel_radius
        robot_vel_vec = self.fk_matrix @ wheel_linear_velocities
        
        vx = robot_vel_vec[0]
        vy = robot_vel_vec[1]
        wz = robot_vel_vec[2] / self.robot_radius

        # --- Integrate velocities to update pose ---
        if self.integration_method == 'runge_kutta2':
            # Second-Order Runge-Kutta integration
            theta_midpoint = self.theta + (wz * dt / 2.0)
            delta_x = (vx * math.cos(theta_midpoint) - vy * math.sin(theta_midpoint)) * dt
            delta_y = (vx * math.sin(theta_midpoint) + vy * math.cos(theta_midpoint)) * dt
        else: # Default to Euler
            # Euler forward integration
            delta_x = (vx * math.cos(self.theta) - vy * math.sin(self.theta)) * dt
            delta_y = (vx * math.sin(self.theta) + vy * math.cos(self.theta)) * dt

        delta_theta = wz * dt

        self.x += delta_x
        self.y += delta_y
        self.theta += delta_theta
        
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        # --- Publish Odometry Message ---
        odom_msg = Odometry()
        odom_msg.header.stamp = current_time.to_msg()
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame

        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0

        r = Rotation.from_euler('z', self.theta)
        q = r.as_quat()
        odom_msg.pose.pose.orientation.x = q[0]
        odom_msg.pose.pose.orientation.y = q[1]
        odom_msg.pose.pose.orientation.z = q[2]
        odom_msg.pose.pose.orientation.w = q[3]

        odom_msg.twist.twist.linear.x = vx
        odom_msg.twist.twist.linear.y = vy
        odom_msg.twist.twist.angular.z = wz
        
        odom_msg.pose.covariance[0] = 0.1
        odom_msg.pose.covariance[7] = 0.1
        odom_msg.pose.covariance[35] = 0.2
        odom_msg.twist.covariance[0] = 0.1
        odom_msg.twist.covariance[7] = 0.1
        odom_msg.twist.covariance[35] = 0.2

        self.odom_pub.publish(odom_msg)

        # --- Publish TF Transform ---
        if self.publish_tf:
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation.x = q[0]
            t.transform.rotation.y = q[1]
            t.transform.rotation.z = q[2]
            t.transform.rotation.w = q[3]
            self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = KiwiWheelOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()