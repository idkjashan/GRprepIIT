#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import math
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import Imu
from rclpy.duration import Duration
from scipy.spatial.transform import Rotation
from rcl_interfaces.msg import SetParametersResult

class KiwiDriveController(Node):
    """
    ROS 2 node to control a 3-wheel Kiwi robot with IMU-based stabilization
    for both orientation and direction of motion.
    """
    def __init__(self):
        super().__init__('kiwi_drive_controller')
        self.get_logger().info("Starting Kiwi Drive Controller with IMU Stabilization...")

        # --- Parameters ---
        self.declare_parameter('robot_radius', 0.277)
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('max_linear_vel', 1.0)
        self.declare_parameter('max_angular_vel', 1.57)
        self.declare_parameter('linear_accel', 0.5)
        self.declare_parameter('angular_accel', 0.8)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('controller_rate', 100.0)
        self.declare_parameter('imu_topic', '/imu_plugin/out')
        self.declare_parameter('motion_accel_threshold', 0.05) # Min acceleration to activate motion controller

        # --- PID Gains (Angular) ---
        self.declare_parameter('kp_angular', 0.0)
        self.declare_parameter('ki_angular', 0.0)
        self.declare_parameter('kd_angular', 0.0)

        ### NEW ### - PID Gains for Direction of Motion
        self.declare_parameter('kp_linear', 0.0)
        self.declare_parameter('ki_linear', 0.0)
        self.declare_parameter('kd_linear', 0.0)

        # --- Get Parameters ---
        self.robot_radius = self.get_parameter('robot_radius').get_parameter_value().double_value
        self.wheel_radius = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.max_linear_vel = self.get_parameter('max_linear_vel').get_parameter_value().double_value
        self.max_angular_vel = self.get_parameter('max_angular_vel').get_parameter_value().double_value
        self.linear_accel = self.get_parameter('linear_accel').get_parameter_value().double_value
        self.angular_accel = self.get_parameter('angular_accel').get_parameter_value().double_value
        self.cmd_vel_timeout = self.get_parameter('cmd_vel_timeout').get_parameter_value().double_value
        self.controller_rate = self.get_parameter('controller_rate').get_parameter_value().double_value
        self.imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value
        self.motion_accel_threshold = self.get_parameter('motion_accel_threshold').get_parameter_value().double_value

        self.kp_angular = self.get_parameter('kp_angular').get_parameter_value().double_value
        self.ki_angular = self.get_parameter('ki_angular').get_parameter_value().double_value
        self.kd_angular = self.get_parameter('kd_angular').get_parameter_value().double_value

        ### NEW ###
        self.kp_linear = self.get_parameter('kp_linear').get_parameter_value().double_value
        self.ki_linear = self.get_parameter('ki_linear').get_parameter_value().double_value
        self.kd_linear = self.get_parameter('kd_linear').get_parameter_value().double_value

        if self.wheel_radius == 0.0:
            self.get_logger().error("The 'wheel_radius' parameter cannot be zero.")
            rclpy.shutdown()
            return

        # --- Kinematics ---
        self.ik_matrix = np.array([[0.5773, 0.333, 0.333], [-0.5773, 0.333, 0.333], [0, -0.667, 0.333]])
        self.get_logger().info("Inverse Kinematics Matrix (M^-1):\n" + str(self.ik_matrix))

        # --- State Variables ---
        self.target_twist = Twist()
        self.last_cmd_vel_time = self.get_clock().now()
        self.current_velocity = np.array([0.0, 0.0, 0.0])

        # --- Orientation Control State ---
        self.orientation_initialized = False
        self.current_yaw = 0.0
        self.desired_yaw = 0.0
        self.last_yaw_error = 0.0
        self.integral_yaw_error = 0.0

        ### NEW ### - Direction of Motion Control State
        self.motion_direction_initialized = False
        self.current_motion_angle = 0.0
        self.last_direction_error = 0.0
        self.integral_direction_error = 0.0

        # --- ROS 2 Interfaces ---
        self.cmd_vel_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.imu_sub = self.create_subscription(Imu, self.imu_topic, self.imu_callback, 10)
        self.publisher_w1 = self.create_publisher(Float64MultiArray, 'right_wheel_controller/commands', 10)
        self.publisher_w2 = self.create_publisher(Float64MultiArray, 'left_wheel_controller/commands', 10)
        self.publisher_w3 = self.create_publisher(Float64MultiArray, 'back_wheel_controller/commands', 10)

        # --- Timers & Callbacks ---
        self.control_timer = self.create_timer(1.0 / self.controller_rate, self.control_loop)
        self.add_on_set_parameters_callback(self.parameters_callback)
        self.get_logger().info("Kiwi Controller node has been started successfully.")

    def parameters_callback(self, params):
        for param in params:
            if param.name == 'kp_angular':
                self.kp_angular = param.value
                self.get_logger().info(f"✅ Updated kp_angular to: {self.kp_angular}")
            elif param.name == 'ki_angular':
                self.integral_yaw_error = 0.0
                self.ki_angular = param.value
                self.get_logger().info(f"✅ Updated ki_angular to: {self.ki_angular} (Integral error reset)")
            elif param.name == 'kd_angular':
                self.kd_angular = param.value
                self.get_logger().info(f"✅ Updated kd_angular to: {self.kd_angular}")
            ### NEW ### - Handle linear PID gain updates
            elif param.name == 'kp_linear':
                self.kp_linear = param.value
                self.get_logger().info(f"✅ Updated kp_linear to: {self.kp_linear}")
            elif param.name == 'ki_linear':
                self.integral_direction_error = 0.0
                self.ki_linear = param.value
                self.get_logger().info(f"✅ Updated ki_linear to: {self.ki_linear} (Integral error reset)")
            elif param.name == 'kd_linear':
                self.kd_linear = param.value
                self.get_logger().info(f"✅ Updated kd_linear to: {self.kd_linear}")
        return SetParametersResult(successful=True)

    def cmd_vel_callback(self, msg):
        self.target_twist = msg
        self.last_cmd_vel_time = self.get_clock().now()

    def imu_callback(self, msg):
        # --- Process Orientation (Yaw) ---
        orientation_q = msg.orientation
        rot = Rotation.from_quat([orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w])
        roll, _, _ = rot.as_euler('zyx') # Using roll as yaw per original code's logic

        if not self.orientation_initialized:
            self.current_yaw = roll
            self.desired_yaw = roll
            self.orientation_initialized = True
            self.get_logger().info(f"Initial orientation captured. Yaw: {math.degrees(self.desired_yaw):.2f} degrees")
        else:
            self.current_yaw = roll

        ### NEW ### - Process Linear Acceleration for Motion Direction
        accel_x = msg.linear_acceleration.x
        accel_y = msg.linear_acceleration.y

        # Use acceleration vector to estimate motion direction. This is a proxy and works best
        # when the robot is accelerating. It's less reliable at constant velocity.
        if (accel_x**2 + accel_y**2) > self.motion_accel_threshold**2:
            self.current_motion_angle = math.atan2(accel_y, accel_x)
            if not self.motion_direction_initialized:
                self.motion_direction_initialized = True
                self.get_logger().info("Motion direction initialized using linear acceleration.")


    def control_loop(self):
        if not self.orientation_initialized or not self.motion_direction_initialized:
            self.get_logger().warn("IMU data not yet fully initialized. Skipping control loop.", throttle_duration_sec=2)
            return

        dt = 1.0 / self.controller_rate

        # --- Handle cmd_vel Timeout ---
        local_target_twist = self.target_twist
        if (self.get_clock().now() - self.last_cmd_vel_time) > Duration(seconds=self.cmd_vel_timeout):
            local_target_twist = Twist()
            self.integral_yaw_error = 0.0
            self.integral_direction_error = 0.0

        # --- Process and Clamp User Commands ---
        target_vx = local_target_twist.linear.x
        target_vy = local_target_twist.linear.y
        target_wz = local_target_twist.angular.z

        target_linear = np.array([target_vx, target_vy])
        linear_speed = np.linalg.norm(target_linear)
        if linear_speed > self.max_linear_vel:
            target_linear = (target_linear / linear_speed) * self.max_linear_vel

        target_wz = np.clip(target_wz, -self.max_angular_vel, self.max_angular_vel)
        user_target_velocity = np.array([target_linear[0], target_linear[1], target_wz])

        # --- Apply Acceleration Ramping ---
        delta_vel = user_target_velocity - self.current_velocity
        delta_linear_norm = np.linalg.norm(delta_vel[:2])
        max_delta_linear = self.linear_accel * dt
        if delta_linear_norm > max_delta_linear:
            delta_vel[:2] = (delta_vel[:2] / delta_linear_norm) * max_delta_linear

        max_delta_wz = self.angular_accel * dt
        delta_vel[2] = np.clip(delta_vel[2], -max_delta_wz, max_delta_wz)
        
        ramped_velocity = self.current_velocity + delta_vel
        self.current_velocity = ramped_velocity
        final_velocity = np.copy(self.current_velocity)

        # --- Direction of Motion PID Controller ---
        target_speed_magnitude = np.linalg.norm(user_target_velocity[:2])

        if target_speed_magnitude > 0.01: 
            desired_motion_angle = math.atan2(user_target_velocity[1], user_target_velocity[0])
            direction_error = desired_motion_angle - self.current_motion_angle
            direction_error = math.atan2(math.sin(direction_error), math.cos(direction_error))

            p_term_linear = self.kp_linear * direction_error
            self.integral_direction_error += direction_error * dt
            i_term_linear = self.ki_linear * self.integral_direction_error
            derivative_error_linear = (direction_error - self.last_direction_error) / dt
            d_term_linear = self.kd_linear * derivative_error_linear
            self.last_direction_error = direction_error

            correction_magnitude = p_term_linear + i_term_linear + d_term_linear
            
            correction_angle = desired_motion_angle + math.pi / 2.0
            correction_vx = correction_magnitude * math.cos(correction_angle)
            correction_vy = correction_magnitude * math.sin(correction_angle)
            
            final_velocity[0] += correction_vx
            final_velocity[1] += correction_vy
        else:
            self.integral_direction_error = 0.0
            self.last_direction_error = 0.0


        # --- Orientation PID Controller ---
        self.desired_yaw += user_target_velocity[2] * dt
        self.desired_yaw = math.atan2(math.sin(self.desired_yaw), math.cos(self.desired_yaw))
        yaw_error = self.desired_yaw - self.current_yaw
        yaw_error = math.atan2(math.sin(yaw_error), math.cos(yaw_error))

        p_term_angular = self.kp_angular * yaw_error
        self.integral_yaw_error += yaw_error * dt
        i_term_angular = self.ki_angular * self.integral_yaw_error
        derivative_error_angular = (yaw_error - self.last_yaw_error) / dt
        d_term_angular = self.kd_angular * derivative_error_angular
        
        ### BUG FIX ###: Ensure the angular controller updates its OWN last_error state.
        self.last_yaw_error = yaw_error
        
        correction_wz = p_term_angular + i_term_angular + d_term_angular
        final_velocity[2] += correction_wz

        # --- Final Clamping ---
        final_linear_vec = final_velocity[:2]
        final_linear_speed = np.linalg.norm(final_linear_vec)
        if final_linear_speed > self.max_linear_vel:
            final_linear_vec = (final_linear_vec / final_linear_speed) * self.max_linear_vel
            final_velocity[0] = final_linear_vec[0]
            final_velocity[1] = final_linear_vec[1]

        final_velocity[2] = np.clip(final_velocity[2], -self.max_angular_vel, self.max_angular_vel)
        
        # --- Kinematics and Publishing ---
        vx, vy, wz = final_velocity
        robot_vel_vec = np.array([vx, vy, wz * self.robot_radius])
        wheel_linear_velocities = self.ik_matrix @ robot_vel_vec
        wheel_angular_velocities = wheel_linear_velocities / self.wheel_radius
        self.publish_wheel_commands(wheel_angular_velocities)
        
        self.get_logger().info(
            f"Yaw (D): Cur: {math.degrees(self.current_yaw):.1f}, Des: {math.degrees(self.desired_yaw):.1f}, Err: {math.degrees(yaw_error):.1f} | "
            f"wz: Final: {wz:.2f}, Corr: {correction_wz:.2f}",
            throttle_duration_sec=1
        )

    def publish_wheel_commands(self, velocities):
        msg_w1 = Float64MultiArray(data=[velocities[0]])
        msg_w2 = Float64MultiArray(data=[velocities[1]])
        msg_w3 = Float64MultiArray(data=[velocities[2]])

        self.publisher_w1.publish(msg_w1)
        self.publisher_w2.publish(msg_w2)
        self.publisher_w3.publish(msg_w3)

def main(args=None):
    rclpy.init(args=args)
    kiwi_controller = KiwiDriveController()
    try:
        rclpy.spin(kiwi_controller)
    except KeyboardInterrupt:
        pass
    finally:
        kiwi_controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()