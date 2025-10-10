#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from scipy.spatial.transform import Rotation as R
import numpy as np

class ImuCorrectorNode(Node):
    def __init__(self):
        super().__init__('imu_corrector_node')
        self.subscription = self.create_subscription(
            Imu,
            '/imu_raw',  # ⚠️ CHANGE THIS: Your Gazebo IMU topic
            self.imu_callback,
            10)
        self.publisher = self.create_publisher(
            Imu,
            '/imu/data', # ✔️ The corrected topic for Cartographer
            10)
        self.get_logger().info('IMU Corrector Node has started.')

    def imu_callback(self, msg):
        # Create a new message to publish
        corrected_msg = Imu()
        corrected_msg.header = msg.header
        # This is important! The frame_id should be consistent.
        corrected_msg.header.frame_id = "imu_link" 

        # --- The Core Logic for Correcting Orientation ---
        # 1. Get the original orientation quaternion
        q_orig = msg.orientation
        
        # 2. Use scipy to convert the quaternion to Euler angles.
        # The 'xyz' order is extrinsic, which is a common convention.
        # If this doesn't work, you may need to experiment with other orders like 'zyx'.
        r = R.from_quat([q_orig.x, q_orig.y, q_orig.z, q_orig.w])
        euler_angles = r.as_euler('xyz', degrees=False) # [roll, pitch, yaw]
        
        # 3. Perform the coordinate swap as you described: "yaw on roll"
        # This assumes the value reported as roll is actually yaw.
        # We zero out the other angles to prevent unintended rotations.
        original_roll = euler_angles[0]
        corrected_euler = np.array([0.0, 0.0, original_roll]) 
        
        # 4. Convert the corrected Euler angles back to a quaternion
        r_corrected = R.from_euler('xyz', corrected_euler, degrees=False)
        q_corrected = r_corrected.as_quat()

        # 5. Populate the new message's orientation
        corrected_msg.orientation.x = q_corrected[0]
        corrected_msg.orientation.y = q_corrected[1]
        corrected_msg.orientation.z = q_corrected[2]
        corrected_msg.orientation.w = q_corrected[3]

        # --- Pass through the other data unchanged ---
        corrected_msg.angular_velocity = msg.angular_velocity
        corrected_msg.linear_acceleration = msg.linear_acceleration
        # You might need to adjust covariances if they are not set
        corrected_msg.orientation_covariance = [1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 1e-3]
        corrected_msg.angular_velocity_covariance = [1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 1e-3]
        corrected_msg.linear_acceleration_covariance = [1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 1e-3]

        # Publish the corrected message
        self.publisher.publish(corrected_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ImuCorrectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()