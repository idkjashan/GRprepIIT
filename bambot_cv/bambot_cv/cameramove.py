import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
# VITAL CHANGE: Import the correct message type revealed by 'ros2 topic info'
from control_msgs.msg import JointTrajectoryControllerState
from builtin_interfaces.msg import Duration
import tkinter as tk
from tkinter import font
import threading

class HeadTeleopGUI(Node):
    """
    A ROS2 node that provides a simple Tkinter GUI to manually control the robot's head tilt joint,
    with awareness of the joint's physical limits.
    """
    def __init__(self):
        super().__init__('head_teleop_gui')

        # --- Parameters ---
        # VITAL CHANGE: Reverted to the name found in the URDF. Verify this is correct for your setup.
        self.declare_parameter('joint_name', 'base_to_cam') 
        self.joint_name = self.get_parameter('joint_name').get_parameter_value().string_value

        self.declare_parameter('tilt_step', 0.1)
        self.tilt_step = self.get_parameter('tilt_step').get_parameter_value().double_value
        
        self.declare_parameter('joint_limit_upper', 0.785)
        self.limit_upper = self.get_parameter('joint_limit_upper').get_parameter_value().double_value

        self.declare_parameter('joint_limit_lower', -0.785)
        self.limit_lower = self.get_parameter('joint_limit_lower').get_parameter_value().double_value

        # --- ROS2 Publishers & Subscribers ---
        self.traj_publisher = self.create_publisher(JointTrajectory, '/head_controller/joint_trajectory', 10)
        # VITAL CHANGE: Subscribe using the correct message type
        self.state_subscriber = self.create_subscription(JointTrajectoryControllerState, '/head_controller/state', self.state_callback, 10)

        # --- Member Variables ---
        self.current_position = 0.0
        self.joint_index = -1

        # --- GUI Setup (No changes here) ---
        self.root = tk.Tk()
        self.root.title("Head Teleop")
        self.root.geometry("300x200")

        bold_font = font.Font(family="Helvetica", size=12, weight="bold")
        self.label_var = tk.StringVar()
        self.label_var.set("Current Angle: Waiting...")

        self.status_label = tk.Label(self.root, textvariable=self.label_var, font=bold_font)
        self.status_label.pack(pady=10)

        self.up_button = tk.Button(self.root, text="Tilt Up", command=self.tilt_up, width=15)
        self.up_button.pack(pady=5)

        self.down_button = tk.Button(self.root, text="Tilt Down", command=self.tilt_down, width=15)
        self.down_button.pack(pady=5)
        
        self.home_button = tk.Button(self.root, text="Go Home (0 rad)", command=self.go_home, width=15)
        self.home_button.pack(pady=5)

        limit_text = f"Limits: [{self.limit_lower:.2f}, {self.limit_upper:.2f}] rad"
        self.limit_label = tk.Label(self.root, text=limit_text, font=("Helvetica", 10))
        self.limit_label.pack(pady=10)
        
        self.get_logger().info(f"Head Teleop GUI started for joint: '{self.joint_name}'")
        self.get_logger().info("Waiting for first state message from '/head_controller/state'...")


    def state_callback(self, msg: JointTrajectoryControllerState):
        """
        Listens to the state topic to get the current position of the joint.
        """
        if self.joint_index == -1:
            try:
                # Find the index of our joint from the 'joint_names' list
                self.joint_index = msg.joint_names.index(self.joint_name)
                self.get_logger().info(f"Successfully found joint '{self.joint_name}' at index {self.joint_index}.")
            except ValueError:
                self.get_logger().error(f"Joint '{self.joint_name}' not found in state message. Available joints: {msg.joint_names}")
                return

        # VITAL CHANGE: Get the actual position from the correct field in the message
        if self.joint_index < len(msg.actual.positions):
            self.current_position = msg.actual.positions[self.joint_index]
            self.root.after(0, self.update_gui)

    def update_gui(self):
        """Updates the Tkinter label and button states based on the current joint position."""
        self.label_var.set(f"Current Angle: {self.current_position:.3f} rad")
        
        if self.current_position >= self.limit_upper - 0.01:
            self.up_button.config(state=tk.DISABLED)
        else:
            self.up_button.config(state=tk.NORMAL)

        if self.current_position <= self.limit_lower + 0.01:
            self.down_button.config(state=tk.DISABLED)
        else:
            self.down_button.config(state=tk.NORMAL)

    def send_goal(self, position):
        clamped_position = max(self.limit_lower, min(self.limit_upper, position))
        
        traj = JointTrajectory()
        traj.joint_names = [self.joint_name]
        
        point = JointTrajectoryPoint()
        point.positions = [clamped_position]
        point.time_from_start = Duration(sec=1, nanosec=0)

        traj.points.append(point)
        self.traj_publisher.publish(traj)
        self.get_logger().info(f"Sending goal: {clamped_position:.3f} (requested: {position:.3f})")

    def tilt_up(self):
        self.send_goal(self.current_position - self.tilt_step)

    def tilt_down(self):
        self.send_goal(self.current_position + self.tilt_step)
        
    def go_home(self):
        self.send_goal(0.0)

def main(args=None):
    rclpy.init(args=args)
    app = HeadTeleopGUI()
    ros_thread = threading.Thread(target=rclpy.spin, args=(app,), daemon=True)
    ros_thread.start()
    try:
        app.root.mainloop()
    except KeyboardInterrupt:
        pass
    app.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

