import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.logging import get_logger

from moveit_configs_utils import MoveItConfigsBuilder
from moveit_py.planning import PlanningComponent

from geometry_msgs.msg import PoseStamped
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

# A utility for converting between different pose representations
from tf_transformations import quaternion_from_euler

class ArmControllerNode(Node):
    """
    A ROS2 node for controlling a robot arm using MoveIt 2.

    This node takes a target pose, uses MoveIt to plan a trajectory,
    and then sends that trajectory to the arm's joint trajectory controller.
    """
    def __init__(self):
        super().__init__('arm_controller_node')
        self.logger = get_logger('arm_controller_node')

        # === 1. Essential Setup: Planning Group and Controller Names ===
        # The planning group you defined in the MoveIt Setup Assistant
        # for the arm you want to control.
        self.planning_group = "right_arm"

        # The name of the action server for the controller that MoveIt will send trajectories to.
        # This should match the controller name in your 'ros2_controllers.yaml'.
        self.controller_name = "/right_arm_controller/follow_joint_trajectory"

        # The name of the link that represents the end-effector. This should
        # match the parent link of the end-effector in your MoveIt setup.
        self.end_effector_link = "R_endeffector" # <-- IMPORTANT: Change this to your actual link name

        # === 2. Initialize MoveIt using the generated configuration ===
        self.logger.info("Initializing MoveIt...")
        moveit_config = (
            MoveItConfigsBuilder("bambot", package_name="bambot_moveit_config")
            .to_moveit_configs()
        )

        # The PlanningComponent is the main interface for planning motions.
        self.planning_component = PlanningComponent(
            node=self,
            moveit_config=moveit_config,
            # The key parameter that connects this node to the correct arm.
            planning_group=self.planning_group
        )
        self.logger.info("MoveIt interface is ready.")

        # === 3. Initialize an Action Client to send trajectories to the controller ===
        self.logger.info(f"Initializing Action Client for '{self.controller_name}'...")
        self.trajectory_action_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.controller_name
        )
        if not self.trajectory_action_client.wait_for_server(timeout_sec=5.0):
            self.logger.error(f"Action server '{self.controller_name}' not available. Is the controller running?")
            # This is a critical error, you might want to handle it more gracefully
            return
        self.logger.info("Action Client is ready.")


    def plan_and_execute(self, target_pose_stamped: PoseStamped):
        """
        Plans a motion to a target pose and executes it by sending it
        to the joint trajectory controller.

        Args:
            target_pose_stamped: The goal pose for the end-effector.
        """
        self.logger.info(f"Received goal pose in frame '{target_pose_stamped.header.frame_id}'")

        # Set the goal state for the planner
        self.planning_component.set_goal_state(
            pose_stamped_msg=target_pose_stamped,
            pose_link=self.end_effector_link
        )

        # Plan the motion
        self.logger.info("Planning trajectory...")
        plan_result = self.planning_component.plan()

        if not plan_result:
            self.logger.error("Failed to find a plan to the target pose.")
            return

        self.logger.info("Plan found. Executing trajectory...")
        # The plan contains a RobotTrajectory message, which has the joint trajectory
        robot_trajectory = plan_result.trajectory

        # Create a goal for the FollowJointTrajectory action
        trajectory_goal = FollowJointTrajectory.Goal()
        trajectory_goal.trajectory = robot_trajectory.joint_trajectory

        # Send the goal to the action server
        future = self.trajectory_action_client.send_goal_async(trajectory_goal)

        # You can add logic here to wait for the result and handle success/failure
        self.logger.info("Trajectory goal sent to the controller.")


def main(args=None):
    rclpy.init(args=args)

    # Create the node
    arm_controller = ArmControllerNode()

    # Create a sample goal pose (replace this with your actual goal)
    # This pose is defined with respect to the 'base_link' frame.
    goal_pose = PoseStamped()
    goal_pose.header.frame_id = "base_link"
    goal_pose.header.stamp = arm_controller.get_clock().now().to_msg()

    # Position (X, Y, Z) in meters
    goal_pose.pose.position.x = 0.3
    goal_pose.pose.position.y = -0.2
    goal_pose.pose.position.z = 0.5

    # Orientation (as a quaternion) - pointing straight down
    q = quaternion_from_euler(0.0, 1.57, 0.0) # (roll, pitch, yaw)
    goal_pose.pose.orientation.x = q[0]
    goal_pose.pose.orientation.y = q[1]
    goal_pose.pose.orientation.z = q[2]
    goal_pose.pose.orientation.w = q[3]

    # Use a timer to wait for the node to initialize properly before sending the goal
    # A short delay can prevent issues where the goal is sent before everything is ready.
    arm_controller.create_timer(1.0, lambda: arm_controller.plan_and_execute(goal_pose), oneshot=True)

    # Spin the node to process callbacks
    rclpy.spin(arm_controller)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
