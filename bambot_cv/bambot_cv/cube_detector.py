import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Pose, Point, Quaternion
import message_filters
from image_geometry import PinholeCameraModel

class CubeDetector(Node):
    """
    A ROS2 node to detect colored cubes using an RGB-D camera.
    It subscribes to RGB and depth images, synchronizes them, performs
    color segmentation to find cubes, and publishes their 3D poses.
    Includes a live camera feed for debugging.
    """
    def __init__(self):
        super().__init__('cube_detector')

        # --- Parameters & Initializations ---
        self.declare_parameter('show_camera_feed', True)
        self.show_feed = self.get_parameter('show_camera_feed').get_parameter_value().bool_value

        self.bridge = CvBridge()
        self.camera_model = PinholeCameraModel()
        self.camera_info_received = False
        
        # NOTE: These HSV ranges are common starting points but are HIGHLY sensitive
        # to lighting conditions. You will likely need to tune these values.
        self.color_ranges = {
            'red': {'lower': np.array([0, 120, 70]), 'upper': np.array([10, 255, 255])},
            'red2': {'lower': np.array([170, 120, 70]), 'upper': np.array([180, 255, 255])},
            'green': {'lower': np.array([35, 80, 40]), 'upper': np.array([85, 255, 255])},
            'blue': {'lower': np.array([90, 100, 50]), 'upper': np.array([130, 255, 255])}
        }
        self.get_logger().info("Cube Detector Node has been started.")

        if self.show_feed:
            cv2.namedWindow("Color Segmentation Feed", cv2.WINDOW_AUTOSIZE)
            self.get_logger().info("Live camera feed window is enabled.")

        # --- Subscribers ---
        self.cam_info_sub = self.create_subscription(
            CameraInfo, '/rgbd_camera/camera_info', self.camera_info_callback, 10)
        self.rgb_sub = message_filters.Subscriber(self, Image, '/rgbd_camera/image_raw')
        self.depth_sub = message_filters.Subscriber(self, Image, '/rgbd_camera/depth/image_raw')
        
        self.time_synchronizer = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], 10, 0.1)
        self.time_synchronizer.registerCallback(self.image_callback)
        
        # --- Publishers ---
        self.poses_pub = self.create_publisher(PoseArray, '/detected_cubes/poses', 10)
        self.corners_pub = self.create_publisher(PoseArray, '/detected_cubes/corners', 10)
        self.debug_img_pub = self.create_publisher(Image, '/detected_cubes/debug_image', 10)

    def camera_info_callback(self, msg):
        """
        Receives camera intrinsic parameters once and then unsubscribes.
        """
        if not self.camera_info_received:
            self.camera_model.fromCameraInfo(msg)
            self.camera_info_received = True
            self.get_logger().info("Camera model received successfully.")
            self.destroy_subscription(self.cam_info_sub)

    def image_callback(self, rgb_msg, depth_msg):
        """
        Main callback for processing synchronized RGB and Depth images.
        """
        if not self.camera_info_received:
            self.get_logger().warn("Waiting for camera info...")
            return

        try:
            cv_rgb = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
            cv_depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        except Exception as e:
            self.get_logger().error(f"Failed to convert images: {e}")
            return

        hsv_image = cv2.cvtColor(cv_rgb, cv2.COLOR_BGR2HSV)
        
        all_center_poses = PoseArray()
        all_corner_poses = PoseArray()
        all_center_poses.header = rgb_msg.header
        all_corner_poses.header = rgb_msg.header

        for color_name, ranges in self.color_ranges.items():
            if '2' in color_name: continue

            mask = cv2.inRange(hsv_image, ranges['lower'], ranges['upper'])
            if color_name == 'red':
                mask2 = cv2.inRange(hsv_image, self.color_ranges['red2']['lower'], self.color_ranges['red2']['upper'])
                mask = cv2.bitwise_or(mask, mask2)

            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for contour in contours:
                if cv2.contourArea(contour) < 500:
                    continue

                M = cv2.moments(contour)
                if M["m00"] == 0: continue
                center_x = int(M["m10"] / M["m00"])
                center_y = int(M["m01"] / M["m00"])
                
                center_pose = self.get_3d_pose((center_x, center_y), cv_depth)
                if center_pose:
                    all_center_poses.poses.append(center_pose)
                    cv2.circle(cv_rgb, (center_x, center_y), 7, (255, 255, 255), -1)
                    
                rect = cv2.minAreaRect(contour)
                box = cv2.boxPoints(rect)
                box = np.intp(box)
                cv2.drawContours(cv_rgb, [box], 0, (0, 255, 0), 2)
                
                for p in box:
                    corner_pose = self.get_3d_pose(p, cv_depth)
                    if corner_pose:
                        all_corner_poses.poses.append(corner_pose)
                        cv2.circle(cv_rgb, tuple(p), 5, (255, 0, 0), -1)

                cv2.putText(cv_rgb, color_name, (center_x, center_y - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        self.poses_pub.publish(all_center_poses)
        self.corners_pub.publish(all_corner_poses)
        self.debug_img_pub.publish(self.bridge.cv2_to_imgmsg(cv_rgb, "bgr8"))

        # --- Show the live feed if enabled ---
        if self.show_feed:
            cv2.imshow("Color Segmentation Feed", cv_rgb)
            cv2.waitKey(1)

    def get_3d_pose(self, pixel_coord, depth_image):
        """
        Calculates the 3D pose of a point given its 2D pixel coordinate.
        """
        try:
            depth = depth_image[pixel_coord[1], pixel_coord[0]]
            if np.isnan(depth) or depth == 0:
                return None
            
            ray = self.camera_model.projectPixelTo3dRay((pixel_coord[0], pixel_coord[1]))
            point_3d = np.array(ray) * depth
            
            pose = Pose()
            pose.position = Point(x=point_3d[0], y=point_3d[1], z=point_3d[2])
            pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
            return pose
        except IndexError:
            self.get_logger().warn(f"Pixel coordinate {pixel_coord} is out of image bounds.")
            return None


def main(args=None):
    rclpy.init(args=args)
    cube_detector = CubeDetector()
    try:
        rclpy.spin(cube_detector)
    except KeyboardInterrupt:
        pass
    finally:
        # --- Cleanly close the OpenCV window on shutdown ---
        cv2.destroyAllWindows()
        cube_detector.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

