import rclpy
import rclpy.logging
from rclpy.node import Node

from std_msgs.msg import String, Bool

from std_srvs.srv import Trigger
from geometry_msgs.msg import Pose, Point, Quaternion, PoseArray, Transform, Vector3, TransformStamped
import tf2_ros
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import geometry_msgs.msg
import datetime
from dataclasses import dataclass, field
from typing import List, Tuple
# import torch
import numpy as np
import os, math
import sensor_msgs.msg
from cv_bridge import CvBridge, CvBridgeError
from PIL import Image
import cv2
from typing import List, Tuple, Optional
from scipy.spatial.transform import Rotation as R
import threading


# from slider_detect_triangles import *
from .inference import OnlineInference
from .realsense import RealSense
from .board_profile import load_profile
from .board_geometry import compute_frames, camera_to_base_matrix
import time

COLOR_FRAME_TOPIC = '/camera/color/image_raw'

GREEN = '\033[92m'
YELLOW = '\033[93m'
RED = '\033[91m'
BOLD = '\033[1m'
END = '\033[0m'

SERVICE_CALLBACK = GREEN + "Service call {} received" + END
PARAM_NOT_DEFINED_ERROR = "Parameter: {} not defined"
SUCCESSFUL = "Successfully executed"
NOT_SUCCESSFUL = "Not Successfully executed"

SERVICE_NAME_BOARD = "/taskboard/board_localization"

SLIDER_TRAVEL_MM = 9.1  # 8.5 #29.0
SLIDER_TRAVEL_PX = 56  # 56  # 49 #256.0


# @dataclass
class BoardLocalization(Node):
    def __init__(self, realsense_node):
        # Initialize Node explicitly
        super().__init__('board_localization_node')

        self.declare_parameter('test', True)
        # self.declare_parameter('images_path', '')
        self.declare_parameter('weight_path', '')
        self.declare_parameter('labels_path', '')
        # Name of a profile in config/profiles (or a path to a .yaml): everything specific to one board.
        self.declare_parameter('profile', 'taskboard')

        # Get parameters
        self.test = self.get_parameter('test').get_parameter_value().bool_value
        # self.images_path = self.get_parameter('images_path').get_parameter_value().string_value
        self.weight_path = self.get_parameter('weight_path').get_parameter_value().string_value
        self.labels_path = self.get_parameter('labels_path').get_parameter_value().string_value
        profile_name = self.get_parameter('profile').get_parameter_value().string_value

        if not self.test:
            self.get_logger().error(RED + PARAM_NOT_DEFINED_ERROR.format("test") + END)
            rclpy.shutdown()
            return

        # if not self.images_path or not os.path.exists(self.images_path):
        #     self.get_logger().error(RED + "Images_path is not defined or does not exist" + END)
        #     rclpy.shutdown()
        #     return

        if not self.weight_path:
            self.get_logger().error(RED + PARAM_NOT_DEFINED_ERROR.format("weight_path") + END)
            rclpy.shutdown()
            return

        if not self.labels_path:
            self.get_logger().error(RED + PARAM_NOT_DEFINED_ERROR.format("labels_path") + END)
            rclpy.shutdown()
            return

        try:
            self.profile = load_profile(profile_name)
        except Exception as e:
            self.get_logger().error(RED + f"Cannot load profile '{profile_name}': {e}" + END)
            rclpy.shutdown()
            return
        self.get_logger().info(f"Localization profile '{self.profile['profile']}' loaded from {self.profile['_path']}")
        self.points_camera = {}   # class name -> running mean of the 3D point in the camera frame
        self.counts = {}

        self.realsense: RealSense = field(init=False)
        self.broadcaster: tf2_ros.StaticTransformBroadcaster = field(init=False)
        self.tf_buffer: Buffer = field(init=False)
        self.tf_listener: TransformListener = field(init=False)
        self.img_size: List[int] = field(init=False, default_factory=lambda: [1280, 720])
        self.first_identification: bool = field(init=False, default=True)
        self.n_frame: int = field(init=False, default=0)
        self.logging: bool = field(init=False, default=True)
        self.bridge: CvBridge = field(init=False)
        self.online_board_inference: OnlineInference = field(init=False)
        self.srv_execution: bool = field(init=False, default=False)

        self.status_publisher = self.create_publisher(Bool, 'frame_status', 10)


        # Create a ROS2 service
        self.srv = self.create_service(Trigger, SERVICE_NAME_BOARD, self.board_localization_callback)
        self.get_logger().info("Board localization service started.")
            

        # Initialize RealSense and get camera parameters
        self.realsense = realsense_node
        self.get_logger().info("Waiting camera parameters ...")
        self.realsense.getCameraParam()
        self.realsense.waitCameraInfo()
        self.get_logger().info("Camera parameters retrieved correctly")

        # Setup TF broadcaster and listener
        self.broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.bridge = CvBridge()

        self.online_board_inference = OnlineInference(
            weights=self.weight_path,
            device="cpu"
        )

        self.get_logger().info("Service alive...")


    def board_localization_callback(self, request, response):
        self.get_logger().info("Starting Board Localization...")

        # Start heavy work in a separate thread and return immediately
        threading.Thread(target=self.run_loop, args=(request,)).start()
        
        # Prepare and return immediate response
        # self.get_logger().info(f" {self.srv_execution} : Service")
        # if self.srv_execution:
        # self.get_logger().info("SRv True?")
        self.publish_status(False)
        response.success = True
        response.message = "Processing Started"
        return response
    
    def process_feature(self, feature_key, features, depth_frame, confidence_threshold=0.5):
        """Update the running mean of one class' camera-frame point from this frame's detection.

        Returns (count, point) for this frame, or (0, None) when the class was not detected
        confidently in this frame.
        """
        detection = features[feature_key]
        if not (detection and detection[2] >= confidence_threshold):
            return 0, None

        u, v = detection[0], detection[1]
        self.logging and self.get_logger().info(GREEN + f"{feature_key.upper()}=> {u},{v}" + END)

        # Deproject and convert to meters
        feature_camera = np.array(
            self.realsense.deproject(u, v, depth_frame[v, u])
        ) / 1000.0

        prev_val = self.points_camera.get(feature_key)
        count = self.counts.get(feature_key, 1)

        if prev_val is not None:
            self.points_camera[feature_key] = prev_val + (1.0 / count) * (feature_camera - prev_val)
            self.counts[feature_key] = count + 1
        else:
            self.points_camera[feature_key] = feature_camera
            self.counts[feature_key] = 1

        self.logging and self.get_logger().info(
            f"Diff {feature_key}: {feature_camera - self.points_camera[feature_key]}"
        )
        self.logging and self.get_logger().info(BOLD + f"count {count} and {feature_key} => {u},{v}" + END)
        return count, feature_camera

    def lookup_camera_to_base(self):
        """Block until the camera->base transform is available. Returns (translation, quaternion x y z w)."""
        cam_frame = self.profile['frames']['camera']
        base_frame = self.profile['frames']['base']
        while rclpy.ok():
            try:
                t = self.tf_buffer.lookup_transform(base_frame, cam_frame, rclpy.time.Time()).transform
                self.get_logger().info(f"Retrieved {cam_frame} -> {base_frame}")
                return ([t.translation.x, t.translation.y, t.translation.z],
                        [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
            except Exception as e:
                self.get_logger().info(f"Unable to retrieve tf between: {cam_frame} -> {base_frame}: {e}")
                time.sleep(0.1)
        raise RuntimeError("Shut down while waiting for the camera transform")

    def run_loop(self, request):
        self.get_logger().info('Loop started')
        try:
            self.srv_execution = False
            profile = self.profile
            classes = profile['detection']['classes']
            required = profile['detection']['required']
            confidence_threshold = profile['detection']['confidence_threshold']

            self.points_camera = {c: None for c in classes}
            self.counts = {}
            self.first_identification = True

            # Grab frames until every required class is detected in the same frame.
            while rclpy.ok() and self.first_identification:
                self.realsense.acquireOnceBoth()
                frame = self.realsense.getColorFrame()
                if frame is None:
                    self.get_logger().error("NO FRAME AVAILABLE")

                self.logging and self.get_logger().info("---------------- BEFORE INFERENCE -----------")
                inference_result, _, _ = self.online_board_inference.realtime_inference(frame, view_img=False)
                if self.logging:
                    self.get_logger().info("---------------- INFERENCE RESULT -----------")
                    self.get_logger().info(str(inference_result))

                # Keep, per class, the detection with the highest confidence.
                features = {c: [] for c in classes}
                for recognize_object in inference_result:
                    class_name = recognize_object["class_name"]
                    polygon = recognize_object.get("polygon")
                    conf = recognize_object["conf"]
                    if class_name in features:
                        centroid_x = int(np.mean([pt[0] for pt in polygon]))
                        centroid_y = int(np.mean([pt[1] for pt in polygon]))
                        if features[class_name] and features[class_name][2] > conf:
                            continue
                        features[class_name] = [centroid_x, centroid_y, conf]

                depth_frame = self.realsense.getDistanceFrame()
                self.get_logger().info(f"Shape depth: {depth_frame.shape}")

                seen = {}
                for c in classes:
                    seen[c], _ = self.process_feature(c, features, depth_frame, confidence_threshold)
                if all(seen[c] >= 1 for c in required):
                    self.first_identification = False

            missing = [c for c in required if self.points_camera.get(c) is None]
            if missing:
                self.get_logger().info(RED + f"Required classes not identified: {missing}" + END)
                raise RuntimeError(f"Required classes not identified: {missing}")

            for c in classes:
                self.logging and self.get_logger().info(f"{c} (camera frame) - {self.points_camera[c]}")

            trans, rot = self.lookup_camera_to_base()
            self.get_logger().info(YELLOW + f"Transform camera -> base: {trans} {rot}" + END)

            frames = compute_frames(profile, self.points_camera, camera_to_base_matrix(trans, rot))

            stamp = self.get_clock().now().to_msg()
            transforms = []
            for f in frames:
                t = TransformStamped()
                t.header.stamp = stamp
                t.header.frame_id = f.parent
                t.child_frame_id = f.child
                t.transform.translation.x = float(f.translation[0])
                t.transform.translation.y = float(f.translation[1])
                t.transform.translation.z = float(f.translation[2])
                t.transform.rotation.x = float(f.rotation[0])
                t.transform.rotation.y = float(f.rotation[1])
                t.transform.rotation.z = float(f.rotation[2])
                t.transform.rotation.w = float(f.rotation[3])
                transforms.append(t)
                self.logging and self.get_logger().info(
                    f"frame {f.parent} -> {f.child}: {np.round(f.translation, 4)}")

            self.online_board_inference.realtime_inference(frame, view_img=True)

            self.get_logger().info("Publishing tf")
            self.broadcaster.sendTransform(transforms)
            self.get_logger().info("Published tf")
            self.publish_status(True)
            response = Trigger.Response()
            self.srv_execution = True
            response.success = True
            response.message = SUCCESSFUL
            return response

        except Exception as e:
            self.get_logger().error(f"Task failed: {str(e)}")
            self.srv_execution = False

    def publish_status(self, status: bool):
        msg = Bool()
        msg.data = status
        self.status_publisher.publish(msg)

        

    def cam_deproj(self,x_,y_,depth_frame_):
        reprojection = None
        reprojection =  np.array(
                    self.realsense.deproject(x_, y_,depth_frame_[y_, x_])) / 1000.0
        return reprojection
    # def publish_Tf():
       
def main(args=None):
    rclpy.init(args=args)
    board_loc_node = BoardLocalization()
    try:
        rclpy.spin(board_loc_node)
    except KeyboardInterrupt:
        pass
    finally:
        board_loc_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
