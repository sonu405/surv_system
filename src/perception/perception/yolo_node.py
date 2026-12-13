"""Run YOLO on the available camera views and publish one tracked person."""
import itertools
import math
import os

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped, PoseStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from ultralytics import YOLO
import yaml

from .camera_fusion import PersonKalman, floor_observation, intersect_floor, project_floor


class YoloNode(Node):
    def __init__(self):
        super().__init__('yolo_node')

        cv2.setNumThreads(1)
        self.bridge = CvBridge()
        model_path = self.declare_parameter('model_path', 'models/yolov8n.pt').value
        self.model = YOLO(model_path)
        self.inference_size = self.declare_parameter('inference_size', 640).value
        self.primary_camera = self.declare_parameter('camera_name', 'cam_pillar_north').value
        self.declare_parameter('calibration_file', '')
        self.map_offset = np.array([
            self.declare_parameter('map_offset_x', 8.0).value,
            self.declare_parameter('map_offset_y', 3.0).value,
        ])
        self.arena_x = self.declare_parameter('arena_x_limits', [-20.0, 20.0]).value
        self.arena_y = self.declare_parameter('arena_y_limits', [-15.0, 15.0]).value
        self.declare_parameter('automatic_goals', True)
        self.declare_parameter('person_confidence', 0.30)
        self.goal_standoff = self.declare_parameter('goal_standoff', 0.0).value
        fuse_fixed = self.declare_parameter('fuse_fixed_cameras', False).value
        self.robot_camera_topic = self.declare_parameter('robot_camera_topic', '').value
        self.robot_camera_frame = self.declare_parameter(
            'robot_camera_frame', 'oakd_rgb_camera_optical_frame').value
        self.robot_camera_info = None
        if self.goal_standoff > 0.0 or self.robot_camera_topic:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

        self.calibrations, self.cal_size = self.load_calibration()
        self.warned_size = set()
        self.track = PersonKalman()
        self.frames = {}
        self.previous_robot_frame = None
        self.last_frame_stamps = {}
        self.last_clock = None
        self.annotation_view = self.primary_camera
        self.annotation_seen = None
        self.person_world = None
        self.activity = None
        self.stay_anchor = None
        self.stay_start_time = None
        self.stay_last_seen = None
        self.goal_sent = False
        self.last_goal_time = None
        self.goal_cooldown = 15.0
        self.last_sources = None

        compressed_input = self.declare_parameter('compressed_input', '').value
        cameras = {self.primary_camera: (compressed_input or '/surveillance_camera/image_raw',
                                         CompressedImage if compressed_input else Image)}
        if fuse_fixed:
            cameras.update({
                name: (f'/{name}/image/compressed', CompressedImage)
                for name in self.calibrations if name != self.primary_camera
            })
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.robot_camera_topic:
            cameras['robot'] = (self.robot_camera_topic, CompressedImage)
            self.create_subscription(CameraInfo, '/rgbd_camera/camera_info', self.on_camera_info, qos)
        for name, (topic, message_type) in cameras.items():
            self.create_subscription(
                message_type, topic, lambda msg, camera=name: self.queue_frame(camera, msg), qos)
            self.get_logger().info(f'Camera input {name}: {topic}')
        # Reuse one model and one pending frame per camera. Round robin prevents
        # a fast publisher from starving the other views.
        self.cameras = itertools.cycle(cameras)
        self.camera_count = len(cameras)
        self.create_timer(0.025, self.process_frame)

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.activity_pub = self.create_publisher(String, '/person_activity', 10)
        self.world_pub = self.create_publisher(PointStamped, '/person_world', 10)
        self.person_map_pub = self.create_publisher(PointStamped, '/person_map', 10)
        self.sources_pub = self.create_publisher(String, '/person_track/cameras', 10)
        self.annotated_pub = self.create_publisher(CompressedImage, '/yolo/annotated/compressed', 1)

        self.show_gui = self.declare_parameter('show_gui', False).value
        try:
            if self.show_gui:
                cv2.namedWindow('YOLO Detection', cv2.WINDOW_NORMAL)
        except cv2.error:
            self.show_gui = False
            self.get_logger().warning('OpenCV window unavailable; running headless')

        self.get_logger().info(f'YOLO and Kalman tracking ready for {self.camera_count} camera input(s)')

    def load_calibration(self):
        path = self.get_parameter('calibration_file').value
        if not path:
            path = os.path.join(get_package_share_directory('perception'),
                                'config', 'camera_calibration.yaml')
        with open(path) as stream:
            calibration = yaml.safe_load(stream)
        matrices = {
            name: np.linalg.inv(np.asarray(item['H'], dtype=float))
            for name, item in calibration['cameras'].items()
        }
        if self.primary_camera not in matrices:
            raise ValueError(f'No homography for {self.primary_camera} in {path}')
        size = (int(calibration['image_width']), int(calibration['image_height']))
        return matrices, size

    def on_camera_info(self, message):
        self.robot_camera_info = message

    def queue_frame(self, camera, message):
        if camera == 'robot':
            self.previous_robot_frame = self.frames.get(camera)
        self.frames[camera] = message

    def robot_projector(self, width, height, stamp):
        info = self.robot_camera_info
        if info is None or (info.width, info.height) != (width, height):
            return None
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        if not all(map(math.isfinite, (fx, fy, cx, cy))) or min(fx, fy) <= 0:
            return None
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', self.robot_camera_frame, Time.from_msg(stamp)).transform
            shift, rotation = transform.translation, transform.rotation
            origin = np.array([shift.x, shift.y, shift.z])
            matrix = Rotation.from_quat([rotation.x, rotation.y, rotation.z, rotation.w]).as_matrix()
        except (TransformException, ValueError):
            return None

        def project(u, v):
            ray = matrix @ [(u - cx) / fx, (v - cy) / fy, 1.0]
            return intersect_floor(origin, ray)

        return project

    def fixed_projector(self, camera, width, height):
        if (width, height) != self.cal_size:
            if camera not in self.warned_size:
                self.get_logger().error(f'{camera} image is {width}x{height}; calibration is {self.cal_size}')
                self.warned_size.add(camera)
            return None

        def project(u, v):
            world = project_floor(self.calibrations[camera], u, v)
            return None if world is None else world + self.map_offset

        return project

    def reset_tracking(self):
        self.track.reset()
        self.frames.clear()
        self.previous_robot_frame = None
        self.last_frame_stamps.clear()
        self.annotation_view = self.primary_camera
        self.annotation_seen = None
        self.stay_anchor = self.stay_start_time = self.stay_last_seen = None
        self.goal_sent = False
        self.last_goal_time = None
        self.person_world = None
        self.activity = None
        self.last_sources = None

    def update_stay(self, now):
        # Measure dwell against a fixed position so slow walking cannot count as a stay.
        if (self.stay_anchor is None or now - self.stay_last_seen > PersonKalman.max_gap
                or math.dist(self.stay_anchor, self.person_world) > 0.35):
            self.stay_anchor = self.person_world
            self.stay_start_time = now
            self.goal_sent = False
        self.stay_last_seen = now
        stationary = now - self.stay_start_time >= 5.0
        if stationary and not self.goal_sent and self.get_parameter('automatic_goals').value:
            self.send_goal_to_person(now)
        return stationary

    def process_frame(self):
        clock = self.get_clock().now().nanoseconds
        if self.last_clock is not None and clock < self.last_clock:
            self.reset_tracking()
        self.last_clock = clock

        for _ in range(self.camera_count):
            camera = next(self.cameras)
            message = self.frames.get(camera)
            if message is None:
                continue
            robot_projection = None
            if camera == 'robot':
                info = self.robot_camera_info
                if info is None:
                    continue
                robot_projection = self.robot_projector(info.width, info.height, message.header.stamp)
                if robot_projection is None and self.previous_robot_frame is not None:
                    # A fresh image can arrive just before the matching odometry transform.
                    message = self.previous_robot_frame
                    robot_projection = self.robot_projector(info.width, info.height, message.header.stamp)
                if robot_projection is None:
                    continue
                self.previous_robot_frame = None
            self.frames.pop(camera)
            stamp = message.header.stamp
            now = stamp.sec + stamp.nanosec * 1e-9
            if now - self.last_frame_stamps.get(camera, -math.inf) < 0.15:
                continue
            self.last_frame_stamps[camera] = now
            self.infer(camera, message, now, robot_projection)
            return

    def infer(self, camera, message, now, robot_projection):
        try:
            if isinstance(message, CompressedImage):
                frame = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
            else:
                frame = self.bridge.imgmsg_to_cv2(message, 'bgr8')
            if frame is None or not frame.size:
                raise ValueError('empty decoded image')
        except (cv2.error, CvBridgeError, ValueError) as error:
            self.get_logger().warning(f'Could not decode {camera}: {error}', throttle_duration_sec=3.0)
            return

        size = 640 if camera == 'robot' else self.inference_size
        results = self.model(
            frame, conf=self.get_parameter('person_confidence').value, classes=[0],
            imgsz=size, verbose=False)
        height, width = frame.shape[:2]
        if camera == 'robot':
            info = self.robot_camera_info
            project = robot_projection if (width, height) == (info.width, info.height) else None
        else:
            project = self.fixed_projector(camera, width, height)
        preview_box = None
        accepted = False
        for result in results:
            if result.boxes is None:
                continue
            for box in result.boxes:
                x1, y1, x2, y2 = map(float, box.xyxy[0])
                if preview_box is None:
                    preview_box = (x1, y1, x2, y2)
                if project is None or y2 >= height - 2:
                    continue
                camera_error = 0.36 if camera == 'robot' else 0.20
                observation = floor_observation(
                    project, (x1 + x2) / 2.0, y2, float(box.conf[0]), camera_error)
                if observation is None:
                    continue
                point, noise = observation
                wx, wy = point - self.map_offset
                if not (self.arena_x[0] <= wx <= self.arena_x[1]
                        and self.arena_y[0] <= wy <= self.arena_y[1]):
                    continue
                if self.track.update(now, point, noise, camera):
                    preview_box = (x1, y1, x2, y2)
                    accepted = True
                    self.publish_track()
                    break
            if accepted:
                break

        expired = self.annotation_seen is None or now - self.annotation_seen > 0.9
        if accepted and (expired or self.annotation_view == camera):
            self.annotation_view = camera
            self.annotation_seen = now
        elif expired and camera == self.primary_camera:
            self.annotation_view = camera
        if camera == self.annotation_view:
            self.publish_annotation(frame, message.header.stamp, camera, preview_box, accepted)

    def publish_track(self):
        map_point = self.track.position
        self.person_world = tuple(np.asarray(map_point) - self.map_offset)
        stamp = Time(nanoseconds=round(self.track.stamp * 1e9)).to_msg()
        for publisher, frame_id, point in (
            (self.person_map_pub, 'map', map_point),
            (self.world_pub, 'world', self.person_world),
        ):
            output = PointStamped()
            output.header.stamp = stamp
            output.header.frame_id = frame_id
            output.point.x, output.point.y = point
            publisher.publish(output)

        speed = self.track.speed
        stationary = self.update_stay(self.track.stamp)
        self.activity = ('Staying' if stationary or speed < 0.25
                         else 'Walking' if speed < 1.6 else 'Running')
        self.activity_pub.publish(String(data=self.activity))
        sources = ', '.join(self.track.recent_sources())
        self.sources_pub.publish(String(data=sources))
        if sources != self.last_sources:
            self.get_logger().info(f'Current Kalman track cameras: {sources}')
            self.last_sources = sources

    def publish_annotation(self, frame, stamp, camera, box, accepted):
        if box is not None:
            x1, y1, x2, y2 = map(int, box)
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(frame, ((x1 + x2) // 2, y2), 4, (0, 0, 255), -1)
        label = camera
        if accepted:
            x, y = self.track.position
            label += f'  {self.activity}  map ({x:.2f}, {y:.2f})'
        cv2.rectangle(frame, (0, 0), (frame.shape[1], 24), (25, 25, 25), -1)
        cv2.putText(frame, label, (7, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            message = CompressedImage()
            message.header.stamp = stamp
            message.header.frame_id = camera
            message.format = 'jpeg'
            message.data = encoded.tobytes()
            self.annotated_pub.publish(message)
        if self.show_gui:
            cv2.imshow('YOLO Detection', frame)
            cv2.waitKey(1)

    def send_goal_to_person(self, now):
        if (self.last_goal_time is not None
                and now - self.last_goal_time < self.goal_cooldown):
            return

        if self.person_world is None:
            self.get_logger().warn("Person is staying but foot position is invalid; retrying")
            return   # goal_sent stays False, so the next frame tries again

        wx, wy = self.person_world
        mx, my = np.array([wx, wy]) + self.map_offset

        goal_x, goal_y = mx, my
        if self.goal_standoff > 0.0:
            try:
                robot = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform.translation
            except TransformException:
                return
            dx, dy = mx - robot.x, my - robot.y
            distance = math.hypot(dx, dy)
            if distance <= self.goal_standoff:
                return
            goal_x -= self.goal_standoff * dx / distance
            goal_y -= self.goal_standoff * dy / distance

        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = goal_x
        goal.pose.position.y = goal_y
        goal.pose.position.z = 0.0
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)

        self.last_goal_time = now
        self.goal_sent = True
        self.get_logger().info(
            f"Person map=({mx:.2f}, {my:.2f}); approach goal=({goal_x:.2f}, {goal_y:.2f})")


def main(args=None):
    rclpy.init(args=args)
    node = YoloNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
