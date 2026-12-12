import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge, CvBridgeError
import cv2
from ultralytics import YOLO
import math
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import String


class YoloNode(Node):

    def __init__(self):
        super().__init__('yolo_node')

        cv2.setNumThreads(1)
        self.bridge = CvBridge()
        self.declare_parameter('model_path', 'models/yolov8n.pt')
        self.model = YOLO(self.get_parameter('model_path').value)
        self.inference_size = self.declare_parameter('inference_size', 640).value

        # ---------- Homography parameters ----------
        self.declare_parameter('camera_name', 'cam_pillar_north')
        self.declare_parameter('calibration_file', '')   # '' = use installed file
        # map = world + offset (map built from robot spawn (-8, -3), yaw 0)
        self.declare_parameter('map_offset_x', 8.0)
        self.declare_parameter('map_offset_y', 3.0)
        # Reject converted points outside the arena (world frame, metres)
        self.declare_parameter('arena_x_limits', [-20.0, 20.0])
        self.declare_parameter('arena_y_limits', [-15.0, 15.0])

        self.declare_parameter('automatic_goals', True)
        self.declare_parameter('person_confidence', 0.30)
        self.declare_parameter('goal_standoff', 0.0)
        self.goal_standoff = self.get_parameter('goal_standoff').value
        if self.goal_standoff > 0.0:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

        self.H_inv, self.cal_size = self.load_calibration()
        self.person_world = None      # latest valid foot position (world x, y)
        self.warned_size = False

        # All times below are in SIM seconds, taken from msg.header.stamp.
        self.last_process_time = None
        self.process_interval = 0.15

        # Pixel velocity tracking
        self.prev_center = None
        self.prev_time = None

        # Goal dwell is measured in metres so box jitter cannot reset a stationary actor.
        self.stay_anchor = None
        self.stay_start_time = None
        self.stay_last_seen = None
        self.goal_sent = False
        self.last_goal_time = None
        self.goal_cooldown = 15.0  # sim seconds between goals

        # ---------- Subscribers ----------
        self.compressed_input = self.declare_parameter('compressed_input', '').value
        input_topic = self.compressed_input or '/surveillance_camera/image_raw'
        self.create_subscription(
            CompressedImage if self.compressed_input else Image,
            input_topic, self.image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info(f'Camera input: {input_topic}')

        # ---------- Publishers ----------
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.activity_pub = self.create_publisher(String, '/person_activity', 10)
        self.world_pub = self.create_publisher(PointStamped, '/person_world', 10)
        self.person_map_pub = self.create_publisher(PointStamped, '/person_map', 10)
        self.annotated_pub = self.create_publisher(
            CompressedImage, '/yolo/annotated/compressed', 1)

        # GUI is optional: a missing display or blocked GUI toolkit must not
        # kill the node. The annotated JPEG topic is the real consumer.
        self.declare_parameter('show_gui', False)
        self.show_gui = self.get_parameter('show_gui').value
        try:
            if self.show_gui:
                cv2.namedWindow("YOLO Detection", cv2.WINDOW_NORMAL)
        except Exception:
            self.show_gui = False
            self.get_logger().warn("cv2 GUI unavailable; running headless")

        self.get_logger().info("YOLO + Staying Detection READY")

    # ------------------------------------------------------------------
    # Homography
    # ------------------------------------------------------------------
    def load_calibration(self):
        path = self.get_parameter('calibration_file').value
        if not path:
            path = os.path.join(get_package_share_directory('perception'),
                                'config', 'camera_calibration.yaml')
        name = self.get_parameter('camera_name').value

        with open(path) as f:
            cal = yaml.safe_load(f)

        H = np.array(cal['cameras'][name]['H'], dtype=float)
        size = (int(cal['image_width']), int(cal['image_height']))
        self.get_logger().info(f"Loaded homography for '{name}' from {path}")
        return np.linalg.inv(H), size

    def foot_to_world(self, u, v, img_w, img_h):
        """Foot pixel -> world (x, y) on the floor plane, or None if untrustworthy."""
        if (img_w, img_h) != self.cal_size:
            if not self.warned_size:
                self.get_logger().error(
                    f"Image is {img_w}x{img_h} but calibration is {self.cal_size}")
                self.warned_size = True
            return None

        if v >= img_h - 2:      # box touches bottom edge: feet cut off
            return None

        p = self.H_inv @ np.array([u, v, 1.0])
        if abs(p[2]) < 1e-9:
            return None
        wx, wy = p[0] / p[2], p[1] / p[2]

        xmin, xmax = self.get_parameter('arena_x_limits').value
        ymin, ymax = self.get_parameter('arena_y_limits').value
        if not (xmin <= wx <= xmax and ymin <= wy <= ymax):
            return None
        return wx, wy

    def world_to_map(self, wx, wy):
        return (wx + self.get_parameter('map_offset_x').value,
                wy + self.get_parameter('map_offset_y').value)

    # ------------------------------------------------------------------
    def classify_activity(self, velocity):
        if velocity < 20:
            return "Staying"
        elif velocity < 150:
            return "Walking"
        else:
            return "Running"

    def reset_tracking(self):
        self.prev_center = None
        self.prev_time = None
        self.stay_anchor = None
        self.stay_start_time = None
        self.stay_last_seen = None
        self.goal_sent = False
        self.last_goal_time = None
        self.person_world = None

    def update_stay(self, now):
        if self.person_world is None:
            return False

        # Keep the dwell through brief missed detections. Movement is measured
        # from a fixed anchor so slow walking cannot accumulate as a false stay.
        if (self.stay_anchor is None or now - self.stay_last_seen > 3.0
                or math.dist(self.stay_anchor, self.person_world) > 0.25):
            self.stay_anchor = self.person_world
            self.stay_start_time = now
            self.goal_sent = False

        self.stay_last_seen = now
        stationary = now - self.stay_start_time >= 5.0
        if stationary and not self.goal_sent and self.get_parameter('automatic_goals').value:
            self.send_goal_to_person(now)
        return stationary

    def image_callback(self, msg):
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.last_process_time is not None and now < self.last_process_time:
            self.reset_tracking()
            self.last_process_time = None

        if (self.last_process_time is not None
                and now - self.last_process_time < self.process_interval):
            return
        self.last_process_time = now

        try:
            if self.compressed_input:
                frame = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
            else:
                frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            if frame is None or not frame.size:
                raise ValueError('empty decoded image')
        except (cv2.error, CvBridgeError, ValueError) as exc:
            self.get_logger().warning(f'Could not decode camera frame: {exc}', throttle_duration_sec=3.0)
            return
        height, width = frame.shape[:2]
        results = self.model(frame, conf=self.get_parameter('person_confidence').value,
                             classes=[0], imgsz=self.inference_size, verbose=False)

        self.person_world = None   # no valid position until proven otherwise

        person_detected = False
        for r in results:
            if r.boxes is None:
                continue
            for box in r.boxes:
                if int(box.cls[0]) != 0:
                    continue

                person_detected = True
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)

                # Foot point = bottom-centre of the box, converted to the floor
                foot_u, foot_v = (x1 + x2) / 2.0, float(y2)
                self.person_world = self.foot_to_world(
                    foot_u, foot_v, width, height)

                if self.person_world:
                    p = PointStamped()
                    p.header.stamp = msg.header.stamp       # sim time of the frame
                    p.header.frame_id = "world"
                    p.point.x, p.point.y = self.person_world
                    self.world_pub.publish(p)

                    mapped = PointStamped()
                    mapped.header.stamp = msg.header.stamp
                    mapped.header.frame_id = 'map'
                    mapped.point.x, mapped.point.y = self.world_to_map(*self.person_world)
                    self.person_map_pub.publish(mapped)

                velocity = 0.0
                if self.prev_center:
                    dx = cx - self.prev_center[0]
                    dy = cy - self.prev_center[1]
                    dt = now - self.prev_time
                    if dt > 0:
                        velocity = math.sqrt(dx * dx + dy * dy) / dt

                self.prev_center = (cx, cy)
                self.prev_time = now

                activity = "Staying" if self.update_stay(now) else self.classify_activity(velocity)
                self.activity_pub.publish(String(data=activity))

                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.circle(frame, (int(foot_u), int(foot_v)), 5, (0, 0, 255), -1)
                cv2.putText(frame, activity, (x1, y1 - 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                label = (f"world=({self.person_world[0]:.2f}, {self.person_world[1]:.2f})"
                         if self.person_world else "world=invalid")
                cv2.putText(frame, label, (x1, y1 - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
                break  # first person only

        if not person_detected:
            self.prev_center = None
            self.prev_time = None

        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            ann = CompressedImage()
            ann.header.stamp = msg.header.stamp
            ann.header.frame_id = 'camera'
            ann.format = 'jpeg'
            ann.data = buf.tobytes()
            self.annotated_pub.publish(ann)

        if self.show_gui:
            cv2.imshow("YOLO Detection", frame)
            cv2.waitKey(1)

    def send_goal_to_person(self, now):
        if (self.last_goal_time is not None
                and now - self.last_goal_time < self.goal_cooldown):
            return

        if self.person_world is None:
            self.get_logger().warn("Person is staying but foot position is invalid; retrying")
            return   # goal_sent stays False, so the next frame tries again

        wx, wy = self.person_world
        mx, my = self.world_to_map(wx, wy)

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
