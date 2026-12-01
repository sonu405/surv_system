import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
import math
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String


class YoloNode(Node):

    def __init__(self):
        super().__init__('yolo_node')

        self.bridge = CvBridge()
        self.declare_parameter('model_path', 'models/yolov8n.pt')
        self.model = YOLO(self.get_parameter('model_path').value)

        # ---------- Homography parameters ----------
        self.declare_parameter('camera_name', 'cam_pillar_north')
        self.declare_parameter('calibration_file', '')   # '' = use installed file
        # map = world + offset (map built from robot spawn (-8, -3), yaw 0)
        self.declare_parameter('map_offset_x', 8.0)
        self.declare_parameter('map_offset_y', 3.0)
        # Reject converted points outside the arena (world frame, metres)
        self.declare_parameter('arena_x_limits', [-20.0, 20.0])
        self.declare_parameter('arena_y_limits', [-15.0, 15.0])

        self.H_inv, self.cal_size = self.load_calibration()
        self.person_world = None      # latest valid foot position (world x, y)
        self.warned_size = False

        # All times below are in SIM seconds, taken from msg.header.stamp.
        self.last_process_time = None
        self.process_interval = 0.15

        # Pixel velocity tracking
        self.prev_center = None
        self.prev_time = None

        # Staying detection state
        self.stay_start_time = None
        self.goal_sent = False
        self.last_goal_time = None
        self.goal_cooldown = 15.0  # sim seconds between goals

        # ---------- Subscribers ----------
        self.create_subscription(
            Image,
            '/surveillance_camera/image_raw',
            self.image_callback,
            1)

        # ---------- Publishers ----------
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.activity_pub = self.create_publisher(String, '/person_activity', 10)
        self.world_pub = self.create_publisher(PointStamped, '/person_world', 10) # for logging

        cv2.namedWindow("YOLO Detection", cv2.WINDOW_NORMAL)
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
        self.stay_start_time = None
        self.goal_sent = False
        self.last_goal_time = None
        self.person_world = None

    def image_callback(self, msg):
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.last_process_time is not None and now < self.last_process_time:
            self.reset_tracking()
            self.last_process_time = None

        if (self.last_process_time is not None
                and now - self.last_process_time < self.process_interval):
            return
        self.last_process_time = now

        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        results = self.model(frame, conf=0.3, imgsz=640, verbose=False)

        self.person_world = None   # no valid position until proven otherwise

        for r in results:
            if r.boxes is None:
                continue
            for box in r.boxes:
                if int(box.cls[0]) != 0:
                    continue

                x1, y1, x2, y2 = map(int, box.xyxy[0])
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)

                # Foot point = bottom-centre of the box, converted to the floor
                foot_u, foot_v = (x1 + x2) / 2.0, float(y2)
                self.person_world = self.foot_to_world(
                    foot_u, foot_v, msg.width, msg.height)

                if self.person_world:
                    p = PointStamped()
                    p.header.stamp = msg.header.stamp       # sim time of the frame
                    p.header.frame_id = "world"
                    p.point.x, p.point.y = self.person_world
                    self.world_pub.publish(p)

                velocity = 0.0
                if self.prev_center:
                    dx = cx - self.prev_center[0]
                    dy = cy - self.prev_center[1]
                    dt = now - self.prev_time
                    if dt > 0:
                        velocity = math.sqrt(dx * dx + dy * dy) / dt

                self.prev_center = (cx, cy)
                self.prev_time = now

                activity = self.classify_activity(velocity)
                self.activity_pub.publish(String(data=activity))

                if activity == "Staying":
                    if self.stay_start_time is None:
                        self.stay_start_time = now
                    elif (now - self.stay_start_time >= 5.0
                          and not self.goal_sent):
                        self.send_goal_to_person(now)
                else:
                    self.stay_start_time = None
                    self.goal_sent = False

                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.circle(frame, (int(foot_u), int(foot_v)), 5, (0, 0, 255), -1)
                cv2.putText(frame, activity, (x1, y1 - 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                label = (f"world=({self.person_world[0]:.2f}, {self.person_world[1]:.2f})"
                         if self.person_world else "world=invalid")
                cv2.putText(frame, label, (x1, y1 - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
                break  # first person only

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

        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = mx
        goal.pose.position.y = my
        goal.pose.position.z = 0.0
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)

        self.last_goal_time = now
        self.goal_sent = True
        self.get_logger().info(
            f"GOAL sent: world=({wx:.2f}, {wy:.2f}) -> map=({mx:.2f}, {my:.2f})")


def main(args=None):
    rclpy.init(args=args)
    node = YoloNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()