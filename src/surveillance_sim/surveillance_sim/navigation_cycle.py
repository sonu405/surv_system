"""Run two camera-guided visits and return the simulator robot to its spawn."""
import math

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Empty, Int32, String
from tf2_ros import Buffer, TransformException, TransformListener


# Both arena stops can be approached from the clear lane south of the person.
# Keep the approach endpoint clear of the actor's animated limbs.
APPROACH_STANDOFF = 1.5


def approach_point(person, confirmed_stop):
    return person[0], min(person[1], confirmed_stop[1]) - APPROACH_STANDOFF


class NavigationCycle(Node):
    def __init__(self):
        super().__init__('surveillance_cycle')
        first = self.declare_parameter('first_person', [6.8, 4.7]).value
        second = self.declare_parameter('second_person', [9.2, 4.7]).value
        self.stops = [tuple(first), tuple(second)]
        self.index = 0
        self.at_stop = None
        self.stop_ready_since = None
        self.goal = None
        self.goal_stamp = None
        self.endpoint = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.controller = None
        self.person = None
        self.first_seen = None
        self.last_seen = None
        self.phase = None
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.actor_pub = self.create_publisher(Int32, '/surveillance/person/target', 10)
        self.status_pub = self.create_publisher(String, '~/state', retained)
        self.create_subscription(Int32, '/surveillance/person/at_stop', self.on_stop, 10)
        self.create_subscription(PointStamped, '/person_map', self.on_person, 10)
        self.create_subscription(Path, '/smoothed_path', self.on_path, retained)
        self.create_subscription(String, '/mpc_path_follower/state', self.on_controller, retained)
        self.create_subscription(PoseStamped, '/manual_goal_pose', self.on_manual_goal, 10)
        self.create_subscription(Empty, '/robot_reset/started', self.on_reset, 10)
        self.create_timer(0.25, self.tick)
        self.set_phase('waiting_first')

    def set_phase(self, phase):
        if phase != self.phase:
            self.phase = phase
            self.status_pub.publish(String(data=phase))
            self.get_logger().info(f'Automatic route: {phase}')

    def on_stop(self, msg):
        if msg.data != self.at_stop:
            self.at_stop = msg.data
            self.stop_ready_since = self.get_clock().now().nanoseconds * 1e-9

    def robot_position(self):
        try:
            pose = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        age = (self.get_clock().now() - Time.from_msg(pose.header.stamp)).nanoseconds
        point = pose.transform.translation
        if 0 <= age <= 500_000_000 and math.isfinite(point.x) and math.isfinite(point.y):
            return point.x, point.y
        return None

    def on_controller(self, msg):
        self.controller = msg.data

    def on_person(self, msg):
        if self.phase not in ('waiting_first', 'waiting_second') or self.at_stop != self.index:
            return
        point = (msg.point.x, msg.point.y)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if (msg.header.frame_id != 'map' or not all(map(math.isfinite, point))
                or math.dist(point, self.stops[self.index]) > 0.65):
            return
        if self.last_seen is not None and stamp <= self.last_seen:
            return
        if (self.last_seen is None or stamp - self.last_seen > 3.0
                or math.dist(point, self.person) > 0.28):
            self.first_seen = stamp
        self.last_seen = stamp
        self.person = point

    def on_path(self, msg):
        if self.goal is None or msg.header.frame_id != 'map':
            return
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp < self.goal_stamp:
            return
        self.endpoint = None
        if len(msg.poses) > 1:
            point = msg.poses[-1].pose.position
            end = (point.x, point.y)
            if math.dist(end, self.goal) < 0.4:
                self.endpoint = end

    def on_manual_goal(self, _msg):
        self.goal = None
        self.set_phase('manual')

    def on_reset(self, _msg):
        self.goal = None
        self.actor_pub.publish(Int32(data=0))
        self.set_phase('manual')

    def send_goal(self, point, phase):
        if not self.goal_pub.get_subscription_count():
            return
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        stamp = self.get_clock().now().to_msg()
        goal.header.stamp = stamp
        goal.pose.position.x, goal.pose.position.y = point
        goal.pose.orientation.w = 1.0
        self.goal = point
        self.goal_stamp = (stamp.sec, stamp.nanosec)
        self.endpoint = None
        self.goal_pub.publish(goal)
        self.set_phase(phase)

    def tick(self):
        if self.phase in ('complete', 'manual'):
            return
        robot = self.robot_position()
        if robot is None:
            return
        if self.phase in ('waiting_first', 'waiting_second'):
            if self.at_stop != self.index:
                if self.index == 1:
                    self.actor_pub.publish(Int32(data=1))
                return
            now = self.get_clock().now().nanoseconds * 1e-9
            if (self.first_seen is not None and now - self.last_seen <= 3.0
                    and self.last_seen - self.first_seen >= 3.0):
                person = self.person
            elif now - self.stop_ready_since >= 7.0:
                # Gazebo acknowledges the stop only after the actor is at this location.
                person = self.stops[self.index]
                self.get_logger().info('Using the confirmed Gazebo person stop after camera timeout.',
                                       throttle_duration_sec=5.0)
            else:
                return
            point = approach_point(person, self.stops[self.index])
            if math.dist(point, robot) < 0.15:
                self.finish_visit()
                return
            self.send_goal(point, 'approaching_first' if self.index == 0 else 'approaching_second')
            return

        arrived = (self.endpoint is not None and self.controller == 'goal_reached'
                   and math.dist(robot, self.endpoint) < 0.3)
        if not arrived:
            return
        if self.phase == 'returning':
            self.goal = None
            self.set_phase('complete')
        else:
            self.finish_visit()

    def finish_visit(self):
        if self.index == 0:
            self.index = 1
            self.person = self.first_seen = self.last_seen = self.goal = None
            self.actor_pub.publish(Int32(data=1))
            self.set_phase('waiting_second')
        else:
            self.send_goal((0.0, 0.0), 'returning')


def main(args=None):
    rclpy.init(args=args)
    node = NavigationCycle()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
