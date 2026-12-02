import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist, TwistStamped
from tf2_ros import Buffer, TransformListener

from .mpc_controller import MPC, wrap


def quat_to_yaw(q):
    return np.arctan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MPCPathFollower(Node):
    def __init__(self):
        super().__init__('mpc_path_follower')
        defaults = {
            'path_topic': '/smoothed_path', 'cmd_topic': '/cmd_vel',
            'map_frame': 'map', 'base_frame': 'base_link',
            'stamped_cmd': False,
            'N': 12, 'dt': 0.1, 'v_max': 0.3, 'w_max': 1.0, 'v_ref': 0.25,
            'W_c': 2.0, 'goal_tol': 0.15, 'pose_timeout': 0.5,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value

        self.N, self.dt = int(g('N')), float(g('dt'))
        self.v_ref = min(float(g('v_ref')), float(g('v_max')))
        self.goal_tol = float(g('goal_tol'))
        self.pose_timeout = float(g('pose_timeout'))
        self.map_frame, self.base_frame = g('map_frame'), g('base_frame')
        self.stamped = bool(g('stamped_cmd'))

        Q = np.diag([1.0, 1.0, 0.2])
        P = np.diag([5.0, 5.0, 1.0])
        R = np.diag([2.0, 1.5])
        self.mpc = MPC(self.N, self.dt, Q, R, P,
                       float(g('v_max')), float(g('w_max')), W_c=float(g('W_c')))

        self.path = None
        self.s = None
        self.th_unw = None
        self.idx = 0
        self.done = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Path, g('path_topic'), self.on_path, 10)
        msg_type = TwistStamped if self.stamped else Twist
        self.pub = self.create_publisher(msg_type, g('cmd_topic'), 10)
        self.timer = self.create_timer(self.dt, self.tick)
        self.get_logger().info(
            f'MPC ready: path={g("path_topic")} cmd={g("cmd_topic")} '
            f'({"TwistStamped" if self.stamped else "Twist"}) '
            f'pose={self.map_frame}->{self.base_frame}')

    def on_path(self, msg: Path):
        if len(msg.poses) < 2:
            self.get_logger().warning('Path too short, ignored')
            return
        if msg.header.frame_id and msg.header.frame_id != self.map_frame:
            self.get_logger().warning(
                f'Path frame is "{msg.header.frame_id}", expected "{self.map_frame}"')
        pts = np.array([[p.pose.position.x, p.pose.position.y,
                         quat_to_yaw(p.pose.orientation)] for p in msg.poses])
        d = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        self.s = np.insert(np.cumsum(d), 0, 0.0)
        self.th_unw = np.unwrap(pts[:, 2])
        self.path, self.idx, self.done = pts, 0, False
        self.mpc._u0[:] = 0.0
        self.get_logger().info(f'New path: {len(pts)} pts, {self.s[-1]:.2f} m')

    def get_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except Exception:
            return None, None
        tr = t.transform
        pose = np.array([tr.translation.x, tr.translation.y, quat_to_yaw(tr.rotation)])
        age = (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
        return pose, age

    def send(self, v, w):
        if self.stamped:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.base_frame
            m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        else:
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
        self.pub.publish(m)

    def make_refs(self, x):
        P, s = self.path, self.s
        lo, hi = self.idx, min(len(P), self.idx + 60)
        d = np.hypot(P[lo:hi, 0] - x[0], P[lo:hi, 1] - x[1])
        self.idx = lo + int(np.argmin(d))
        sq = np.minimum(s[self.idx] + np.arange(self.N + 1) * self.v_ref * self.dt, s[-1])
        return np.column_stack([np.interp(sq, s, P[:, 0]),
                                np.interp(sq, s, P[:, 1]),
                                wrap(np.interp(sq, s, self.th_unw))])

    def tick(self):
        if self.path is None:
            return
        x, age = self.get_pose()
        if x is None:
            self.get_logger().warning('No map->base TF yet (is AMCL running and the initial pose set?)',
                                      throttle_duration_sec=2.0)
            return
        if age > self.pose_timeout:
            self.get_logger().warning(f'Pose is {age:.2f} s old, stopping',
                                      throttle_duration_sec=2.0)
            self.send(0.0, 0.0)
            return
        if self.done:
            self.send(0.0, 0.0)
            return
        if np.hypot(*(x[:2] - self.path[-1, :2])) < self.goal_tol:
            self.done = True
            self.send(0.0, 0.0)
            self.get_logger().info('Goal reached')
            return

        refs = self.make_refs(x)
        (v, w), solve, ok = self.mpc.compute(x, refs)
        if solve > self.dt:
            self.get_logger().warning(f'MPC solve {solve*1000:.0f} ms > dt',
                                      throttle_duration_sec=2.0)
        if not ok:
            self.get_logger().warning('SLSQP did not converge, reusing previous plan',
                                      throttle_duration_sec=2.0)
        self.send(v, w)

    def destroy_node(self):
        try:
            self.send(0.0, 0.0)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MPCPathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
