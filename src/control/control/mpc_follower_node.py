import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import Twist, TwistStamped
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import String
from path_planning.planner_node import GridMap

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
            'N': 12, 'dt': 0.1, 'w_max': 1.0, 'v_ref': 0.25,
            'linear_effort_weight': 2.0,
            'W_c': 2.0, 'goal_tol': 0.15, 'pose_timeout': 0.5,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.declare_parameter('v_max', 0.3, ParameterDescriptor(read_only=True))
        self.declare_parameter('drive_linear_max', float('inf'), ParameterDescriptor(read_only=True))
        g = lambda k: self.get_parameter(k).value

        self.N, self.dt = int(g('N')), float(g('dt'))
        # Keep the launch values as the initial speed and cruise tuning.
        initial_default = float(g('v_max'))
        self.cruise_fraction = (
            min(1.0, float(g('v_ref')) / initial_default) if initial_default > 0.0 else 1.0
        )
        self.declare_parameter('speed_limit', initial_default)
        initial_limit = float(g('speed_limit'))
        if not np.isfinite(initial_limit) or initial_limit < 0.0:
            raise ValueError('speed_limit must be finite and non-negative')
        self.add_on_set_parameters_callback(self.validate_speed_limit)
        self.v_ref = self.cruise_fraction * initial_limit
        self.drive_linear_max = float(g('drive_linear_max'))
        self.goal_tol = float(g('goal_tol'))
        self.pose_timeout = float(g('pose_timeout'))
        self.map_frame, self.base_frame = g('map_frame'), g('base_frame')
        self.stamped = bool(g('stamped_cmd'))

        Q = np.diag([1.0, 1.0, 0.2])
        P = np.diag([5.0, 5.0, 1.0])
        R = np.diag([float(g('linear_effort_weight')), 1.5])
        self.mpc = MPC(self.N, self.dt, Q, R, P,
                       float(g('v_max')), float(g('w_max')), W_c=float(g('W_c')))

        self.path = None
        self.s = None
        self.th_unw = None
        self.idx = 0
        self.done = False

        self.declare_parameter('min_clearance', 0.25)
        self.clearance_grid = None
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Path, g('path_topic'), self.on_path, map_qos)
        msg_type = TwistStamped if self.stamped else Twist
        self.pub = self.create_publisher(msg_type, g('cmd_topic'), 10)
        self.state_pub = self.create_publisher(String, '~/state', map_qos)
        self.navigation_state = None
        self.set_navigation_state('waiting_for_goal')
        self.timer = self.create_timer(self.dt, self.tick)
        self.get_logger().info(
            f'MPC ready: path={g("path_topic")} cmd={g("cmd_topic")} '
            f'({"TwistStamped" if self.stamped else "Twist"}) '
            f'pose={self.map_frame}->{self.base_frame} '
            f'v_ref={self.v_ref:.2f} m/s speed_limit={initial_limit:.2f} m/s')

    def validate_speed_limit(self, parameters):
        for parameter in parameters:
            if parameter.name == 'speed_limit' and (
                parameter.type_ != Parameter.Type.DOUBLE
                or not np.isfinite(parameter.value)
                or parameter.value < 0.0
            ):
                return SetParametersResult(
                    successful=False,
                    reason='Speed must be finite and non-negative',
                )
        return SetParametersResult(successful=True)

    def on_map(self, msg: OccupancyGrid):
        if msg.header.frame_id == self.map_frame and msg.info.width and msg.info.height:
            self.clearance_grid = GridMap(msg, min_clearance=self.get_parameter('min_clearance').value)

    def on_path(self, msg: Path):
        if len(msg.poses) < 2:
            self.path = None
            self.set_navigation_state('waiting_for_goal')
            self.send(0.0, 0.0)
            self.get_logger().warning('Path too short; stopped')
            return
        if msg.header.frame_id and msg.header.frame_id != self.map_frame:
            self.get_logger().warning(
                f'Path frame is "{msg.header.frame_id}", expected "{self.map_frame}"')
            self.path = None
            self.send(0.0, 0.0)
            return
        pts = np.array([[p.pose.position.x, p.pose.position.y,
                         quat_to_yaw(p.pose.orientation)] for p in msg.poses])
        if not np.isfinite(pts).all():
            self.path = None
            self.send(0.0, 0.0)
            return
        d = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        keep = np.r_[True, d > 1e-4]
        pts = pts[keep]
        d = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        if len(pts) < 2:
            self.path = None
            self.send(0.0, 0.0)
            return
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
        if not np.isfinite(pose).all():
            return None, None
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
        horizon = np.arange(self.N + 1) * self.dt
        goal_delta = P[-1, :2] - x[:2]
        goal_distance = np.linalg.norm(goal_delta)
        remaining_path = s[-1] - s[self.idx]
        near_end = remaining_path / horizon[-1] <= self.v_ref
        recovery_clear = False
        grid = self.clearance_grid
        if grid is not None and near_end and goal_distance <= 0.95:
            recovery_clear = grid.segment_is_free(x[:2], P[-1, :2])
        elif grid is None:
            recovery_clear = goal_distance <= 0.45
        if near_end and recovery_clear and goal_distance > 0.0:
            # Use a slow, goal-facing reference when the spline tangent
            # points away from a missed endpoint.
            speed = min(self.v_ref, 0.16)
            fraction = np.minimum(horizon * speed / goal_distance, 1.0)
            positions = x[:2] + fraction[:, None] * goal_delta
            heading = np.arctan2(goal_delta[1], goal_delta[0])
            return np.column_stack([positions, np.full(self.N + 1, heading)])

        # Look ahead far enough to ease off before a bend. On straight
        # sections the follower keeps the configured cruise reference.
        turn_end = np.searchsorted(s, s[self.idx] + 0.65, side='right')
        turns = self.th_unw[self.idx:turn_end] - self.th_unw[self.idx]
        turn = np.max(np.abs(turns))
        speed = max(min(self.v_ref, 0.12), self.v_ref / (1.0 + 2.5 * turn))
        sq = np.minimum(s[self.idx] + horizon * min(speed, remaining_path / self.dt), s[-1])
        return np.column_stack([np.interp(sq, s, P[:, 0]),
                                np.interp(sq, s, P[:, 1]),
                                wrap(np.interp(sq, s, self.th_unw))])

    def set_navigation_state(self, state):
        if state != self.navigation_state:
            self.navigation_state = state
            self.state_pub.publish(String(data=state))

    def tick(self):
        if self.path is None:
            self.set_navigation_state('waiting_for_goal')
            return
        if self.done:
            self.send(0.0, 0.0)
            return
        x, age = self.get_pose()
        if x is None:
            self.set_navigation_state('waiting_for_localization')
            self.get_logger().warning('No map->base TF yet (is AMCL running and the initial pose set?)',
                                      throttle_duration_sec=2.0)
            self.send(0.0, 0.0)
            return
        if not 0.0 <= age <= self.pose_timeout:
            self.set_navigation_state('waiting_for_localization')
            self.get_logger().warning(f'Pose is {age:.2f} s old, stopping',
                                      throttle_duration_sec=2.0)
            self.send(0.0, 0.0)
            return
        if np.hypot(*(x[:2] - self.path[-1, :2])) < self.goal_tol:
            self.done = True
            self.set_navigation_state('goal_reached')
            self.send(0.0, 0.0)
            self.get_logger().info('Goal reached')
            return

        limit = min(float(self.get_parameter('speed_limit').value), self.drive_linear_max)
        if limit == 0.0:
            self.set_navigation_state('paused')
            self.send(0.0, 0.0)
            return
        self.v_ref = self.cruise_fraction * limit
        refs = self.make_refs(x)
        (v, w), solve, ok = self.mpc.compute(x, refs, speed_limit=limit)
        if solve > self.dt:
            self.get_logger().warning(f'MPC solve {solve*1000:.0f} ms > dt',
                                      throttle_duration_sec=2.0)
        if not ok:
            self.set_navigation_state('controller_stopped')
            self.get_logger().warning('SLSQP did not converge; stopped',
                                      throttle_duration_sec=2.0)
            self.send(0.0, 0.0)
            return
        self.set_navigation_state('following')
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
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
