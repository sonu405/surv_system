import numpy as np
from scipy.interpolate import splprep, splev

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped

from .planner_node import GridMap


class BSplineTrajectoryGenerator:
    """Cubic B-Spline Trajectory Generator (MIL Listing 7).

    Produces C^2 continuous trajectories [x, y, theta] parameterized
    by arc length, ensuring smooth curvature and feasible non-holonomic kinematics.
    """

    def __init__(self, degree: int = 3, num_samples: int = 200, resample_step: float = 0.25):
        self.degree = degree
        self.num_samples = num_samples
        self.resample_step = resample_step

    def generate(self, waypoints: np.ndarray, *, smoothing: float = 0.001) -> np.ndarray:
        if len(waypoints) < 2:
            return np.hstack([waypoints, np.zeros((len(waypoints), 1))])

        wps = np.array(waypoints, dtype=float)

        # Remove consecutive duplicate or near-duplicate waypoints (< 1cm)
        filtered = [wps[0]]
        for pt in wps[1:]:
            if np.linalg.norm(pt - filtered[-1]) > 1e-2:
                filtered.append(pt)
        wps = np.array(filtered, dtype=float)

        if len(wps) < 2:
            pts = np.repeat(wps[:1], self.num_samples, axis=0)
            return np.hstack([pts, np.zeros((self.num_samples, 1))])

        # Compute cumulative distance along piecewise linear path
        dists = np.sqrt(np.sum(np.diff(wps, axis=0) ** 2, axis=1))
        cum_dist = np.insert(np.cumsum(dists), 0, 0.0)
        total_dist = cum_dist[-1]

        if total_dist < 1e-3:
            pts = np.repeat(wps[:1], self.num_samples, axis=0)
            return np.hstack([pts, np.zeros((self.num_samples, 1))])

        # Resample uniformly along arc-length to eliminate polynomial overshoot (Runge phenomenon)
        step = self.resample_step if self.resample_step > 0 else 0.25
        num_pts = max(int(np.ceil(total_dist / step)), self.degree + 2)
        query_dists = np.linspace(0.0, total_dist, num_pts)
        resampled_x = np.interp(query_dists, cum_dist, wps[:, 0])
        resampled_y = np.interp(query_dists, cum_dist, wps[:, 1])
        resampled = np.column_stack([resampled_x, resampled_y])

        # Degree cannot exceed number of points - 1
        k = min(self.degree, len(resampled) - 1)

        # Give the endpoints extra weight so rounding the corners keeps the goal.
        weights = np.ones(len(resampled))
        weights[[0, -1]] = 100.0
        tck, _ = splprep(resampled.T, w=weights, k=k, s=smoothing)

        u_fine = np.linspace(0.0, 1.0, self.num_samples)
        x_fine, y_fine = splev(u_fine, tck)
        pts = np.column_stack([x_fine, y_fine])
        pts[[0, -1]] = wps[[0, -1]]

        # Compute analytical tangent headings from trajectory 1st derivatives
        dx, dy = splev(u_fine, tck, der=1)
        theta = np.arctan2(dy, dx)

        return np.column_stack([pts, theta])


class SmootherNode(Node):
    def __init__(self):
        super().__init__('smoother_node')

        self.declare_parameter('degree', 3)
        self.declare_parameter('num_samples', 200)
        self.declare_parameter('smoothing', 0.001)
        self.declare_parameter('min_clearance', 0.25)
        self.clearance_grid = None
        self.pending_path = None

        degree = self.get_parameter('degree').value
        num_samples = self.get_parameter('num_samples').value

        self.generator = BSplineTrajectoryGenerator(degree=degree, num_samples=num_samples)

        path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sub_path = self.create_subscription(
            Path, '/planned_path', self.path_callback, path_qos)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.on_map, path_qos)
        self.pub_smoothed_path = self.create_publisher(
            Path, '/smoothed_path', path_qos)

        self.get_logger().info(
            f'SmootherNode (Cubic B-Spline, {num_samples} samples) initialized')

    def on_map(self, msg: OccupancyGrid):
        self.clearance_grid = GridMap(
            msg, min_clearance=self.get_parameter('min_clearance').value)

        if self.pending_path is not None:
            self.path_callback(self.pending_path)

    def smooth_clear_route(self, points):
        grid = self.clearance_grid
        preferred = max(0.0, self.get_parameter('smoothing').value)
        for smoothing in dict.fromkeys((preferred, preferred / 4.0, 0.001, 0.0)):
            try:
                curve = self.generator.generate(points, smoothing=smoothing)
            except (ValueError, TypeError):
                continue
            if all(grid.segment_is_free(start, end) for start, end in
                   zip(curve[:-1, :2], curve[1:, :2])):
                self.get_logger().info(f'Accepted spline with smoothing={smoothing:g}')
                return curve

        if all(grid.segment_is_free(start, end) for start, end in zip(points, points[1:])):
            self.get_logger().warning('Spline reduced obstacle clearance; following the planned polyline.')
            segments = []
            for start, end in zip(points, points[1:]):
                delta = end - start
                count = int(np.ceil(np.linalg.norm(delta) / 0.05))
                if count:
                    samples = np.linspace(start, end, count, endpoint=False)
                    segments.extend(np.column_stack([
                        samples, np.full(count, np.arctan2(delta[1], delta[0])),
                    ]))
            if segments:
                segments.append((*points[-1], segments[-1][2]))
                return np.asarray(segments)

        self.get_logger().warning('No route satisfies map clearance; stopping.')
        return np.empty((0, 3))

    def path_callback(self, msg: Path):
        if len(msg.poses) >= 2 and self.clearance_grid is None:
            self.pending_path = msg
            return

        self.pending_path = None
        traj = np.empty((0, 3))
        if len(msg.poses) >= 2:
            points = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
            try:
                traj = self.smooth_clear_route(points)
            except (ValueError, TypeError) as e:
                self.get_logger().error(f'B-Spline smoothing failed: {e}')

        smoothed_msg = Path()
        smoothed_msg.header = msg.header
        smoothed_msg.header.stamp = self.get_clock().now().to_msg()

        for x, y, yaw in traj:
            ps = PoseStamped()
            ps.header.frame_id = msg.header.frame_id
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = 0.0
            # Yaw to quaternion (rotation around z-axis)
            ps.pose.orientation.z = float(np.sin(yaw / 2.0))
            ps.pose.orientation.w = float(np.cos(yaw / 2.0))
            smoothed_msg.poses.append(ps)

        self.pub_smoothed_path.publish(smoothed_msg)
        self.get_logger().info(
            f'Published /smoothed_path with {len(smoothed_msg.poses)} points')


def main(args=None):
    rclpy.init(args=args)
    node = SmootherNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
