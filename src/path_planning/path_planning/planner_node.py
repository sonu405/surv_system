import os
import heapq
import yaml
import numpy as np
from scipy.ndimage import distance_transform_edt, label
from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Empty
from std_srvs.srv import SetBool
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import tf2_ros


class GridMap:
    MOVES_4 = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    MOVES_8 = MOVES_4 + [(-1, -1), (-1, 1), (1, -1), (1, 1)]

    def __init__(self, occ_msg: OccupancyGrid, min_clearance: float = 0.25, safety_dist: float = 0.85):
        self.resolution = occ_msg.info.resolution
        self.origin_x = occ_msg.info.origin.position.x
        self.origin_y = occ_msg.info.origin.position.y
        self.W = occ_msg.info.width
        self.H = occ_msg.info.height
        self.cell_size = self.resolution
        self.min_clearance = min_clearance
        self.safety_dist = safety_dist

        raw_data = np.array(occ_msg.data, dtype=np.int8).reshape((self.H, self.W))
        # Transpose so index is [x_cell, y_cell]
        self.raw_grid = raw_data.T

        # Binary obstacle mask: occupancy > 50 are obstacles (walls, pillars)
        # Unknown cells (-1) outside the arena perimeter wall are also non-free
        # Free space is strictly where occupancy <= 50 and != -1
        # Obstacle cells for distance transform: where grid > 50 or == -1
        obstacle_mask = (self.raw_grid > 50) | (self.raw_grid == -1)

        # Distance transform gives distance (in meters) to nearest obstacle/boundary
        self.clearance = distance_transform_edt(~obstacle_mask) * self.resolution

        # Hard traversability grid: must have at least min_clearance
        self.traversable = (self.clearance >= self.min_clearance)
        self.regions, _ = label(self.traversable, structure=np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]]))

    def is_free(self, i: int, j: int) -> bool:
        return (0 <= i < self.W and 0 <= j < self.H and self.traversable[i, j])

    def can_step(self, start, end):
        i, j = start
        ni, nj = end
        return (self.is_free(ni, nj) and
                (i == ni or j == nj or (self.is_free(i, nj) and self.is_free(ni, j))))

    def segment_is_free(self, start, end):
        """Check the cells crossed by the segment, including both sides of a corner."""
        i, j = self.world_to_cell(*start)
        goal_i, goal_j = self.world_to_cell(*end)
        if not self.is_free(i, j):
            return False
        dx, dy = end[0] - start[0], end[1] - start[1]
        step_x, step_y = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        while (i, j) != (goal_i, goal_j):
            cross_x = ((self.origin_x + (i + (step_x > 0)) * self.resolution - start[0]) / dx
                       if i != goal_i else np.inf)
            cross_y = ((self.origin_y + (j + (step_y > 0)) * self.resolution - start[1]) / dy
                       if j != goal_j else np.inf)
            ni = i + step_x if cross_x <= cross_y + 1e-9 else i
            nj = j + step_y if cross_y <= cross_x + 1e-9 else j
            if not self.can_step((i, j), (ni, nj)):
                return False
            i, j = ni, nj
        return True

    def find_nearest_free(self, i: int, j: int, max_radius: int = 120, region=None):
        # Clamp initial search point to map bounds
        ci = max(0, min(self.W - 1, i))
        cj = max(0, min(self.H - 1, j))

        if self.is_free(ci, cj) and (region is None or self.regions[ci, cj] == region):
            return ci, cj

        best, best_d = None, 0.0
        for r in range(1, max_radius + 1):
            for di in range(-r, r + 1):
                for dj in range(-r, r + 1):
                    if max(abs(di), abs(dj)) == r:
                        ni, nj = ci + di, cj + dj
                        if (0 <= ni < self.W and 0 <= nj < self.H
                                and (region is None or self.regions[ni, nj] == region)):
                            d = self.clearance[ni, nj]
                            if d > best_d:
                                best_d = d
                                best = (ni, nj)
            if best_d >= self.min_clearance:
                return best
        return None

    def neighbors(self, i: int, j: int, connectivity: int = 8):
        moves = self.MOVES_8 if connectivity == 8 else self.MOVES_4
        for di, dj in moves:
            ni, nj = i + di, j + dj
            if self.can_step((i, j), (ni, nj)):
                # Base step distance
                step = self.cell_size * (np.sqrt(2) if di != 0 and dj != 0 else 1.0)
                # Clearance penalty: repels paths away from walls and corners
                d = self.clearance[ni, nj]
                penalty = 0.0
                if d < self.safety_dist:
                    ratio = (self.safety_dist - d) / (self.safety_dist - self.min_clearance)
                    penalty = 3.0 * (ratio ** 2) * step
                yield (ni, nj), step + penalty

    def world_to_cell(self, x: float, y: float):
        i = int(np.floor((x - self.origin_x) / self.resolution))
        j = int(np.floor((y - self.origin_y) / self.resolution))
        return i, j

    def cell_to_world(self, i: int, j: int):
        x = self.origin_x + (i + 0.5) * self.resolution
        y = self.origin_y + (j + 0.5) * self.resolution
        return x, y


class AStarPlanner:
    def __init__(self, grid_map: GridMap):
        self.map = grid_map

    def _octile(self, a: tuple, b: tuple) -> float:
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        return self.map.cell_size * (max(dx, dy) + (np.sqrt(2) - 1.0) * min(dx, dy))

    def _reconstruct(self, parent, start, goal):
        path, node = [], goal
        while node != start:
            path.append(node)
            node = tuple(parent[node])
        path.append(start)
        path.reverse()
        return path

    def plan(self, start: tuple, goal: tuple):
        W, H = self.map.W, self.map.H
        INF = float('inf')
        g_cost = np.full((W, H), INF, dtype=np.float64)
        parent = np.full((W, H, 2), -1, dtype=np.int32)
        closed = np.zeros((W, H), dtype=bool)

        g_cost[start] = 0.0
        open_heap = [(self._octile(start, goal), 0.0, start)]

        while open_heap:
            f_cur, g_cur, node = heapq.heappop(open_heap)
            if closed[node]:
                continue
            closed[node] = True

            if node == goal:
                return self._reconstruct(parent, start, goal)

            for (ni, nj), cost in self.map.neighbors(*node):
                if closed[ni, nj]:
                    continue
                g_new = g_cur + cost
                if g_new < g_cost[ni, nj]:
                    g_cost[ni, nj] = g_new
                    parent[ni, nj] = node
                    f_new = g_new + self._octile((ni, nj), goal)
                    heapq.heappush(open_heap, (f_new, g_new, (ni, nj)))

        return None


class WaypointPruner:
    """Safe Greedy Line-of-Sight Pruner (MIL Listing 5).

    Only connects waypoints if every intermediate cell on the Bresenham line
    satisfies minimum clearance, ensuring corners are never cut too close.
    """

    def __init__(self, grid_map: GridMap):
        self.map = grid_map

    def _los(self, a: tuple, b: tuple) -> bool:
        return self.map.segment_is_free(self.map.cell_to_world(*a), self.map.cell_to_world(*b))

    def prune(self, path: list) -> list:
        if len(path) <= 2:
            return path
        pruned = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1:
                if self._los(path[i], path[j]):
                    break
                j -= 1
            pruned.append(path[j])
            i = j
        return pruned


class PlannerNode(Node):
    def __init__(self):
        super().__init__('planner_node')

        # Leave extra space for the footprint, map discretization, and tracking error.
        self.declare_parameter('min_clearance', 0.25)
        self.declare_parameter('safety_dist', 0.85)
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('default_start_x', 0.0)
        self.declare_parameter('default_start_y', 0.0)
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('load_fallback_map', True)
        self.declare_parameter('require_localization', False)

        self.min_clearance = self.get_parameter('min_clearance').value
        self.safety_dist = self.get_parameter('safety_dist').value
        self.default_start_x = self.get_parameter('default_start_x').value
        self.default_start_y = self.get_parameter('default_start_y').value
        goal_topic = self.get_parameter('goal_topic').value
        map_yaml = self.get_parameter('map_yaml').value

        self.grid_map = None
        self.current_pose = None
        self.pending_goal = None
        self.reset_hold = False
        self.wait_for_manual_goal = False
        self.fallback_occ = None
        self.has_external_map = False

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, map_qos)
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, 10)
        # /initialpose enables RViz "2D Pose Estimate" toolbar button
        self.initial_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.initial_pose_callback, 10)

        self.goal_sub = self.create_subscription(
            PoseStamped, goal_topic, self.goal_callback, 10)
        self.create_subscription(PoseStamped, '/manual_goal_pose', self.manual_goal_callback, 10)
        self.create_subscription(PoseStamped, '/person_approach_goal', self.manual_goal_callback, 10)
        self.create_subscription(Empty, '/surveillance/person/cancel_robot_route', self.on_person_move, 10)
        self.create_service(SetBool, '~/reset_hold', self.on_reset_hold)
        # Also subscribe to /yolo_pose in case perception sends there
        if goal_topic != '/yolo_pose':
            self.create_subscription(PoseStamped, '/yolo_pose', self.goal_callback, 10)

        self.raw_path_pub = self.create_publisher(Path, '/raw_path', 10)
        self.path_pub = self.create_publisher(Path, '/planned_path', map_qos)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Fallback map loading from YAML
        if not map_yaml:
            try:
                pkg_nav = get_package_share_directory('robot_nav')
                default_yaml = os.path.join(pkg_nav, 'maps', 'ongoing_arena_map.yaml')
                if os.path.exists(default_yaml):
                    map_yaml = default_yaml
            except Exception:
                pass

        if self.get_parameter('load_fallback_map').value and map_yaml and os.path.exists(map_yaml):
            self.load_map_from_yaml(map_yaml)

        self.map_timer = self.create_timer(2.0, self._publish_fallback_map)
        self.plan_timer = self.create_timer(0.5, self.plan_pending_goal)

        self.get_logger().info(
            f'PlannerNode initialized (Safe A* with Obstacle Repulsion, min_clearance={self.min_clearance}m)')

    def _publish_fallback_map(self):
        if not self.has_external_map and self.fallback_occ is not None:
            self.fallback_occ.header.stamp = self.get_clock().now().to_msg()
            self.map_pub.publish(self.fallback_occ)

    def load_map_from_yaml(self, yaml_path: str):
        try:
            with open(yaml_path, 'r') as f:
                meta = yaml.safe_load(f)
            img_rel = meta.get('image', '')
            img_path = os.path.join(os.path.dirname(yaml_path), img_rel)
            if not os.path.exists(img_path):
                return
            with open(img_path, 'rb') as f:
                f.readline()  # P5
                line = f.readline()
                while line.startswith(b'#'):
                    line = f.readline()
                w, h = map(int, line.strip().split())
                f.readline()  # maxval
                raw = np.frombuffer(f.read(), dtype=np.uint8).reshape((h, w))

            occ = OccupancyGrid()
            occ.header.frame_id = 'map'
            occ.header.stamp = self.get_clock().now().to_msg()
            occ.info.resolution = float(meta['resolution'])
            occ.info.width = w
            occ.info.height = h
            occ.info.origin.position.x = float(meta['origin'][0])
            occ.info.origin.position.y = float(meta['origin'][1])
            occ.info.origin.orientation.w = 1.0

            flipped = np.flipud(raw)
            data = np.full((h, w), -1, dtype=np.int8)
            data[flipped == 254] = 0
            data[flipped == 0] = 100
            occ.data = [int(v) for v in data.flatten()]

            self.fallback_occ = occ
            self.grid_map = GridMap(occ, min_clearance=self.min_clearance, safety_dist=self.safety_dist)
            self.get_logger().info(
                f'Loaded default map from {yaml_path}: {w}x{h} cells, min_clearance={self.min_clearance}m')
            self.map_pub.publish(occ)
        except Exception as e:
            self.get_logger().warning(f'Failed to load default map from YAML: {e}')

    def map_callback(self, msg: OccupancyGrid):
        # Ignore our own published fallback map
        if (self.fallback_occ is not None and
                msg.info == self.fallback_occ.info and msg.data == self.fallback_occ.data):
            return
        self.has_external_map = True
        self.grid_map = GridMap(msg, min_clearance=self.min_clearance, safety_dist=self.safety_dist)
        self.get_logger().info(
            f'Received live map: {self.grid_map.W}x{self.grid_map.H} cells, resolution={self.grid_map.resolution}m')

    def amcl_callback(self, msg: PoseWithCovarianceStamped):
        self.current_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        self.current_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.get_logger().info(
            f'Start pose updated from RViz (2D Pose Estimate): [{self.current_pose[0]:.2f}, {self.current_pose[1]:.2f}]')

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            return (t.transform.translation.x, t.transform.translation.y)
        except Exception:
            pass
        if self.get_parameter('require_localization').value:
            return None
        if self.current_pose is not None:
            return self.current_pose
        return (self.default_start_x, self.default_start_y)

    def on_reset_hold(self, request, response):
        self.reset_hold = request.data
        if self.reset_hold:
            self.pending_goal = None
            self.wait_for_manual_goal = True
            self.cancel_route('Route cleared for robot reset.')
        response.success = True
        return response

    def on_person_move(self, _msg):
        self.pending_goal = None
        self.cancel_route('Route cleared while the person walks to a new location.')

    def manual_goal_callback(self, msg: PoseStamped):
        if not self.reset_hold:
            self.wait_for_manual_goal = False
            self.goal_callback(msg)

    def goal_callback(self, msg: PoseStamped):
        if self.reset_hold or self.wait_for_manual_goal:
            return
        self.pending_goal = msg
        self.plan_pending_goal()

    def cancel_route(self, reason):
        self.get_logger().warning(reason)
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        self.raw_path_pub.publish(path)
        self.path_pub.publish(path)

    def plan_pending_goal(self):
        if self.pending_goal is None:
            return
        if self.grid_map is None:
            self.get_logger().info('Goal queued until the map is available.', throttle_duration_sec=5.0)
            return
        start_xy = self.get_robot_pose()
        if start_xy is None:
            self.get_logger().info('Goal queued until the robot is localized.', throttle_duration_sec=5.0)
            return

        msg = self.pending_goal
        self.pending_goal = None
        goal_xy = (msg.pose.position.x, msg.pose.position.y)
        self.get_logger().info(
            f'Planning: [{start_xy[0]:.2f}, {start_xy[1]:.2f}] -> [{goal_xy[0]:.2f}, {goal_xy[1]:.2f}]')

        start_cell = self.grid_map.world_to_cell(*start_xy)
        goal_cell = self.grid_map.world_to_cell(*goal_xy)

        if not self.grid_map.is_free(*start_cell):
            self.cancel_route(f'Robot cell {start_cell} has insufficient clearance.')
            return

        # A free cell across a solid barrier is still unreachable from the robot.
        start_region = self.grid_map.regions[start_cell]
        reachable_goal = self.grid_map.find_nearest_free(*goal_cell, region=start_region)
        if reachable_goal is None:
            self.cancel_route(f'No reachable cell near goal {goal_cell}.')
            return
        goal_cell = reachable_goal

        planner = AStarPlanner(self.grid_map)
        raw_path = planner.plan(start_cell, goal_cell)

        if not raw_path:
            self.cancel_route('A* failed to find a path.')
            return

        # Publish raw grid path for visualization/debugging
        raw_msg = Path()
        raw_msg.header.frame_id = 'map'
        raw_msg.header.stamp = self.get_clock().now().to_msg()
        for ci, cj in raw_path:
            wx, wy = self.grid_map.cell_to_world(ci, cj)
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            ps.pose.position.z = 0.0
            ps.pose.orientation.w = 1.0
            raw_msg.poses.append(ps)
        self.raw_path_pub.publish(raw_msg)

        pruner = WaypointPruner(self.grid_map)
        pruned_path = pruner.prune(raw_path)

        self.get_logger().info(
            f'Path planned: {len(raw_path)} cells -> {len(pruned_path)} safe waypoints')

        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()

        for ci, cj in pruned_path:
            wx, wy = self.grid_map.cell_to_world(ci, cj)
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            ps.pose.position.z = 0.0
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)

        self.path_pub.publish(path_msg)
        self.get_logger().info(f'Published /planned_path with {len(path_msg.poses)} waypoints')



def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
