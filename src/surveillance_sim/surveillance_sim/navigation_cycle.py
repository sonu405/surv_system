"""Run two camera-guided visits and return the simulator robot to its spawn."""
import math

import rclpy
from geometry_msgs.msg import PointStamped, Pose, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from path_planning.planner_node import AStarPlanner, GridMap, WaypointPruner
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Empty, Int32, String
from tf2_ros import Buffer, TransformException, TransformListener


# Both arena stops can be approached from the clear lane south of the person.
# Keep the approach endpoint clear of the actor's animated limbs.
APPROACH_STANDOFF = 1.5


def approach_point(person, confirmed_stop):
    return person[0], min(person[1], confirmed_stop[1]) - APPROACH_STANDOFF


def distance_to_segment(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if length_squared == 0:
        return math.dist(point, start)
    along = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared
    fraction = max(0.0, min(1.0, along))
    return math.dist(point, (start[0] + fraction * dx, start[1] + fraction * dy))


def walking_route(grid, start, target, robot):
    start_cell, end_cell = grid.world_to_cell(*start), grid.world_to_cell(*target)
    if not (grid.is_free(*start_cell) and grid.is_free(*end_cell)
            and grid.regions[start_cell] == grid.regions[end_cell]):
        return None
    if grid.segment_is_free(start, target):
        waypoints = [target]
    else:
        cells = AStarPlanner(grid).plan(start_cell, end_cell)
        if not cells:
            return None
        waypoints = [grid.cell_to_world(*cell) for cell in WaypointPruner(grid).prune(cells)]
        waypoints.append(target)
    if any(distance_to_segment(robot, a, b) < 0.70
           for a, b in zip([start, *waypoints], waypoints)):
        return None
    return waypoints


def choose_approach(grid, robot, target):
    start = grid.world_to_cell(*robot)
    if not grid.is_free(*start):
        return None
    heading = math.atan2(robot[1] - target[1], robot[0] - target[0])
    angles = [heading + index * math.tau / 16 for index in range(16)]
    candidates = [
        (target[0] + APPROACH_STANDOFF * math.cos(yaw),
         target[1] + APPROACH_STANDOFF * math.sin(yaw))
        for yaw in angles
    ]
    for point in sorted(candidates, key=lambda point: math.dist(robot, point)):
        end = grid.world_to_cell(*point)
        if not grid.is_free(*end) or grid.regions[start] != grid.regions[end]:
            continue
        if grid.segment_is_free(robot, point) and distance_to_segment(target, robot, point) >= 1.0:
            return point
        cells = AStarPlanner(grid).plan(start, end)
        if not cells:
            continue
        waypoints = [grid.cell_to_world(*cell) for cell in WaypointPruner(grid).prune(cells)]
        if all(distance_to_segment(target, a, b) >= 1.0 for a, b in
               zip([robot, *waypoints], [*waypoints, point])):
            return point
    return None


class NavigationCycle(Node):
    def __init__(self):
        super().__init__('surveillance_cycle')
        first = self.declare_parameter('first_person', [6.8, 4.7]).value
        second = self.declare_parameter('second_person', [9.2, 4.7]).value
        self.stops = [tuple(first), tuple(second)]
        self.world_origin = self.declare_parameter('world_origin', [-8.0, -3.0]).value
        self.route_clearance = self.declare_parameter('route_clearance', 0.52).value
        self.walk_grid = self.approach_grid = None
        self.actor_position = None
        self.robot_stationary = False
        self.custom_person = False
        self.manual_route = self.manual_destination = self.manual_approach = None
        self.manual_last_sent = None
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
        self.manual_goal_pub = self.create_publisher(PoseStamped, '/person_approach_goal', 10)
        self.actor_route_pub = self.create_publisher(PoseArray, '/surveillance/person/walk_route', 10)
        self.cancel_robot_pub = self.create_publisher(Empty, '/surveillance/person/cancel_robot_route', 10)
        self.actor_map_pub = self.create_publisher(PointStamped, '/surveillance/person/map_pose', 10)
        self.person_status_pub = self.create_publisher(String, '~/person_status', 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, retained)
        self.create_subscription(Pose, '/surveillance/person/actor_pose', self.on_actor_pose, 10)
        self.create_subscription(PoseStamped, '/manual_person_goal', self.on_person_goal, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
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

    def on_map(self, msg):
        if msg.header.frame_id == 'map':
            self.walk_grid = GridMap(msg, min_clearance=0.25)
            self.approach_grid = GridMap(msg, min_clearance=self.route_clearance)

    def on_actor_pose(self, msg):
        x, y = msg.position.x, msg.position.y
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        self.actor_position = (x - self.world_origin[0], y - self.world_origin[1])
        point = PointStamped()
        point.header.stamp = self.get_clock().now().to_msg()
        point.header.frame_id = 'map'
        point.point.x, point.point.y = self.actor_position
        self.actor_map_pub.publish(point)

    def on_person_goal(self, msg):
        if self.phase in ('person_preparing', 'person_walking') or self.at_stop == -1:
            self.report_person('Wait for the person to finish the current walk.')
            return
        robot = self.robot_position()
        target = (msg.pose.position.x, msg.pose.position.y)
        if msg.header.frame_id != 'map' or not all(map(math.isfinite, target)):
            self.report_person('The person destination must be a valid point on the map.')
            return
        if (self.walk_grid is None or self.actor_position is None or robot is None
                or not self.actor_route_pub.get_subscription_count()):
            self.report_person('Wait for the map, person, robot localization, and Gazebo bridge.')
            return

        waypoints = walking_route(self.walk_grid, self.actor_position, target, robot)
        if waypoints is None:
            self.report_person('Choose open floor the person can reach without crossing the robot.')
            return
        approach = choose_approach(self.approach_grid, robot, target)
        if approach is None:
            self.report_person('Choose a person destination with room for the robot to approach.')
            return

        route = PoseArray()
        route.header.frame_id = 'world'
        for x, y in waypoints:
            pose = Pose()
            pose.position.x = x + self.world_origin[0]
            pose.position.y = y + self.world_origin[1]
            pose.orientation.w = 1.0
            route.poses.append(pose)
        self.goal = None
        self.manual_route = route
        self.manual_destination = target
        self.manual_approach = approach
        self.cancel_robot_pub.publish(Empty())
        self.manual_last_sent = self.get_clock().now().nanoseconds * 1e-9
        self.set_phase('person_preparing')
        self.report_person(f'Person destination set to ({target[0]:.2f}, {target[1]:.2f}) m. Stopping the robot.')

    def tick_person_placement(self, robot):
        now = self.get_clock().now().nanoseconds * 1e-9
        due = self.manual_last_sent is None or now - self.manual_last_sent >= 1.0
        if self.phase == 'person_preparing':
            if self.controller != 'waiting_for_goal' or not self.robot_stationary:
                if due:
                    self.cancel_robot_pub.publish(Empty())
                    self.manual_last_sent = now
                return
            if now - self.manual_last_sent < 0.25:
                return
            self.manual_last_sent = None
            self.set_phase('person_walking')
            self.report_person('The person is walking. The robot is waiting.')
            return

        arrived = (self.at_stop == 2 and self.actor_position is not None
                   and math.dist(self.actor_position, self.manual_destination) < 0.08)
        if arrived and self.custom_person and self.manual_last_sent is not None:
            if now - self.stop_ready_since < 1.0:
                return
            if math.dist(robot, self.manual_approach) < 0.15:
                self.set_phase('person_visited')
                self.report_person('The person is staying and the robot is already at the approach point.')
            else:
                if self.send_goal(self.manual_approach, 'approaching_placed_person', manual=True):
                    self.report_person('The person is staying. The robot is approaching.')
            return
        if due:
            self.actor_route_pub.publish(self.manual_route)
            self.custom_person = True
            self.manual_last_sent = now

    def report_person(self, message):
        self.person_status_pub.publish(String(data=message))

    def on_odom(self, msg):
        twist = msg.twist.twist
        self.robot_stationary = abs(twist.linear.x) < 0.02 and abs(twist.angular.z) < 0.03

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
        if not self.custom_person:
            self.actor_pub.publish(Int32(data=0))
        self.set_phase('manual')

    def send_goal(self, point, phase, *, manual=False):
        publisher = self.manual_goal_pub if manual else self.goal_pub
        if not publisher.get_subscription_count():
            return False
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        stamp = self.get_clock().now().to_msg()
        goal.header.stamp = stamp
        goal.pose.position.x, goal.pose.position.y = point
        goal.pose.orientation.w = 1.0
        self.goal = point
        self.goal_stamp = (stamp.sec, stamp.nanosec)
        self.endpoint = None
        publisher.publish(goal)
        self.set_phase(phase)
        return True

    def tick(self):
        if self.phase in ('complete', 'manual', 'person_visited'):
            return
        robot = self.robot_position()
        if robot is None:
            return
        if self.phase in ('person_preparing', 'person_walking'):
            self.tick_person_placement(robot)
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
        if self.phase == 'approaching_placed_person':
            self.goal = None
            self.report_person('The robot reached the approach point. The person is staying.')
            self.set_phase('person_visited')
        elif self.phase == 'returning':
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
