"""Final velocity publisher for the simulated TurtleBot."""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from path_planning.planner_node import GridMap
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .mpc_follower_node import quat_to_yaw


FOOTPRINT = 0.30
PERSON_CLEARANCE = 0.58
BRAKING = 0.65
REACTION = 0.35
STEP = 0.04


def safe_speed(distance):
    delay = BRAKING * REACTION
    return math.sqrt(delay**2 + 2.0 * BRAKING * distance) - delay


def stopping_distance(speed):
    return speed * REACTION + speed**2 / (2.0 * BRAKING)


def arc_centers(distance, curvature):
    arc = np.linspace(0.0, distance, math.ceil(distance / STEP) + 1)
    bend = arc * curvature
    return arc, np.column_stack([
        arc * np.sinc(bend / np.pi),
        0.5 * arc * bend * np.sinc(bend / (2.0 * np.pi))**2,
    ])


def rotate_translate(points, yaw, translation):
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + translation


def free_distance(distance, curvature, obstacles, radii, map_pose, grid):
    arc, centers = arc_centers(distance, curvature)
    # Use a half-sample buffer for obstacles between two footprint samples.
    near = np.linalg.norm(obstacles, axis=1) <= distance + max(FOOTPRINT, PERSON_CLEARANCE) + STEP
    offsets = centers[:, None, :] - obstacles[None, near, :]
    hits = np.any(np.sum(offsets**2, axis=2) <= (radii[near] + STEP / 2.0)**2, axis=1)
    if np.any(hits):
        first = np.flatnonzero(hits)[0]
        if first == 0:
            return 0.0
        arc, centers = arc[:first], centers[:first]
    world = rotate_translate(centers, map_pose[2], map_pose[:2])
    if not grid.is_free(*grid.world_to_cell(*world[0])):
        return 0.0
    for i, (start, end) in enumerate(zip(world, world[1:])):
        if not grid.segment_is_free(start, end):
            return float(arc[i])
    return float(arc[-1])


def filter_velocity(requested, measured, obstacles, radii, map_pose, grid, coverage):
    v, w = requested
    actual_v, actual_w = measured
    speed = min(v, safe_speed(coverage))
    if actual_v > 0.03:
        distance = stopping_distance(actual_v)
        if distance > coverage:
            return 0.0, 0.0
        # Wheels continue moving during braking. Check the measured arc and the
        # straight coast that can occur when the turn command drops first.
        for curvature in (actual_w / actual_v, 0.0):
            if free_distance(distance, curvature, obstacles, radii, map_pose, grid) < distance:
                return 0.0, 0.0

    distance = stopping_distance(speed)
    available = free_distance(
        distance, w / v if v > 1e-6 else 0.0, obstacles, radii, map_pose, grid)
    if v > 1e-6:
        speed = min(speed, safe_speed(available))
        return speed, w * speed / v
    if (not grid.is_free(*grid.world_to_cell(*map_pose[:2])) or
            np.any(np.linalg.norm(obstacles, axis=1) <= radii)):
        return 0.0, 0.0
    return 0.0, w


class VelocityGuard(Node):
    def __init__(self):
        super().__init__('velocity_guard')
        self.command = self.scan = self.odom = self.person = self.grid = None
        self.last_tick_time = None
        self.scan_cache = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(TwistStamped, '/cmd_vel_requested', self.on_command, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointStamped, '/person_map', self.on_person, 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.timer_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=self.timer_clock)

    def on_command(self, msg):
        self.command = msg, time.monotonic()

    def on_odom(self, msg):
        self.odom = msg, time.monotonic()

    def on_scan(self, msg):
        self.scan = msg, time.monotonic()

    def on_person(self, msg):
        if msg.header.frame_id == 'map' and np.isfinite([msg.point.x, msg.point.y]).all():
            self.person = msg

    def on_map(self, msg):
        if msg.header.frame_id == 'map' and msg.info.width and msg.info.height:
            self.grid = GridMap(msg, min_clearance=FOOTPRINT)

    def stamp_time(self, stamp):
        return Time.from_msg(stamp, clock_type=self.get_clock().clock_type)

    def fresh(self, timed_msg, now, max_age):
        if timed_msg is None:
            return False
        msg, received = timed_msg
        return (0 <= (now - self.stamp_time(msg.header.stamp)).nanoseconds * 1e-9 <= max_age
                and time.monotonic() - received <= 2.0)

    def transform_pose(self, target, source, stamp):
        transform = self.tf.lookup_transform(target, source, stamp).transform
        return (transform.translation.x, transform.translation.y, quat_to_yaw(transform.rotation))

    def scan_points(self, scan):
        if not (math.isfinite(scan.range_min) and math.isfinite(scan.range_max)
                and 0 < scan.range_min < scan.range_max
                and math.isfinite(scan.angle_min) and math.isfinite(scan.angle_increment)
                and abs(scan.angle_increment) * (len(scan.ranges) - 1) >= math.tau - 0.05):
            raise ValueError('Incomplete scan coverage')
        ranges = np.asarray(scan.ranges)
        valid = (ranges >= scan.range_min) & (ranges <= scan.range_max) & np.isfinite(ranges)
        close = np.isneginf(ranges) | ((ranges >= 0) & (ranges < scan.range_min))
        if not np.all(valid | close | np.isposinf(ranges)):
            raise ValueError('Unobserved lidar sectors')
        keep = valid | close
        angles = scan.angle_min + np.flatnonzero(keep) * scan.angle_increment
        distances = np.maximum(ranges[keep], scan.range_min)
        points = np.column_stack([distances * np.cos(angles), distances * np.sin(angles)])
        x, y, yaw = self.transform_pose('odom', scan.header.frame_id, self.stamp_time(scan.header.stamp))
        return rotate_translate(points, yaw, (x, y))

    def latest_scan_points(self, now):
        if self.scan_cache is not None and self.scan_cache[0] is self.scan:
            return self.scan_cache
        try:
            points = self.scan_points(self.scan[0])
        except TransformException:
            # Lidar can arrive a few milliseconds before its odom transform.
            # Use the last correctly projected scan until the new TF catches up.
            if self.scan_cache is not None and self.fresh(self.scan_cache[0], now, .35):
                return self.scan_cache
            raise
        self.scan_cache = (self.scan, points)
        return self.scan_cache

    def command_for(self, now):
        if (self.grid is None or not self.fresh(self.command, now, .35)
                or not self.fresh(self.odom, now, .25) or not self.fresh(self.scan, now, .35)):
            return 0.0, 0.0

        cmd, odom = self.command[0], self.odom[0]
        if odom.header.frame_id != 'odom' or odom.child_frame_id != 'base_link':
            return 0.0, 0.0
        requested = (cmd.twist.linear.x, cmd.twist.angular.z)
        measured = (odom.twist.twist.linear.x, odom.twist.twist.angular.z)
        if not np.isfinite([*requested, *measured]).all() or min(requested[0], measured[0]) < -.03:
            return 0.0, 0.0
        requested = max(requested[0], 0.0), requested[1]
        if requested == (0.0, 0.0):
            return requested

        try:
            (scan, _), points = self.latest_scan_points(now)
            map_odom = self.transform_pose('map', 'odom', Time())
        except (TransformException, ValueError) as exc:
            self.get_logger().warning(f'Waiting for valid safety transforms and scan: {exc}',
                                      throttle_duration_sec=3.0)
            return 0.0, 0.0
        pose = odom.pose.pose
        origin = (pose.position.x, pose.position.y)
        yaw = quat_to_yaw(pose.orientation)
        if not np.isfinite([*origin, yaw, *map_odom]).all():
            return 0.0, 0.0
        map_origin = rotate_translate(np.asarray(origin), map_odom[2], map_odom[:2])
        map_pose = (*map_origin, yaw + map_odom[2])
        obstacles = rotate_translate(points - origin, -yaw, (0, 0))
        radii = np.full(len(obstacles), FOOTPRINT)
        if self.person is not None and 0 <= (now - self.stamp_time(self.person.header.stamp)).nanoseconds <= 750_000_000:
            relative = np.array([[self.person.point.x - map_pose[0], self.person.point.y - map_pose[1]]])
            obstacles = np.vstack([obstacles, rotate_translate(relative, -map_pose[2], (0, 0))])
            radii = np.append(radii, PERSON_CLEARANCE)
        return filter_velocity(requested, measured, obstacles, radii, map_pose, self.grid,
                               max(0.0, scan.range_max - .6))

    def tick(self):
        now = self.get_clock().now()
        if self.last_tick_time is not None and now < self.last_tick_time:
            self.command = self.scan = self.odom = self.person = self.scan_cache = None
        self.last_tick_time = now
        self.publish(now, *self.command_for(now))

    def publish(self, now, v, w):
        msg = TwistStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    guard = VelocityGuard()
    try:
        rclpy.spin(guard)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            guard.publish(guard.get_clock().now(), 0.0, 0.0)
        guard.destroy_node()
        rclpy.try_shutdown()
