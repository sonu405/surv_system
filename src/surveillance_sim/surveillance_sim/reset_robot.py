"""Reset the simulator model and reinitialize localization before accepting goals."""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import ControlWorld, SetEntityPose
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool, Trigger


WORLD = '/world/surveillance_arena'


class RobotReset(Node):
    def __init__(self):
        super().__init__('robot_reset')
        self.spawn = self.declare_parameter('spawn_pose', [-8.0, -3.0, 0.01, 0.0]).value
        self.busy = threading.Lock()
        self.state = None
        self.stopped_at = None
        self.localized = None
        self.odom = None
        self.amcl_state = self.create_client(GetState, '/amcl/get_state')
        self.route_gate = self.create_client(SetBool, '/planner_node/reset_hold')
        self.world_control = self.create_client(ControlWorld, f'{WORLD}/control')
        self.set_pose = self.create_client(SetEntityPose, f'{WORLD}/set_pose/blocking')
        self.started = self.create_publisher(Empty, "~/started", 10)
        self.initial_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_velocity, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_localized, 10)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/mpc_path_follower/state', self.on_state, retained)
        self.reset_group = ReentrantCallbackGroup()
        self.create_service(Trigger, '/reset_robot', self.reset, callback_group=self.reset_group)

    def on_state(self, message):
        self.state = message.data

    def on_velocity(self, message):
        twist = message.twist
        self.stopped_at = (
            time.monotonic() if abs(twist.linear.x) < 0.001 and abs(twist.angular.z) < 0.001
            else None
        )

    @staticmethod
    def stamp_ns(message):
        stamp = message.header.stamp
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def on_odom(self, message):
        twist = message.twist.twist
        stationary = abs(twist.linear.x) < 0.02 and abs(twist.angular.z) < 0.03
        self.odom = (time.monotonic(), self.stamp_ns(message), stationary)

    def on_localized(self, message):
        if message.header.frame_id != 'map':
            return
        pose = message.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))
        close = math.hypot(pose.position.x, pose.position.y) < 0.35 and abs(yaw) < 0.25
        self.localized = (time.monotonic(), self.stamp_ns(message)) if close else None

    def request(self, client, request, label):
        if not client.wait_for_service(timeout_sec=1.5):
            raise RuntimeError(f'{label} is unavailable.')
        finished = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: finished.set())
        if not finished.wait(3.0):
            future.cancel()
            raise RuntimeError(f'{label} timed out.')
        return future.result()

    def call(self, client, request, label):
        result = self.request(client, request, label)
        if result is None or not result.success:
            raise RuntimeError(f'{label} rejected the reset.')

    @staticmethod
    def wait_for(condition, label, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            result = condition()
            if result:
                return result
            time.sleep(0.05)
        raise RuntimeError(f'{label} timed out.')

    def confirm_stopped(self, since):
        stopped_at = self.stopped_at
        return self.state == 'waiting_for_goal' and stopped_at is not None and stopped_at >= since

    def stationary_odom(self, since):
        odom = self.odom
        return odom if odom is not None and odom[0] >= since and odom[2] else None

    def localize_at_spawn(self, odom_stamp):
        # Zero timestamp asks AMCL to use its latest odometry rather than
        # extrapolating to a clock tick that has not reached TF yet.
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.pose.pose.orientation.w = 1.0
        initial.pose.covariance[0] = 0.0025
        initial.pose.covariance[7] = 0.0025
        initial.pose.covariance[35] = 0.01
        since = time.monotonic()
        next_publish = since
        deadline = since + 24.0
        while time.monotonic() < deadline:
            localized = self.localized
            if localized is not None and localized[0] >= since and localized[1] >= odom_stamp:
                return
            now = time.monotonic()
            if now >= next_publish:
                self.initial_pose.publish(initial)
                next_publish = now + 4.0
            time.sleep(0.05)
        raise RuntimeError('Localization at the spawn timed out. The robot is stopped. Retry reset.')

    def reset(self, _request, response):
        if not self.busy.acquire(blocking=False):
            response.message = 'A robot reset is already running.'
            return response
        try:
            amcl = self.request(self.amcl_state, GetState.Request(), 'AMCL lifecycle')
            if amcl.current_state.id != State.PRIMARY_STATE_ACTIVE:
                raise RuntimeError('Localization is inactive. Restart the Simulation in the Launcher.')
            since = time.monotonic()
            self.call(self.route_gate, SetBool.Request(data=True), 'Route hold')
            self.started.publish(Empty())
            self.wait_for(lambda: self.confirm_stopped(since), 'Stopping the robot', 3.0)

            # A paused simulator must advance to apply the pose and produce a fresh AMCL estimate.
            self.call(self.world_control, ControlWorld.Request(), 'Gazebo world control')
            since = time.monotonic()
            self.wait_for(lambda: self.stationary_odom(since), 'Waiting for the wheels to stop', 6.0)
            x, y, z, yaw = self.spawn
            request = SetEntityPose.Request()
            request.entity.name = 'turtlebot4'
            request.entity.type = Entity.MODEL
            request.pose.position.x = x
            request.pose.position.y = y
            request.pose.position.z = z
            request.pose.orientation.z = math.sin(yaw / 2.0)
            request.pose.orientation.w = math.cos(yaw / 2.0)
            self.call(self.set_pose, request, 'Gazebo robot pose')

            since = time.monotonic()
            _, odom_stamp, _ = self.wait_for(
                lambda: self.stationary_odom(since), 'Waiting for odometry at spawn', 6.0)
            self.localize_at_spawn(odom_stamp)
            self.call(self.route_gate, SetBool.Request(data=False), 'Route release')
            response.success = True
            response.message = 'Robot reset. Choose a new goal to test both paths.'
        except RuntimeError as exc:
            response.message = str(exc)
            self.get_logger().warning(response.message)
        finally:
            self.busy.release()
        return response


def main(args=None):
    rclpy.init(args=args)
    node = RobotReset()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
