"""Gazebo system for the person used by the automatic route test."""
from datetime import timedelta
import math

# Register the SDF element type before Gazebo passes it into configure.
import sdformat
from gz.math import Pose3d
from gz.msgs.int32_pb2 import Int32
from gz.msgs.pose_pb2 import Pose
from gz.msgs.pose_v_pb2 import Pose_V
from gz.sim import Actor
from gz.transport import Node


class PersonMotion:
    def configure(self, entity, sdf, ecm, _events):
        self.actor = Actor(entity)
        self.points = [
            (sdf.get_double('first_x'), sdf.get_double('first_y')),
            (sdf.get_double('second_x'), sdf.get_double('second_y')),
        ]
        self.x, self.y = self.points[0]
        self.z = sdf.get_double('height')
        self.command = (0, (self.points[0],))
        self.active_command = self.command
        self.waypoint = 0
        self.yaw = 0.0
        self.started_walking = None
        self.next_report = 0.0
        self.transport = Node()
        self.transport.subscribe(Int32, '/surveillance/person/target', self.on_target)
        self.transport.subscribe(Pose_V, '/surveillance/person/walk_route', self.on_walk_route)
        self.reached = self.transport.advertise('/surveillance/person/at_stop', Int32)
        self.position = self.transport.advertise('/surveillance/person/actor_pose', Pose)
        self.actor.set_animation_name(ecm, 'standing')
        self.actor.set_animation_time(ecm, timedelta())
        self.actor.set_trajectory_pose(ecm, Pose3d(self.x, self.y, self.z, 0, 0, 0))

    def on_target(self, msg):
        if 0 <= msg.data < len(self.points):
            self.command = (msg.data, (self.points[msg.data],))

    def on_walk_route(self, msg):
        route = tuple((pose.position.x, pose.position.y) for pose in msg.pose)
        if route and all(math.isfinite(value) for point in route for value in point):
            self.command = (2, route)

    def pre_update(self, info, ecm):
        if info.paused:
            return
        now = info.sim_time.total_seconds()
        command = self.command
        if self.active_command != command:
            self.active_command = command
            self.waypoint = 0
            self.next_report = now
        target, route = command
        remaining_travel = 0.65 * max(0.0, info.dt.total_seconds())
        while self.waypoint < len(route):
            x, y = route[self.waypoint]
            dx, dy = x - self.x, y - self.y
            remaining = math.hypot(dx, dy)
            if remaining <= 1e-6:
                self.waypoint += 1
                continue
            if remaining_travel <= 0.0:
                break
            travel = min(remaining_travel, remaining)
            self.x += dx * travel / remaining
            self.y += dy * travel / remaining
            self.yaw = math.atan2(dy, dx)
            remaining_travel -= travel
            self.actor.set_trajectory_pose(ecm, Pose3d(self.x, self.y, self.z, 0, 0, self.yaw))

        walking = self.waypoint < len(route)
        if walking:
            if self.started_walking is None:
                self.started_walking = now
                self.actor.set_animation_name(ecm, 'walking')
            self.actor.set_animation_time(ecm, timedelta(seconds=(now - self.started_walking) % 5.79))
        else:
            if self.started_walking is not None:
                self.started_walking = None
                self.actor.set_animation_name(ecm, 'standing')
                self.next_report = now
            self.actor.set_animation_time(ecm, timedelta(seconds=now % 5.0))

        if now >= self.next_report:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = self.x, self.y, self.z
            pose.orientation.w = 1.0
            self.position.publish(pose)
            self.reached.publish(Int32(data=-1 if walking else target))
            self.next_report = now + 0.5


def get_system():
    return PersonMotion()
