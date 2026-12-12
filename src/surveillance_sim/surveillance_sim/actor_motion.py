"""Gazebo system for the person used by the automatic route test."""
from datetime import timedelta
import math

# Register the SDF element type before Gazebo passes it into configure.
import sdformat
from gz.math import Pose3d
from gz.msgs.int32_pb2 import Int32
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
        self.target = 0
        self.yaw = 0.0
        self.started_walking = None
        self.next_report = 0.0
        self.transport = Node()
        self.transport.subscribe(Int32, '/surveillance/person/target', self.on_target)
        self.reached = self.transport.advertise('/surveillance/person/at_stop', Int32)
        self.actor.set_animation_name(ecm, 'standing')
        self.actor.set_animation_time(ecm, timedelta())
        self.actor.set_trajectory_pose(ecm, Pose3d(self.x, self.y, self.z, 0, 0, 0))

    def on_target(self, msg):
        if 0 <= msg.data < len(self.points):
            self.target = msg.data

    def pre_update(self, info, ecm):
        if info.paused:
            return
        now = info.sim_time.total_seconds()
        target = self.target
        x, y = self.points[target]
        dx, dy = x - self.x, y - self.y
        remaining = math.hypot(dx, dy)
        travel = 0.65 * max(0.0, info.dt.total_seconds())
        if remaining > 1e-6:
            if self.started_walking is None:
                self.started_walking = now
                self.actor.set_animation_name(ecm, 'walking')
            fraction = min(1.0, travel / remaining)
            self.x += dx * fraction
            self.y += dy * fraction
            self.yaw = math.atan2(dy, dx)
            self.actor.set_trajectory_pose(ecm, Pose3d(self.x, self.y, self.z, 0, 0, self.yaw))
            self.actor.set_animation_time(ecm, timedelta(seconds=(now - self.started_walking) % 5.79))
            return

        if self.started_walking is not None:
            self.started_walking = None
            self.actor.set_animation_name(ecm, 'standing')
            self.actor.set_animation_time(ecm, timedelta())
            self.next_report = now
        self.actor.set_animation_time(ecm, timedelta(seconds=now % 5.0))
        if now >= self.next_report:
            self.reached.publish(Int32(data=target))
            self.next_report = now + 0.5


def get_system():
    return PersonMotion()
