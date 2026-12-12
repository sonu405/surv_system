"""Publish a map YAML and image with ROS occupancy-grid semantics."""
import math
from pathlib import Path

import numpy as np
from PIL import Image
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from nav_msgs.msg import OccupancyGrid


def load_map(filename):
    """Decode a trinary map, preserving its dimensions, origin and thresholds."""
    filename = Path(filename)
    with filename.open() as stream:
        meta = yaml.safe_load(stream)
    if meta.get('mode', 'trinary') != 'trinary':
        raise ValueError('This publisher supports trinary maps')
    resolution = float(meta['resolution'])
    free = float(meta.get('free_thresh', 0.196))
    occupied = float(meta.get('occupied_thresh', 0.65))
    if resolution <= 0 or not 0 <= free < occupied <= 1:
        raise ValueError('Invalid map resolution or occupancy thresholds')
    with Image.open(filename.parent / meta['image']) as image:
        gray = np.asarray(image.convert('L'), dtype=float)
    probability = gray / 255.0 if meta.get('negate', 0) else 1.0 - gray / 255.0
    cells = np.full(gray.shape, -1, dtype=np.int8)
    cells[probability > occupied] = 100
    cells[probability < free] = 0
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = resolution
    msg.info.height, msg.info.width = gray.shape
    x, y, yaw = map(float, meta['origin'])
    msg.info.origin.position.x = x
    msg.info.origin.position.y = y
    msg.info.origin.orientation.z = math.sin(yaw / 2)
    msg.info.origin.orientation.w = math.cos(yaw / 2)
    msg.data = np.flipud(cells).flatten().tolist()
    return msg


class SimpleMapPublisher(Node):
    def __init__(self):
        super().__init__('simple_map_publisher')
        self.declare_parameter('yaml_filename', '')
        filename = self.get_parameter('yaml_filename').value
        self.map = load_map(filename)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(OccupancyGrid, '/map', qos)
        # Repeat for volatile subscribers such as rosbridge after reconnecting.
        self.timer = self.create_timer(2.0, self.publish_map)
        self.publish_map()
        self.get_logger().info(f'Loaded map {filename}: {self.map.info.width}x{self.map.info.height}')

    def publish_map(self):
        self.map.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.map)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SimpleMapPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
