#!/usr/bin/env python3
import os
import math
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

# ---- Simulated person ----------------------------------------------
# Gazebo world coordinates in meters. The approach route detours around the shop.
ACTOR_STAND_XY = (-1.2, 1.7)
ACTOR_SECOND_XY = (1.2, 1.7)
ACTOR_WALKS = False  # True restores the uninterrupted legacy walk cycle.

ACTOR_SCALE = 1.0        # keep skin and animation scale equal
ACTOR_Z = 1.0            # walk.dae origin is near hip height; tune until the feet touch the floor
SHOW_HEIGHT_REF = True # True adds a 1.8 m red pole to compare the person against

# ---- Camera sensor settings (shared by the SDF and the calibration) ----
IMG_W = 640
IMG_H = 640
HFOV = 1.22              # radians

# Single source of truth for every camera: the world file AND the
# calibration file are both generated from this list.
# (name, x, y, z, target_x, target_y, target_z)
CAMERAS = [
    ("cam_pillar_north", 4.7, 3.2, 7.2, 0.5, -2.5, 1.0),
    ("cam_shed_sw", -11.8, -3.8, 3.8, 2.0, -1.0, 1.0),
    ("cam_building_se", 10.5, -3.8, 4.8, 1.0, -1.0, 1.0),
]


# Gazebo Transport topic for each camera: "<camera_name>/image".
# These must match the bridge arguments in sim_launch.py.
def camera_topic(name):
    return f"{name}/image"


def look_at(x, y, z, target_x, target_y, target_z):
    """Yaw and pitch (radians) that point a camera at the target."""
    dx = target_x - x
    dy = target_y - y
    dz = z - target_z
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(dz, math.hypot(dx, dy))
    return yaw, pitch


def create_box_link(name, x, y, z, dx, dy, dz, yaw=0.0, pitch=0.0, color="0.55 0.55 0.55 1"):
    return f"""
      <link name="{name}">
        <pose>{x:.3f} {y:.3f} {z:.3f} 0 {pitch:.4f} {yaw:.4f}</pose>
        <collision name="{name}_col">
          <geometry><box><size>{dx:.3f} {dy:.3f} {dz:.3f}</size></box></geometry>
        </collision>
        <visual name="{name}_vis">
          <geometry><box><size>{dx:.3f} {dy:.3f} {dz:.3f}</size></box></geometry>
          <material>
            <ambient>{color}</ambient>
            <diffuse>{color}</diffuse>
          </material>
        </visual>
      </link>"""


def create_wall_segment(idx, x1, y1, x2, y2, height=3.0, thickness=0.3, color="0.65 0.65 0.65 1"):
    dx = x2 - x1
    dy = y2 - y1
    length = math.hypot(dx, dy)
    cx = (x1 + x2) / 2.0
    cy = (y1 + y2) / 2.0
    yaw = math.atan2(dy, dx)
    return create_box_link(f"wall_{idx}", cx, cy, height / 2.0, length, thickness, height, yaw=yaw, color=color)


def create_camera_model(name, x, y, z, target_x, target_y, target_z=1.0):
    yaw, pitch = look_at(x, y, z, target_x, target_y, target_z)

    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 {pitch:.4f} {yaw:.4f}</pose>
      <link name="camera_link">
        <visual name="cam_housing">
          <geometry><box><size>0.35 0.15 0.15</size></box></geometry>
          <material>
            <ambient>0.85 0.85 0.85 1</ambient>
            <diffuse>0.85 0.85 0.85 1</diffuse>
          </material>
        </visual>
        <visual name="cam_lens">
          <pose>0.18 0 0 0 1.5708 0</pose>
          <geometry><cylinder><radius>0.05</radius><length>0.05</length></cylinder></geometry>
          <material>
            <ambient>0.1 0.1 0.1 1</ambient>
            <diffuse>0.1 0.1 0.1 1</diffuse>
          </material>
        </visual>
        <sensor type="camera" name="{name}_sensor">
          <topic>{camera_topic(name)}</topic>
          <update_rate>10.0</update_rate>
          <camera name="head">
            <horizontal_fov>{HFOV}</horizontal_fov>
            <image>
              <width>{IMG_W}</width>
              <height>{IMG_H}</height>
              <format>R8G8B8</format>
            </image>
            <clip>
              <near>0.2</near>
              <far>50.0</far>
            </clip>
          </camera>
        </sensor>
      </link>
    </model>"""


# ---- Calibration --------------------------------------------------------
def intrinsics():
    """Pinhole K from the SDF image size and horizontal FOV (no distortion)."""
    f = (IMG_W / 2.0) / math.tan(HFOV / 2.0)
    return np.array([[f, 0.0, IMG_W / 2.0],
                     [0.0, f, IMG_H / 2.0],
                     [0.0, 0.0, 1.0]])


# Gazebo camera frame: x forward, y left, z up.
# OpenCV optical frame: x right, y down, z forward.
# These rows say which gazebo axis each optical axis points along.
R_OPT_FROM_GZ = np.array([[0.0, -1.0, 0.0],
                          [0.0, 0.0, -1.0],
                          [1.0, 0.0, 0.0]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def camera_calibration(x, y, z, target_x, target_y, target_z):
    """K, R, t, H for one camera. World point -> pixel: x_pix ~ K (R X + t).
    H maps floor points (X, Y, 1) at Z = 0 to pixels."""
    yaw, pitch = look_at(x, y, z, target_x, target_y, target_z)
    K = intrinsics()
    R_world_from_cam_gz = rot_z(yaw) @ rot_y(pitch)       # SDF pose is roll 0, pitch, yaw
    R = R_OPT_FROM_GZ @ R_world_from_cam_gz.T             # world -> optical
    C = np.array([x, y, z])
    t = -R @ C
    H = K @ np.column_stack((R[:, 0], R[:, 1], t))        # drop R's 3rd column: Z = 0
    return K, R, t, H


def _fmt(m):
    """Matrix -> YAML flow list of lists."""
    return "[" + ", ".join("[" + ", ".join(f"{v:.9g}" for v in row) + "]" for row in np.atleast_2d(m)) + "]"


def write_calibration(path):
    lines = [
        "# Generated by generate_world.py - do not edit by hand.",
        "# H maps floor points (X, Y, 1) in the Gazebo WORLD frame to pixels.",
        "# Invert it to turn a foot pixel into world (X, Y).",
        f"image_width: {IMG_W}",
        f"image_height: {IMG_H}",
        "cameras:",
    ]
    for name, x, y, z, tx, ty, tz in CAMERAS:
        K, R, t, H = camera_calibration(x, y, z, tx, ty, tz)
        lines += [
            f"  {name}:",
            f"    K: {_fmt(K)}",
            f"    R: {_fmt(R)}",
            f"    t: [{', '.join(f'{v:.9g}' for v in t)}]",
            f"    H: {_fmt(H)}",
        ]
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"Generated calibration at: {os.path.abspath(path)}")


# Modern Gazebo loads nothing implicitly: physics, sensors (rendering),
# the GUI scene feed and user commands are all separate system plugins.
# Imu and Contact are needed by the TurtleBot 4's IMU and bumper sensors.
WORLD_SYSTEMS = """
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
"""

# Inline sun + ground so the world loads offline (model:// would go through Fuel).
WORLD_ENVIRONMENT = """
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""

ACTOR_MESH = "https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae"


def actor_motion_script():
    """Hold the actor in place or run the standing/walking cycle."""
    first_stand_seconds = 10.0
    stand_seconds = 5.0
    walk_seconds = 60.0
    laps = 8
    waypoints_per_lap = 12
    radius_x, radius_y = 0.9, 1.0
    stand_x, stand_y = ACTOR_STAND_XY
    center_x, center_y = stand_x, stand_y - radius_y
    rest_pose = (stand_x, stand_y, 0.0)

    def waypoint(seconds, x, y, yaw):
        return (
            f'          <waypoint><time>{seconds:.3f}</time>'
            f'<pose>{x:.4f} {y:.4f} {ACTOR_Z} 0 0 {yaw:.4f}</pose></waypoint>'
        )

    if not ACTOR_WALKS:
        return f"""      <script>
        <loop>true</loop>
        <delay_start>0.0</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="standing">
{waypoint(0.0, *rest_pose)}
{waypoint(stand_seconds, *rest_pose)}
        </trajectory>
      </script>"""

    # A closed oval is used when the walking cycle is enabled.
    walk_waypoints = []
    count = laps * waypoints_per_lap
    for index in range(count):
        phase = math.tau * (index % waypoints_per_lap) / waypoints_per_lap
        x = center_x + radius_x * math.sin(phase)
        y = center_y + radius_y * math.cos(phase)
        yaw = math.atan2(-radius_y * math.sin(phase), radius_x * math.cos(phase))
        walk_waypoints.append(waypoint(walk_seconds * index / count, x, y, yaw))
    walk_waypoints.append(waypoint(walk_seconds, *rest_pose))

    # Gazebo Sim 10 applies the start delay once. It holds the first pose during
    # the delay, then loops the two local-time trajectories below.
    walk = "\n".join(walk_waypoints)
    return f"""      <script>
        <loop>true</loop>
        <delay_start>{first_stand_seconds - stand_seconds:.1f}</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="standing">
{waypoint(0.0, *rest_pose)}
{waypoint(stand_seconds, *rest_pose)}
        </trajectory>
        <trajectory id="1" type="walking">
{walk}
        </trajectory>
      </script>"""


def actor_motion_plugin():
    if ACTOR_WALKS:
        return ''
    first_x, first_y = ACTOR_STAND_XY
    second_x, second_y = ACTOR_SECOND_XY
    return f"""      <plugin filename="gz-sim-python-system-loader-system"
              name="gz::sim::systems::PythonSystemLoader">
        <module_name>surveillance_sim.actor_motion</module_name>
        <first_x>{first_x}</first_x><first_y>{first_y}</first_y>
        <second_x>{second_x}</second_x><second_y>{second_y}</second_y>
        <height>{ACTOR_Z}</height>
      </plugin>"""


def write_navigation_map(out_dir, perimeter, arena_links):
    """Rasterize the SDF collision boxes in the map frame used by AMCL."""
    resolution = 0.05
    world_x, world_y = -20.0, -15.0
    # The map origin in world coordinates is relative to the robot's default spawn.
    spawn_x, spawn_y = -8.0, -3.0
    width, height = 820, 620
    xs = world_x + (np.arange(width) + 0.5) * resolution
    ys = world_y + (np.arange(height) + 0.5) * resolution
    x, y = np.meshgrid(xs, ys)

    inside = np.zeros(x.shape, dtype=bool)
    for (x0, y0), (x1, y1) in zip(perimeter, perimeter[1:] + perimeter[:1]):
        if y0 != y1:
            inside ^= ((y0 > y) != (y1 > y)) & (x < x0 + (y-y0)*(x1-x0)/(y1-y0))
    pixels = np.where(inside, 254, 205).astype(np.uint8)

    # Include any pixel whose square can intersect a collision footprint.
    cell_margin = resolution / math.sqrt(2.0)
    for link in ET.fromstring('<model>' + ''.join(arena_links) + '</model>'):
        collision = link.find('collision/geometry/box/size')
        if collision is None:
            continue
        cx, cy, cz, roll, pitch, yaw = map(float, link.findtext('pose').split())
        dx, dy, dz = map(float, collision.text.split())
        if roll or pitch:
            raise ValueError(f"Navigation map requires level collision boxes: {link.get('name')}")
        if cz - dz / 2.0 > 0.42 or cz + dz / 2.0 <= 0.0:
            continue
        c, s = math.cos(yaw), math.sin(yaw)
        along = (x - cx)*c + (y - cy)*s
        across = -(x - cx)*s + (y - cy)*c
        hits = (np.abs(along) <= dx / 2 + cell_margin) & (np.abs(across) <= dy / 2 + cell_margin)
        pixels[hits] = 0

    Image.fromarray(np.flipud(pixels)).save(os.path.join(out_dir, 'arena_nav.png'))
    with open(os.path.join(out_dir, 'arena_nav.yaml'), 'w') as f:
        f.write(f"""image: arena_nav.png
mode: trinary
resolution: {resolution}
origin: [{world_x - spawn_x}, {world_y - spawn_y}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
""")


def generate_world():
    links = []

    perimeter_pts = [
        (-16, 10), (-10, 14), (6, 13), (12, 10), (18, 6),
        (19, -4), (14, -11), (6, -13), (-4, -12), (-14, -9), (-18, -2)
    ]
    for i in range(len(perimeter_pts)):
        x1, y1 = perimeter_pts[i]
        x2, y2 = perimeter_pts[(i + 1) % len(perimeter_pts)]
        links.append(create_wall_segment(f"perim_{i}", x1, y1, x2, y2, height=2.5))

    links.append(create_wall_segment("baffle_top", -8, 13.5, -8, 9.5, height=2.5))
    links.append(create_wall_segment("baffle_bot1", -3, -12, -3, -8.5, height=2.5))
    links.append(create_wall_segment("baffle_bot2", 4, -12.5, 4, -9.0, height=2.5))

    links.append(create_box_link("shop_body", -5.0, 2.0, 1.75, 5.0, 4.0, 3.5, color="0.5 0.5 0.5 1"))
    links.append(create_box_link("shop_canopy", -2.0, 2.0, 2.8, 1.5, 4.2, 0.25, color="0.6 0.6 0.6 1"))

    pillars = [
        ("pillar_1", -1.0, -2.0, 5.5),
        ("pillar_2",  3.5, -1.0, 6.0),
        ("pillar_3",  5.5,  3.5, 7.5),
        ("pillar_4",  4.5, -4.5, 5.5),
    ]
    for name, px, py, h in pillars:
        links.append(create_box_link(name, px, py, h / 2.0, 1.2, 1.2, h, color="0.48 0.48 0.48 1"))

    links.append(create_box_link("shed_sw", -13.5, -4.5, 1.75, 3.5, 2.5, 3.5, yaw=0.4, color="0.42 0.42 0.42 1"))
    links.append(create_box_link("shed_se",  13.0, -5.5, 2.25, 5.0, 4.0, 4.5, yaw=-0.5, color="0.45 0.38 0.32 1"))
    links.append(create_box_link("shed_ne",  11.5,  6.5, 1.5,  3.0, 2.5, 3.0, yaw=-0.3, color="0.52 0.52 0.52 1"))

    if SHOW_HEIGHT_REF:
        links.append(create_box_link("height_ref", -3.5, -4.0, 0.9, 0.1, 0.1, 1.8, color="1.0 0.0 0.0 1"))

    cameras_xml = [create_camera_model(*cam) for cam in CAMERAS]

    sdf_content = f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="surveillance_arena">

    <physics name="surveillance_physics" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
{WORLD_SYSTEMS}
{WORLD_ENVIRONMENT}
    <model name="arena_structures">
      <static>true</static>
      {"".join(links)}
    </model>

    {"".join(cameras_xml)}

    <actor name="walking_person">
      <skin>
        <filename>{ACTOR_MESH}</filename>
        <scale>{ACTOR_SCALE}</scale>
      </skin>
      <animation name="walking">
        <filename>{ACTOR_MESH}</filename>
        <scale>{ACTOR_SCALE}</scale>
        <interpolate_x>true</interpolate_x>
      </animation>
      <animation name="standing">
        <filename>{ACTOR_MESH.replace("walk.dae", "stand.dae")}</filename>
        <scale>{ACTOR_SCALE}</scale>
      </animation>
{actor_motion_script()}
{actor_motion_plugin()}
    </actor>

  </world>
</sdf>
"""
    out_dir = os.path.join(os.path.dirname(__file__), "..", "worlds")
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, "surveillance_arena.world")

    with open(out_path, "w") as f:
        f.write(sdf_content)
    print(f"Generated world at: {os.path.abspath(out_path)}")

    write_calibration(os.path.join(out_dir, "camera_calibration.yaml"))
    write_navigation_map(out_dir, perimeter_pts, links)


if __name__ == "__main__":
    generate_world()