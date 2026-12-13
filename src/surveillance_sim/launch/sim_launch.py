import fcntl
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from shlex import quote

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
    Shutdown,
    SetEnvironmentVariable,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node

# TurtleBot 4 spawn pose in the Gazebo world (open floor, clear of the shop and sheds).
ROBOT_POSE = {'x': '-8.0', 'y': '-3.0', 'z': '0.01', 'yaw': '0.0'}

# Seconds to wait before spawning, so Gazebo (and the actor mesh download) is ready.
SPAWN_DELAY = 10.0
ROUTE_CLEARANCE = 0.52


def generate_launch_description():
    # Keep the descriptor alive until this launch process exits. The kernel
    # releases the lock even if the launcher is interrupted.
    simulation_lock = None
    domain = int(os.environ.get('ROS_DOMAIN_ID') or '0')

    def acquire_simulation_lock(_context):
        nonlocal simulation_lock
        path = Path(tempfile.gettempdir()) / f'surveillance-{os.getuid()}-{domain}.lock'
        descriptor = path.open('a')
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            descriptor.close()
            raise RuntimeError(f'Surveillance simulation already running in ROS domain {domain}.') from exc
        simulation_lock = descriptor

    # The GUI and bridges are launched here and inherit the same partition.
    partition = f'surveillance-{os.getuid()}-{domain}-{os.getpid()}'

    pkg_sim = get_package_share_directory('surveillance_sim')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_tb4_sim = get_package_share_directory('nav2_minimal_tb4_sim')
    pkg_tb4_desc = get_package_share_directory('nav2_minimal_tb4_description')
    pkg_planning = get_package_share_directory('path_planning')
    pkg_nav = get_package_share_directory('robot_nav')

    world_file = os.path.join(pkg_sim, 'worlds', 'surveillance_arena.world')
    actor_plugin = ET.parse(world_file).find(
        ".//actor/plugin[module_name='surveillance_sim.actor_motion']")
    robot_xacro = os.path.join(pkg_tb4_desc, 'urdf', 'standard', 'turtlebot4.urdf.xacro')

    gui = LaunchConfiguration('gui')
    # The server renders sensors through EGL and starts independently of the
    # desktop viewer. A failed or closed viewer must not stop robot simulation.
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-s -r --headless-rendering -v 4 {quote(world_file)}',
            'on_exit_shutdown': 'true',
        }.items(),
    )

    gazebo_gui = ExecuteProcess(
        cmd=[FindExecutable(name='gz'), 'sim', '-g', '-v', '3', '--force-version', '10'],
        name='gazebo_gui',
        additional_env={'QT_QPA_PLATFORM': 'xcb'},
        condition=IfCondition(gui),
        output='screen',
    )

    # Encode at the Gazebo bridge so the dashboard and detector share one
    # JPEG stream instead of sending uncompressed frames across ROS processes.
    camera_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        name='camera_bridge',
        arguments=['/cam_pillar_north/image'],
        remappings=[('/cam_pillar_north/image', '/dashboard_camera/image')],
        parameters=[{'qos': 'sensor_data'}],
        output='screen',
        respawn=True,
        respawn_delay=2.0,
    )

    # Activate the side cameras only when a ROS client requests them.
    side_camera_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        name='side_camera_bridge',
        arguments=['/cam_shed_sw/image', '/cam_building_se/image'],
        parameters=[{'qos': 'sensor_data', 'lazy': True}],
        output='screen',
        respawn=True,
        respawn_delay=2.0,
    )

    # Publishes the robot_description topic that the spawn step reads,
    # plus the TF between the robot's links.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': Command(['xacro', ' ', robot_xacro]),
        }],
    )

    # Spawns the TurtleBot 4 and starts its bridges (/clock, /odom, /scan, /imu,
    # /tf, /joint_states, /cmd_vel, OAK-D camera). Provided by nav2_minimal_tb4_sim.
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_tb4_sim, 'launch', 'spawn_tb4.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'x_pose': ROBOT_POSE['x'],
            'y_pose': ROBOT_POSE['y'],
            'z_pose': ROBOT_POSE['z'],
            'yaw': ROBOT_POSE['yaw'],
        }.items()
    )

    yolo_node = Node(
        package='perception',
        executable='yolo_surveillance',
        name='yolo_node',
        output='screen',
        additional_env={'OMP_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1'},
        parameters=[{
            'use_sim_time': True,
            'goal_standoff': 0.80,
            'compressed_input': '/dashboard_camera/image/compressed',
            'fuse_fixed_cameras': True,
            'robot_camera_topic': '/rgbd_camera/image/compressed',
            # Preserve detail on the small, obliquely viewed actor.
            'inference_size': 960,
            'automatic_goals': actor_plugin is None,
            'person_confidence': 0.18 if actor_plugin is not None else 0.30,
            'calibration_file': os.path.join(pkg_sim, 'worlds', 'camera_calibration.yaml'),
            'map_offset_x': -float(ROBOT_POSE['x']),
            'map_offset_y': -float(ROBOT_POSE['y']),
        }],
    )

    path_planning = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_planning, 'launch', 'planning_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'min_clearance': str(ROUTE_CLEARANCE),
        }.items()
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav, 'launch', 'nav_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'map_yaml': os.path.join(pkg_sim, 'worlds', 'arena_nav.yaml'),
        }.items(),
    )

    controller = Node(
        package='control', executable='mpc_follower', name='mpc_path_follower',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'stamped_cmd': True,
            'cmd_topic': '/cmd_vel_requested',
            'min_clearance': ROUTE_CLEARANCE,
            'v_ref': 0.48,
            'v_max': 0.50,
            'linear_effort_weight': 0.65,
            # The TurtleBot4 DiffDrive plugin saturates at 0.5 m/s.
            'drive_linear_max': 0.5,
        }],
    )

    velocity_guard = Node(
        package='control', executable='velocity_guard', output='screen',
        on_exit=[Shutdown(reason='Velocity guard exited')],
        parameters=[{'use_sim_time': True}],
    )

    reset_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        name='reset_bridge',
        arguments=[
            '/world/surveillance_arena/control@ros_gz_interfaces/srv/ControlWorld',
            '/world/surveillance_arena/set_pose/blocking@ros_gz_interfaces/srv/SetEntityPose',
        ],
    )
    reset_robot = Node(
        package='surveillance_sim', executable='reset_robot', output='screen',
        parameters=[{
            'use_sim_time': True,
            'spawn_pose': [float(ROBOT_POSE[key]) for key in ('x', 'y', 'z', 'yaw')],
        }],
    )

    automatic_cycle = []
    if actor_plugin is not None:
        person_bridge = Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            name='person_motion_bridge',
            arguments=[
                '/surveillance/person/target@std_msgs/msg/Int32]gz.msgs.Int32',
                '/surveillance/person/at_stop@std_msgs/msg/Int32[gz.msgs.Int32',
                '/surveillance/person/walk_route@geometry_msgs/msg/PoseArray]gz.msgs.Pose_V',
                '/surveillance/person/actor_pose@geometry_msgs/msg/Pose[gz.msgs.Pose',
            ],
        )
        cycle = Node(
            package='surveillance_sim', executable='navigation_cycle', output='screen',
            parameters=[{
                'use_sim_time': True,
                'world_origin': [float(ROBOT_POSE['x']), float(ROBOT_POSE['y'])],
                'route_clearance': ROUTE_CLEARANCE,
                'first_person': [
                    float(actor_plugin.findtext('first_x')) - float(ROBOT_POSE['x']),
                    float(actor_plugin.findtext('first_y')) - float(ROBOT_POSE['y']),
                ],
                'second_person': [
                    float(actor_plugin.findtext('second_x')) - float(ROBOT_POSE['x']),
                    float(actor_plugin.findtext('second_y')) - float(ROBOT_POSE['y']),
                ],
            }],
        )
        automatic_cycle = [person_bridge, cycle]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        # The simulator, GUI, and bridges share this host. Keep their transport
        # away from interfaces that can disconnect or change address mid-route.
        OpaqueFunction(function=acquire_simulation_lock),
        SetEnvironmentVariable('GZ_IP', EnvironmentVariable('GZ_IP', default_value='127.0.0.1')),
        SetEnvironmentVariable('GZ_PARTITION', EnvironmentVariable('GZ_PARTITION', default_value=partition)),
        gazebo,
        gazebo_gui,
        camera_bridge,
        side_camera_bridge,
        robot_state_publisher,
        localization,
        controller,
        velocity_guard,
        reset_bridge,
        reset_robot,
        TimerAction(period=SPAWN_DELAY, actions=[spawn_robot]),
        yolo_node,
        path_planning,
        *automatic_cycle,
    ])
