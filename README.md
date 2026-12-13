# Sentinel surveillance simulation

Sentinel uses Gazebo to simulate a surveillance camera, a walking person, and a TurtleBot 4. ROS 2 handles video, detection, localization, planning, and robot control. The Flutter Linux dashboard starts those services and displays their live data through rosbridge.

## Repository layout

| Location | Role |
| --- | --- |
| [`surveillance_dashboard/`](surveillance_dashboard/) | Flutter dashboard and its Linux launch script |
| [`src/surveillance_sim/`](src/surveillance_sim/) | Gazebo world, camera bridge, automatic person visits, and robot reset |
| [`src/perception/`](src/perception/) | YOLO inference, activity labels, and camera-to-map coordinates |
| [`src/robot_nav/`](src/robot_nav/) | Map server, AMCL localization, and TurtleBot navigation configuration |
| [`src/path_planning/`](src/path_planning/) | A* planner and collision-checked B-spline smoothing |
| [`src/control/`](src/control/) | MPC path follower and lidar-based velocity guard |
| [`docs/`](docs/) | Project notes and design material |

## Set up a Linux development machine

Use a Linux desktop session with a working graphics stack. The project uses ROS 2 Lyrical at `/opt/ros/lyrical`, Gazebo Jetty, and the system Python interpreter that ROS was built against. The tested dashboard toolchain is Flutter 3.50 with Dart 3.14. Run `flutter doctor -v` and confirm that `flutter devices` lists Linux. [Flutter Linux setup](https://docs.flutter.dev/platform-integration/linux/setup)

On Ubuntu with ROS Lyrical and its package sources configured, install the workspace setup tools and rosbridge:

```bash
sudo apt install python3-venv python3-rosdep ros-lyrical-rosbridge-server
```

Install the ROS dependencies from the workspace manifests. If this is the machine's first use of rosdep, run `sudo rosdep init` once before updating. Run the following from the repository root:

```bash
source /opt/ros/lyrical/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro lyrical -y
```

The main runtime dependencies include `ros_gz_sim`, `ros_gz_bridge`, `ros_gz_image`, `compressed_image_transport`, `cv_bridge`, the TurtleBot 4 simulator and description, and the Nav2 map server, AMCL, and lifecycle manager. If rosdep cannot resolve a key, install the corresponding Lyrical package and verify it with `ros2 pkg prefix`.

### Build the ROS workspace

Run this once from the repository root:

```bash
./setup.sh
```

Setup creates a project virtual environment with access to the system ROS Python packages, installs the Python requirements, generates the world and map assets, and builds a symlink install. Keep the computer online for the initial Python and Flutter dependency downloads and for Gazebo Fuel's person meshes on the first simulation launch.

The detector expects `models/yolov8n.pt` at the workspace root. For an offline run, place a compatible YOLOv8n weights file there in advance. To load it using Ultralytics during setup while online, run:

```bash
source env.sh
mkdir -p models
python -c 'from ultralytics import YOLO; YOLO("models/yolov8n.pt")'
```

## Run the dashboard

From the repository root:

```bash
./surveillance_dashboard/run_dashboard.sh
```

The script locates the parent ROS workspace and runs Flutter on Linux. The dashboard starts rosbridge and the simulation, then connects to rosbridge at `ws://127.0.0.1:9090`. In **Launcher**, inspect each service's console when startup is slow. Use **Stop my processes** before closing the dashboard. Services started in a terminal can be stopped with Ctrl+C in that terminal.

To point a standalone dashboard at a different ROS workspace, use the **ROS workspace** edit button in **Launcher** or set `SURVEILLANCE_ROS_WORKSPACE` to the absolute directory containing `env.sh` before running the script.

### Run the ROS processes directly

Use a Bash shell for the ROS commands. From the repository root:

```bash
source env.sh
ros2 launch surveillance_sim sim_launch.py gui:=false
```

The headless mode still renders the surveillance camera. Omit `gui:=false` to open the Gazebo window. To connect the Flutter dashboard to a manually started simulation, start rosbridge in a second terminal after sourcing `env.sh`:

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1
```

## How the system works

1. **Video, detection, and fusion.** One YOLO model processes the three fixed arena cameras and the TurtleBot front camera. The fixed-camera calibration and the robot camera’s intrinsics and stamped TF pose project the feet of each detected person onto the same map. A constant-velocity Kalman filter weights each position by its uncertainty and rejects inconsistent observations. It publishes one person track on `/person_map` and a matching activity label on `/person_activity`. The YOLO page displays one annotated view from `/yolo/annotated/compressed` and shows which cameras contributed recently on `/person_track/cameras`. The tracker can update from a single valid view when the other cameras are occluded.
2. **Localization and planning.** Nav2 publishes the occupancy grid on `/map` and AMCL estimates the robot's pose. A* plans around obstacles and publishes `/planned_path`. The smoother publishes `/smoothed_path` after checking that the spline clears obstacles. The MPC follower requests velocity and the velocity guard checks lidar, map clearance, and recent measurements before publishing `/cmd_vel`.
3. **Automatic visits.** The person starts at map position **(6.8, 4.7) m**. The robot follows a route to a point about 1.5 m south of the person. When the controller confirms arrival, Gazebo moves the person to **(9.2, 4.7) m** and the person stands there. The robot waits for the stop, approaches again, then returns to its starting point at **(0, 0) m**. The Map page displays the person's location and the robot's approach goal separately.
4. **Dashboard controls.** The Map page shows planned and smoothed paths, estimated robot location, and measured speed. Enter a speed limit and apply it to change the controller setting. A speed of zero pauses driving. The simulator drive tops out at 0.50 m/s. With 0.50 m/s selected, the controller targets about 0.48 m/s on clear straight sections and slows for turns, obstacles, and arrival. **Set navigation goal** switches to manual navigation. **Reset robot** clears the route and returns the robot to its original pose for manual testing. **Reset simulation** restarts the simulation started by the dashboard, restores both starting poses, and starts the automatic sequence again.

The **Camera** page offers four views:

| View | ROS topic |
| --- | --- |
| **Overhead camera** | `/dashboard_camera/image/compressed` |
| **Robot camera** | `/rgbd_camera/image/compressed` |
| **Southwest shed** | `/cam_shed_sw/image/compressed` |
| **Southeast building** | `/cam_building_se/image/compressed` |

The robot camera starts after the TurtleBot spawns. The dashboard displays one view at a time. Camera fusion continues processing the configured feeds as you switch views.

### Move the person from the map

1. Open **Map** and select **Move person** once the robot has localized.
2. Click a free location. The robot stops while the person walks there along the occupancy map. If the route has insufficient clearance, choose another point.
3. Once Gazebo confirms the person is standing at that location, the robot follows the planned and smoothed path to a nearby approach point. The person stays there until moved again. The Map uses the Gazebo position during this operation, including outside the overhead camera's field of view.
4. Select **Reset simulation** to restore the starting scene. If you launched the simulation in its own terminal, stop and relaunch it there.

The stop coordinates are set by `ACTOR_STAND_XY` and `ACTOR_SECOND_XY` in [the world generator](src/surveillance_sim/scripts/generate_world.py). They are Gazebo world coordinates. After editing them, regenerate the assets and restart the simulation. Keep the lane south of each stop clear for the robot's approach.

## Troubleshooting

| Symptom | Check and fix |
| --- | --- |
| Map shows a different arena or localization stops after a map or clock change | Restart the simulation and rosbridge after sourcing this workspace’s `env.sh` in both terminals. The workspace uses ROS domain 47 with localhost discovery. To select a different domain, set `SENTINEL_ROS_DOMAIN_ID` before starting the dashboard or sourcing `env.sh` in either terminal. |
| Dashboard says **ROSBRIDGE PORT IN USE** | Use `ss -ltnp 'sport = :9090'` to identify the bridge on port 9090. Stop the old project bridge in its terminal, then click **Start all / detect existing**. |
| Dashboard says **Reconnecting** with rosbridge running | Open **Launcher → ROSBridge WebSocket** and check for a startup error. Run `ss -ltnp 'sport = :9090'` to see who owns port 9090. The dashboard retries after rosbridge comes online. Stop a leftover project instance before starting a fresh one. |
| **Waiting for the map publisher** or the robot stays unlocalized | Check the Simulation log for `map_server` and `amcl` errors. After sourcing `env.sh`, run `ros2 topic echo /map --once --qos-durability transient_local` and `ros2 topic echo /amcl_pose --once`. Give the TurtleBot time to spawn and begin sending lidar and odometry. |
| **Localization at the spawn timed out** after clicking Reset | Wait for fresh lidar and odometry, then check `ros2 run tf2_ros tf2_echo map base_link`. Retry Reset when the transform is available. If AMCL is still missing, restart the simulation and check its localization logs. |
| Raw camera works but YOLO stays on **Waiting for YOLO** | Check the Simulation log for imports, weights, or rendering errors. Run `ros2 topic info /yolo/annotated/compressed -v` to check the detection output and `ros2 topic echo /person_track/cameras --once` to check recent contributors. Robot detections need camera intrinsics and the camera-to-map transform at capture time. |
| `ModuleNotFoundError` for `ultralytics` or `scipy` despite installing it | Check the first line of `install/perception/lib/perception/yolo_surveillance` and `install/path_planning/lib/path_planning/planner_node`. They should point into the current project's `.venv`. Rebuild with the virtual environment's colcon as described below. |
| The Gazebo window closes or Qt reports an `xcb` error | Try the direct headless launch with `gui:=false`. If video and ROS topics still work, check the graphics session and the Gazebo GUI log. If the server also exits, check the first Gazebo error, then source `env.sh` and run `gz sim --version` to verify the Gazebo installation. |
| Person is missing from an otherwise working camera feed | Check the Gazebo log for Fuel mesh download errors. Run once with working internet access so Gazebo can cache the walking and standing meshes. |
| Person appears to stay still after the robot slows down | Check `ros2 topic echo /surveillance_cycle/state --qos-durability transient_local` and `ros2 topic echo /mpc_path_follower/state --qos-durability transient_local`. The person moves when the first automatic arrival is confirmed. The approach goal now sits on the clear side of the person to avoid stopping short at the lidar guard. A manually selected goal takes over the automatic sequence. |
| Flutter reports C++ headers or a Linux toolchain error | Run `flutter doctor -v`. Install the required Linux desktop development packages. The run script selects GCC 15 on the configured Ubuntu host when it is present and `CXXFLAGS` is unset. |
| ROS reports Fast DDS shared-memory lock errors and live topics are missing | First stop any orphaned project processes and retry. For a local Fast DDS run, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ./surveillance_dashboard/run_dashboard.sh` uses UDP. Apply the same setting to both terminals if you start rosbridge and the simulation manually. |

Useful topic checks after sourcing `env.sh`:

```bash
ros2 topic hz /dashboard_camera/image/compressed
ros2 topic echo /person_activity --once
ros2 topic echo /person_map --once
ros2 topic echo /person_track/cameras --once
ros2 topic info /planned_path
ros2 topic info /smoothed_path
```

## Rebuild after changes

With a Bash shell at the repository root, source the project environment and use the virtual environment's colcon. Limit package discovery to the ROS source directory.

```bash
source env.sh
./.venv/bin/colcon build --base-paths src --symlink-install
```

Restart the services after Python or launch file edits. Rebuild after adding packages, changing package installation rules, or updating generated assets on a regular install. To regenerate the Gazebo world, camera calibration, and navigation map after editing the generator, run:

```bash
source env.sh
python src/surveillance_sim/scripts/generate_world.py
./.venv/bin/colcon build --base-paths src --symlink-install
```

If a previous build used the wrong Python, stop the project, move the old `build/` and `install/` directories aside, and rebuild in a fresh Bash shell with `/opt/ros/lyrical/setup.bash` and `.venv/bin/activate` sourced. If the colcon executable is missing from `.venv/bin`, install it there with `python -m pip install --ignore-installed colcon-common-extensions` while the environment is active. Build a fresh virtual environment and ROS install after moving the checkout to a different path, since the generated launchers contain absolute interpreter paths.

## Run tests

From the repository root:

```bash
source env.sh
python -m pytest -q src/perception/test/test_camera_fusion.py src/surveillance_sim/test/test_navigation_map.py src/control/test/test_mpc_speed.py src/control/test/test_velocity_guard.py src/path_planning/test/test_pipeline.py
```

In the dashboard directory:

```bash
flutter pub get
flutter test
```
