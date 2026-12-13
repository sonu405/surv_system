#!/usr/bin/env bash
# Usage: source env.sh [IMPORTANT -- simple ./env.sh wouldn't work]
_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/lyrical/setup.bash

if [ ! -f "$_DIR/.venv/bin/activate" ]; then
    echo "env.sh: no .venv found. Run ./setup.sh first." >&2
    return 1
fi
source "$_DIR/.venv/bin/activate"
hash -r

# Building with the system colcon bakes the wrong Python into the nodes
if [ "$(command -v colcon)" != "$_DIR/.venv/bin/colcon" ]; then
    echo "env.sh: WARNING: colcon is not the venv's. Run: pip install --ignore-installed colcon-common-extensions" >&2
fi

# Only exists after a colcon build
[ -f "$_DIR/install/setup.bash" ] && source "$_DIR/install/setup.bash"

# Optional project-local Nav2 packages, installed when system sudo is unavailable.
_NAV_PREFIX="$_DIR/.ros-deps/root/opt/ros/lyrical"
if [ -d "$_NAV_PREFIX/share/ament_index" ]; then
    export AMENT_PREFIX_PATH="$_NAV_PREFIX:${AMENT_PREFIX_PATH:-}"
    export CMAKE_PREFIX_PATH="$_NAV_PREFIX:${CMAKE_PREFIX_PATH:-}"
    export LD_LIBRARY_PATH="$_NAV_PREFIX/lib:$_DIR/.ros-deps/root/usr/lib:$_DIR/.ros-deps/root/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
    export PYTHONPATH="$_NAV_PREFIX/lib/python3.14/site-packages:${PYTHONPATH:-}"
    export PATH="$_NAV_PREFIX/bin:$PATH"
fi
unset _NAV_PREFIX

# Isolate the arena map, simulation clock and TF from other ROS projects.
export ROS_DOMAIN_ID="${SENTINEL_ROS_DOMAIN_ID:-47}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
