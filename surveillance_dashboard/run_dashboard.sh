#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
# The bundled dashboard sits one directory below the ROS workspace.
if [[ -z "${SURVEILLANCE_ROS_WORKSPACE:-}" && -f ../env.sh && -d ../src/surveillance_sim ]]; then
    export SURVEILLANCE_ROS_WORKSPACE="$(cd .. && pwd -P)"
fi

# Keep the GCC 15 workaround on hosts that have that toolchain installed.
if [[ -z "${CXXFLAGS:-}" && -d /usr/lib/gcc/x86_64-linux-gnu/15 ]]; then
    export CXXFLAGS="--gcc-install-dir=/usr/lib/gcc/x86_64-linux-gnu/15"
fi
exec flutter run -d linux "$@"
