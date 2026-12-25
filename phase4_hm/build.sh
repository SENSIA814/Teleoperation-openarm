#!/bin/bash
# Build the HM overlay only. The sources remain in the original workspace.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
ws="$here/../Teleop/VR_to_Openarm/ros2_ws"
source /opt/ros/humble/setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1

# Keep CMake/colcon paths free of spaces and retain the cache between runs.
exec 9>"$here/.build.lock"
flock 9
if [[ ! -d "$here/.build" ]]; then
    dir=$(mktemp -d /tmp/openarm-hm.XXXXXXXX)
    ln -sfnT "$dir" "$here/.build"
fi
cd -P "$here/.build"
echo "HM build: $PWD"
mkdir -p src
for pkg in openarm_can openarm_description pick_ik openarm_ros2; do
    ln -sfnT "$ws/src/$pkg" "src/$pkg"
done
ln -sfnT "$ws/colcon.meta" colcon.meta

# Keep the extracted CLI11 development files if the phase-1 /tmp tree expires.
if [[ -n ${CLI11_DIR:-} ]]; then
    export CMAKE_PREFIX_PATH="$CLI11_DIR:${CMAKE_PREFIX_PATH:-}"
elif [[ ! -f /usr/share/cmake/CLI11/CLI11Config.cmake ]]; then
    if [[ ! -f "$here/.cli11/share/cmake/CLI11/CLI11Config.cmake" ]]; then
        for prefix in /tmp/openarm_phase1.*/deps/usr; do
            if [[ -O "${prefix%/deps/usr}" && -f "$prefix/share/cmake/CLI11/CLI11Config.cmake" ]]; then
                mkdir -p "$here/.cli11"
                cp -a "$prefix/." "$here/.cli11/"
                break
            fi
        done
    fi
    if [[ -d "$here/.cli11" ]]; then
        ln -sfnT "$here/.cli11" cli11
        export CMAKE_PREFIX_PATH="$PWD/cli11:${CMAKE_PREFIX_PATH:-}"
    fi
fi

# On Linux, use pidfds to detect child completion even when the sandbox
# blocks asyncio's cross-thread socket wakeups. No changes to system Python.
run_colcon() {
    /usr/bin/python3 -c '
import asyncio, os, sys
from colcon_core.command import main
if hasattr(asyncio, "PidfdChildWatcher") and hasattr(os, "pidfd_open"):
    try:
        os.close(os.pidfd_open(os.getpid()))
    except OSError:
        pass
    else:
        asyncio.set_child_watcher(asyncio.PidfdChildWatcher())
sys.argv[0] = "colcon"
sys.exit(main())
' "$@"
}
export MAKEFLAGS="${MAKEFLAGS:--j8}"
run_colcon build --merge-install --parallel-workers 3 --base-paths src \
    --packages-select openarm_can openarm_hardware openarm_description \
        openarm_bimanual_moveit_config openarm_bringup pick_ik \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
        '-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG'

# Copy a complete relocatable install, independent of the temporary build tree.
mkdir -p "$here/install"
rsync -a install/ "$here/install/"
echo "HM install: $here/install"
