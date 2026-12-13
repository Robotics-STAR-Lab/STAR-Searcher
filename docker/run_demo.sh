#!/bin/bash
# Headless Star-Searcher demo: Xvfb (for the Gazebo camera / GPU-lidar sensors),
# Gazebo server + UAV + search planner, then demo_monitor.py triggers the search
# and prints "[demo] RESULT: PASS|FAIL".
set -e
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash

export DISPLAY="${DISPLAY:-:99}"
if ! xdpyinfo >/dev/null 2>&1; then
    Xvfb "$DISPLAY" -screen 0 1280x1024x24 +extension GLX >/dev/null 2>&1 &
    sleep 2
fi
LOG_DIR="${DEMO_OUTPUT_DIR:-$(mktemp -d)}"
mkdir -p "$LOG_DIR"
export DEMO_OUTPUT_DIR="$LOG_DIR"

# With an NVIDIA GPU (docker run --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)
# VirtualGL routes Gazebo's GLX rendering to the GPU through EGL; otherwise
# Mesa llvmpipe renders on the CPU (too slow for the 30 Hz lidar / camera).
LAUNCHER=()
if [ -e /usr/lib/x86_64-linux-gnu/libEGL_nvidia.so.0 ] && [ -x /opt/VirtualGL/bin/vglrun ]; then
    export VGL_DISPLAY=egl
    LAUNCHER=(/opt/VirtualGL/bin/vglrun)
    echo "[demo] rendering on the NVIDIA GPU via VirtualGL/EGL"
else
    echo "[demo] no NVIDIA EGL driver found: rendering with Mesa on the CPU"
fi

"${LAUNCHER[@]}" roslaunch /catkin_ws/docker/demo.launch world:="${DEMO_WORLD:-MAP1}" \
    > "$LOG_DIR/roslaunch.log" 2>&1 &
LAUNCH_PID=$!

set +e
python3 /catkin_ws/docker/demo_monitor.py
STATUS=$?
grep -E "Next view|Total time|\[FSM\]" "$LOG_DIR/roslaunch.log" | tail -n 5
kill -INT "$LAUNCH_PID" 2>/dev/null
wait "$LAUNCH_PID" 2>/dev/null
exit "$STATUS"
