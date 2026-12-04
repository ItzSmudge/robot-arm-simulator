#!/bin/bash
# runs INSIDE the container: ./run_scene.sh <scene>

SCENE=$1
OUT=/robot-arm-simulator/recordings
source /opt/ros/humble/setup.bash
source /robot-arm-simulator/install/setup.bash
export VIEWER_HIDE_UI=1 DISPLAY=:99 MUJOCO_GL=glfw LIBGL_ALWAYS_SOFTWARE=1
pgrep Xvfb >/dev/null || { Xvfb :99 -screen 0 1280x960x24 >/dev/null 2>&1 & sleep 2; }
ros2 launch extend_bringup sim.launch.py scene:=$SCENE > $OUT/$SCENE.launch.log 2>&1 &
LPID=$!
sleep 12
ffmpeg -y -loglevel error -f x11grab -framerate 30 -video_size 852x640 -i :99 \
  -c:v libx264 -preset veryfast -pix_fmt yuv420p $OUT/$SCENE.mp4 2> $OUT/$SCENE.ffmpeg.log &
FPID=$!
sleep 2
python3 $OUT/pick_place_driver.py $SCENE 2>&1 | tee $OUT/$SCENE.driver.log
sleep 2
kill -INT $FPID; wait $FPID 2>/dev/null
kill -INT $LPID; sleep 3; pkill -9 -f extend_sim/ 2>/dev/null; pkill -f sim_node 2>/dev/null
wait 2>/dev/null
exit 0
