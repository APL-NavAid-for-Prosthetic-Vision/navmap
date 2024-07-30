#!/bin/bash

# ARGUMENTS
directory=$1
# TODO: add arguments from launch scripts


# Launch T265
echo "Launching Realsense T265"
xterm -iconic -e roslaunch navmap_sensors rs_t265_base.launch --wait &
echo "Waiting for first Realsense T265 topic to be published..."
xterm -iconic -e rostopic echo -n 1 /t265/odom/sample/header &
T265=$!
wait $T265
printf "First Realsense T265 topic is published!\n\n"

# Launch D455
echo "Launching Realsense D455"
xterm -iconic -e roslaunch navmap_sensors rs_d455_base.launch --wait &
echo "Waiting for first Realsense D455 topic to be published..."
xterm -iconic -e rostopic echo -n 1 /d400/color/image_raw/header &
D455=$!
wait $D455
printf "First Realsense D455 topic is published!\n\n"


# Kill all xterm
xterm -iconic -e python $directory/kill_xterm.py --wait &
#
# NOTE: -iconic option doesn't work for minimizing the window; also tried other options
#       below, none of which provide the desired effect of minimizing the python window.
#       This is an obstacle, since the python window comes up after a long wait and may
#       occlude the argus node output window used to interface with the Argus.
#
#(xterm -iconic -e python $directory/kill_xterm.py --wait &); xdotool windowminimize $(xdotool search --sync --class xterm |head -1)
#(xterm -iconic -e python $directory/kill_xterm.py --wait &); for id in $(xdotool search --sync --class xterm | head -10); do xdotool windowminimize $id; done
#pkill xterm