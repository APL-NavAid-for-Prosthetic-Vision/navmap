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