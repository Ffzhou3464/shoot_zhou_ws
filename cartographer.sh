#!/bin/bash
### cartographer with abot ###
WS="$HOME/shoot_zhou_ws"

gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; source '"$WS"'/devel/setup.bash; roslaunch abot_bringup robot_with_imu.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source '"$WS"'/devel/setup.bash; roslaunch abot_slam cartographer.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source '"$WS"'/devel/setup.bash; roslaunch abot_slam view_cartographer.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source '"$WS"'/devel/setup.bash; rosrun teleop_twist_keyboard teleop_twist_keyboard.py; exec bash"'
