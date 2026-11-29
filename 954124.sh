###gmapping with abot###
gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch abot_bringup robot_with_imu.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch robot_slam navigation.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch track_tag usb_cam_with_calibration.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch track_tag ar_track_camera.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch abot_vlm vlm_node.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/shoot_zhou_ws/devel/setup.bash; rosrun ocr_detect ocr_detect.py; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch robot_slam multi_goal.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch robot_slam view_nav.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/shoot_zhou_ws/devel/setup.bash; rosrun TTS_audio TTS.py; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch robot_voice iat_publish.launch; exec bash"' \
--tab -e 'bash -c "sleep 5; source ~/shoot_zhou_ws/devel/setup.bash; rosrun robot_slam voice_filter.py; exec bash"' \

