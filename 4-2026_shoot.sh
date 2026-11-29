###语音启动总开关: true=起语音识别并等"开始"/"比赛开始"；false=不等语音直接开始###
export VOICE_START=true

###gmapping with abot###
gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch abot_bringup robot_with_imu.launch; exec bash"' \
--tab -e 'bash -c "sleep 6; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch abot_bringup shoot.launch; exec bash"' \
--tab -e 'bash -c "sleep 5; source ~/shoot_zhou_ws/devel/setup.bash; rosrun TTS_audio TTS.py; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch robot_slam navigation_shoot.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch track_tag usb_cam_with_calibration.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/shoot_zhou_ws/devel/setup.bash; export LIBGL_ALWAYS_SOFTWARE=1; roslaunch track_tag ar_track_camera.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch robot_slam voice_start.launch voice_start:=$VOICE_START; exec bash"' \
--tab -e 'bash -c "sleep 10; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch robot_slam clue_shoot_2026.launch voice_start:=$VOICE_START; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/shoot_zhou_ws/devel/setup.bash; roslaunch find_object_2d find_object_2d_shoot.launch; exec bash"' \


