#!/usr/bin/env python2
# -*- coding: utf-8 -*-
'''
Copyright (c) [Zachary]
本代码受版权法保护，未经授权禁止任何形式的复制、分发、修改等使用行为。
Author:Zachary
'''
import rospy
import actionlib
from actionlib_msgs.msg import *
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from tf_conversions import transformations
from math import pi
from std_msgs.msg import String
import sys
import os
from std_srvs.srv import Trigger, TriggerRequest
from abot_vlm.srv import LLMQuery
from TTS_audio.srv import StringService, StringServiceRequest

music_end_path = "/home/abot/shoot_zhou_ws/src/robot_slam/end_voice/1.mp3"

llm_to_point_mapping = {
    31: 0,
    32: 1,
    33: 2,
    40: 3,
    41: 4,
    42: 5,
    49: 6,
    50: 7,
    51: 8
}

class navigation_demo:
    def __init__(self):
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.arrive_pub = rospy.Publisher('/voiceWords', String, queue_size=10)
        self.wakeup_pub = rospy.Publisher('voiceWakeup', String, queue_size=10)
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.move_base.wait_for_server(rospy.Duration(60))
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1000)
        self.ocr_detection_service = rospy.ServiceProxy('/ocr_detection', Trigger)
        self.llm_query = rospy.ServiceProxy('llm_query', LLMQuery)
        self.tts_service = rospy.ServiceProxy('tts_service', StringService)
        self.voice_sub = rospy.Subscriber('/voice_filtered', String, self.voice_callback, queue_size=10)
        self.start_flag = False

        # 0~8固定统一朝向 角度(度) 自己改成赛场实际角度
        self.base_fixed_yaw_deg = 90
        # 标记：是否已经对齐过基准角度
        self.align_done = False

    def publish_audio(self):
        publish_count = 2
        while not rospy.is_shutdown() and publish_count > 0:
            self.wakeup_pub.publish("wakeup")
            rospy.loginfo("已发送语音识别唤醒指令...")
            publish_count -= 1
            rospy.Rate(1).sleep()

    def voice_callback(self, msg):
        if self.start_flag:
            return
        text = msg.data.strip()
        if text == "开始":
            rospy.loginfo("检测到开始信号")
            self.start_flag = True

    def play_audio(self, audio_path):
        try:
            os.system('mplayer -ao alsa -nolirc -really-quiet %s > /dev/null 2>&1' % audio_path)
        except:
            pass

    def tts_client(self, text):
        rospy.wait_for_service('tts_service')
        try:
            request = StringServiceRequest(text)
            self.tts_service(request)
        except:
            pass

    def llm_client(self, query):
        rospy.wait_for_service('llm_query')
        try:            
            return self.llm_query(query).result
        except:
            return ""

    def call_ocr_detection_service(self):
        rospy.wait_for_service('/ocr_detection')
        try:
            req = TriggerRequest()
            res = self.ocr_detection_service(req)
            return res.message
        except:
            return ""

    # 只开局对齐一次基准角度
    def align_base_yaw_once(self):
        if self.align_done:
            return
        rospy.loginfo("开局对齐基准朝向，之后0~8全程禁止转动车体")
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        # 角度转到固定值，位置随便
        q = transformations.quaternion_from_euler(0,0, self.base_fixed_yaw_deg * pi / 180.0)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        self.move_base.send_goal(goal)
        self.move_base.wait_for_result(rospy.Duration(20))
        self.align_done = True
        rospy.loginfo("基准角度对齐完成，0~8将只平移不转车身")

    # 核心函数：
    # is_fixed_mode=True 时：只走XY，完全不校验角度、不转车身
    def goto_point(self, idx, x, y, yaw_orig, is_fixed_mode=False):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y

        if is_fixed_mode:
            # 固定模式：强制保持开局基准角度，永远不转
            q = transformations.quaternion_from_euler(0,0, self.base_fixed_yaw_deg * pi / 180.0)
        else:
            # 普通模式：用原本角度，正常旋转
            q = transformations.quaternion_from_euler(0,0, yaw_orig * pi / 180.0)

        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]

        self.move_base.send_goal(goal)
        res = self.move_base.wait_for_result(rospy.Duration(60))
        state = self.move_base.get_state()
        if res and state == GoalStatus.SUCCEEDED:
            return True
        else:
            self.move_base.cancel_goal()
            return False

if __name__ == "__main__":
    rospy.init_node('navigation_demo', anonymous=True)

    goalListX = rospy.get_param('~goalListX', '2.0, 2.0')
    goalListY = rospy.get_param('~goalListY', '2.0, 4.0')
    goalListYaw = rospy.get_param('~goalListYaw', '0, 90.0')

    def parse_param(s):
        return [x.strip() for x in s.split(',') if x.strip()]
    
    x_list = parse_param(goalListX)
    y_list = parse_param(goalListY)
    yaw_list = parse_param(goalListYaw)
    
    if len(x_list) != len(y_list) or len(x_list) != len(yaw_list):
        rospy.logerr("目标点参数长度不匹配")
        sys.exit(1)
    
    goals = []
    for x,y,yaw in zip(x_list,y_list,yaw_list):
        goals.append([float(x),float(y),float(yaw)])

    r = rospy.Rate(1)
    navi = navigation_demo()
    
    while not rospy.is_shutdown():
        user_input = raw_input("请输入1开始比赛: ")
        if user_input == '1':
            break
    
    navi.publish_audio()

    # 等待开始
    wait_timeout = 20.0
    start_time = rospy.Time.now()
    while not rospy.is_shutdown():
        if navi.start_flag:
            navi.tts_client("比赛开始")
            break
        if (rospy.Time.now() - start_time).to_sec() > wait_timeout:
            navi.tts_client("比赛开始")
            break
        r.sleep()

    # ========== 关键：开局只转一次，之后0~8绝不转车体 ==========
    navi.align_base_yaw_once()

    math_points = [9,10,11,12]
    llm_answers = []

    # 9~12 正常导航，允许旋转
    for point in math_points:
        x,y,yaw = goals[point]
        rospy.loginfo("前往数学点位%d", point)
        if not navi.goto_point(point, x, y, yaw, is_fixed_mode=False):
            navi.goto_point(point, x, y, yaw, is_fixed_mode=False)
        rospy.sleep(1)
        rospy.set_param('/ocr_det', 1)
        rospy.sleep(1)
        ocr_res = navi.call_ocr_detection_service()
        if ocr_res:
            llm_res = navi.llm_client(ocr_res)
            try:
                llm_int = int(llm_res)
                if llm_int in llm_to_point_mapping:
                    llm_answers.append(llm_res)
            except:
                pass

    # 去0~8任务点：is_fixed_mode=True 【完全禁止转动车体，只平移】
    for ans in llm_answers:
        try:
            tid = int(ans)
            if tid not in llm_to_point_mapping:
                continue
            target_idx = llm_to_point_mapping[tid]
            x,y,yaw = goals[target_idx]
            rospy.loginfo("前往0~8任务点%d 纯平移不转体", target_idx)
            # 固定模式：锁死角度，车体绝不转动
            if not navi.goto_point(target_idx, x, y, yaw, is_fixed_mode=True):
                navi.goto_point(target_idx, x, y, yaw, is_fixed_mode=True)
            navi.tts_client("到达任务点{}号".format(target_idx))
            navi.play_audio(music_end_path)
            rospy.sleep(2)
        except:
            continue

    # 终点13 正常允许旋转
    navi.tts_client("前往终点")
    x,y,yaw = goals[13]
    navi.goto_point(13, x, y, yaw, is_fixed_mode=False)
    navi.play_audio(music_end_path)

    while not rospy.is_shutdown():
        r.sleep()
