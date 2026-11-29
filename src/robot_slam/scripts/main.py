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
from sensor_msgs.msg import Imu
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
        rospy.loginfo("导航节点已初始化，输入1唤醒语音识别")

    def _wait_imu_ready(self, timeout=30.0, stable_time=3.0):
        rospy.loginfo("正在等待 IMU 数据就绪...")
        try:
            imu_msg = rospy.wait_for_message('/imu/data', Imu, timeout=timeout)
            cov0 = imu_msg.orientation_covariance[0]
            rospy.loginfo("IMU 首条数据已到达, 协方差[0]=%.6f", cov0)
            if cov0 < 0.01:
                rospy.sleep(stable_time)
            else:
                rospy.sleep(stable_time + 2.0)
            rospy.loginfo("IMU 就绪检查通过！")
            return True
        except rospy.ROSException:
            rospy.logwarn("IMU 数据超时, 无IMU保障继续比赛")
            return False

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
        rospy.loginfo("收到过滤后语音: %s", text)
        if text == "开始":
            rospy.loginfo("检测到开始信号")
            self.start_flag = True

    def play_audio(self, audio_path):
        rospy.loginfo("开始播放音频: %s", audio_path)
        try:
            os.system('mplayer -ao alsa -nolirc -really-quiet %s > /dev/null 2>&1' % audio_path)
            rospy.loginfo("音频播放完成: %s", audio_path)
        except Exception as e:
            rospy.logerr("音频播放失败: %s，路径: %s", str(e), audio_path)

    def tts_client(self, text):
        rospy.wait_for_service('tts_service')
        try:
            rospy.loginfo("开始TTS合成与播放: %s", text)
            request = StringServiceRequest(text)
            response = self.tts_service(request)
            rospy.loginfo("TTS播放完成，响应: %s", response.result)
        except rospy.ServiceException as e:
            rospy.logerr("TTS Client call failed: %s", str(e))

    def llm_client(self, query):
        rospy.wait_for_service('llm_query')
        try:            
            response = self.llm_query(query)
            return response.result
        except rospy.ServiceException as e:
            rospy.logerr("LLM Service call failed: %s", e)

    def call_ocr_detection_service(self):
        rospy.loginfo("等待服务 /ocr_detection 可用...")
        rospy.wait_for_service('/ocr_detection')
        try:
            request = TriggerRequest()
            response = self.ocr_detection_service(request)
            rospy.loginfo("OCR识别结果: %s", response.message)
            if not response.message:
                rospy.logwarn("OCR识别结果为空")
                return ""
            return response.message    
        except rospy.ServiceException as e:
            rospy.logerr("OCR服务调用失败: %s", e)
            return ""

    def set_pose(self, x=None, y=None, yaw=None):
        if x is None:
            x = rospy.get_param('~initial_pose_x', 0.0)
        if y is None:
            y = rospy.get_param('~initial_pose_y', 0.0)
        if yaw is None:
            yaw = rospy.get_param('~initial_pose_yaw', 0.0)
        init_cov = rospy.get_param('~initial_pose_cov', 0.01)

        pose = PoseWithCovarianceStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        q = transformations.quaternion_from_euler(0.0, 0.0, yaw / 180.0 * pi)
        pose.pose.pose.orientation.x = q[0]
        pose.pose.pose.orientation.y = q[1]
        pose.pose.pose.orientation.z = q[2]
        pose.pose.pose.orientation.w = q[3]
        pose.pose.covariance = [
            init_cov, 0, 0, 0, 0, 0,
            0, init_cov, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0,
            0, 0, 0, init_cov, 0, 0,
            0, 0, 0, 0, init_cov, 0,
            0, 0, 0, 0, 0, init_cov
        ]
        rospy.loginfo("设置AMCL初始位姿: x=%.2f y=%.2f yaw=%.1f°", x, y, yaw)
        for _ in range(3):
            self.set_pose_pub.publish(pose)
            rospy.sleep(0.1)
        rospy.sleep(0.5)

    def _done_cb(self, status, result):
        rospy.loginfo("导航完成! status:%d result:%s", status, result)
        self.arrive_pub.publish("arrived to target point")

    def _active_cb(self):
        rospy.loginfo("[Navi] 导航已激活")

    def _feedback_cb(self, feedback):
        pass

    def goto(self, p):
        rospy.loginfo("[Navi] 前往目标点: %s", p)
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = p[0]
        goal.target_pose.pose.position.y = p[1]
        q = transformations.quaternion_from_euler(0.0, 0.0, p[2] / 180.0 * pi)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        self.move_base.send_goal(goal, self._done_cb, self._active_cb, self._feedback_cb)
        result = self.move_base.wait_for_result(rospy.Duration(60))
        if not result:
            self.move_base.cancel_goal()
            rospy.loginfo("目标点导航超时")
            return False
        else:
            state = self.move_base.get_state()
            if state == GoalStatus.SUCCEEDED:
                rospy.loginfo("成功到达目标点: %s", p)
                return True
            else:
                rospy.loginfo("导航未成功到达目标点: %s", p)
                return False

    def cancel(self):
        self.move_base.cancel_all_goals()
        return True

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
        rospy.logerr("目标点参数长度不匹配！X:%d, Y:%d, Yaw:%d", len(x_list), len(y_list), len(yaw_list))
        sys.exit(1)
    
    try:
        goals = [
            [float(x), float(y), float(yaw)] 
            for x, y, yaw in zip(x_list, y_list, yaw_list)
        ]
    except ValueError as e:
        rospy.logerr("参数转换浮点数失败：%s", str(e))
        sys.exit(1)

    print('请输入1开始比赛...')
    r = rospy.Rate(1)
    navi = navigation_demo()

    navi._wait_imu_ready(timeout=30.0, stable_time=3.0)
    navi.set_pose()

    while not rospy.is_shutdown():
        user_input = raw_input("请输入1开始比赛: ")
        if user_input == '1':
            rospy.loginfo("输入1，开始唤醒语音识别...")
            break

    navi.publish_audio()
    
    rospy.loginfo("等待语音识别结果 (最多等待20秒)...")
    wait_timeout = 20.0
    start_time = rospy.Time.now()
    
    while not rospy.is_shutdown():
        if navi.start_flag:
            rospy.loginfo("语音唤醒成功，开始执行任务！")
            navi.tts_client("比赛开始")
            break
        if (rospy.Time.now() - start_time).to_sec() > wait_timeout:
            rospy.logwarn("语音识别超时，直接开始执行任务！")
            navi.tts_client("比赛开始")
            break
        r.sleep()
    
    math_points = [9, 10, 11, 12]
    llm_answers = []
    
    for point in math_points:
        rospy.loginfo("前往点位%d获取数学题...", point)
        if not navi.goto(goals[point]):
            rospy.logwarn("点位%d导航失败，尝试重试", point)
            navi.goto(goals[point])
        
        rospy.sleep(1)
        
        rospy.set_param('/ocr_det', 1)
        rospy.sleep(1)
        ocr_result = navi.call_ocr_detection_service()
        rospy.loginfo("点位%d OCR结果: %s", point, ocr_result)
        
        if ocr_result:
            llm_result = navi.llm_client(ocr_result)
            rospy.loginfo("点位%d LLM答案: %s", point, llm_result)
            
            try:
                llm_int = int(llm_result)
                if llm_int in llm_to_point_mapping:
                    target_point = llm_to_point_mapping[llm_int]
                    navi.tts_client("获取线索{}号".format(llm_int))
                    llm_answers.append(llm_result)
                else:
                    rospy.logwarn("LLM答案 %d 不在映射表中", llm_int)
                    navi.tts_client("线索识别失败")
            except ValueError:
                rospy.logwarn("LLM结果转换失败")
                navi.tts_client("线索识别失败")
    
    rospy.loginfo("所有数学题答案: %s", llm_answers)
    
    for i, answer in enumerate(llm_answers):
        try:
            llm_result = int(answer)
            if llm_result in llm_to_point_mapping:
                target_point = llm_to_point_mapping[llm_result]
                rospy.loginfo("第%d个答案 %d 映射到点位 %d", i+1, llm_result, target_point)
                
                rospy.loginfo("前往目标点位：%d", target_point)
                if not navi.goto(goals[target_point]):
                    rospy.logwarn("目标点位导航失败，尝试重试")
                    navi.goto(goals[target_point])
                
                rospy.loginfo("已到达目标点位：%d", target_point)
                navi.tts_client("到达任务点{}号".format(target_point))
                rospy.sleep(2)
            else:
                rospy.logwarn("LLM答案 %d 不在映射表中，跳过", llm_result)
        except ValueError:
            rospy.logwarn("LLM结果转换失败，跳过")
    
    rospy.loginfo("所有任务点已完成，前往终点...")
    navi.tts_client("前往终点")
    
    if not navi.goto(goals[13]):
        rospy.logwarn("终点导航失败，尝试重试")
        navi.goto(goals[13])
    
    rospy.loginfo("已到达终点")
    navi.tts_client("到达终点，比赛结束")
    navi.play_audio(music_end_path)

    while not rospy.is_shutdown():
        r.sleep()
