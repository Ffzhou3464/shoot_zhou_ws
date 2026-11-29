#!/usr/bin/env python2
# -*- coding: utf-8 -*-
# 声明源码编码为UTF-8，支持中文注释和字符串
"""
机器人比赛主控节点 (修复版)
修复内容：
1. 修复输入1后原地转动问题：将状态切换逻辑移至导航到达之后，防止视觉伺服提前触发。
2. 修复代码语法错误（移除多余的引号）。
"""

# ====================== 依赖包导入 ======================
import rospy
import actionlib
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, Point
from sensor_msgs.msg import Imu
from ar_track_alvar_msgs.msg import AlvarMarkers
from std_msgs.msg import String, Int32
import tf
from tf_conversions import transformations
from math import pi, radians, degrees, hypot
from TTS_audio.srv import StringService

# ====================== 全局配置参数 ======================

# ===================== 主控类实现 ======================
class ShootingCompetition:
    """射击比赛主控制类"""
    
    def __init__(self):
        # 初始化状态变量
        self.current_stage = "WAIT_START"
        self.target_ids = {
            'rotating': None,
            'moving': None
        }
        self.navigation_in_progress = False
        self.stable_count = 0
        self.stable_count_moving = 0

        self.tf_listener = tf.TransformListener()
        
        # TTS语音相关变量
        self.tts_enabled = False
        self.tts_client = None
        
        # PID控制相关变量 (优化: 微分先行 + 条件积分抗饱和)
        self.pid_kp = 0.025
        self.pid_ki = 0.002
        self.pid_kd = 0.005
        self.pid_integral = 0.0
        self.pid_prev_error = 0.0
        self.pid_prev_measurement = 0.0
        self.pid_prev_time = None
        self.last_angular_z = 0.0
        self.smooth_factor = 0.7
        
        self._init_ros_components()
        self.cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("等待move_base导航服务启动...")
        self.move_base.wait_for_server(rospy.Duration(60))
        
        rospy.loginfo("等待TTS语音服务启动...")
        try:
            rospy.wait_for_service('tts_service', timeout=rospy.Duration(30))
            self.tts_client = rospy.ServiceProxy('tts_service', StringService)
            self.tts_enabled = True
            rospy.loginfo("TTS语音服务已连接")
        except Exception as e:
            rospy.logwarn("TTS语音服务连接失败: %s, 将跳过语音播报", str(e))

    def _init_ros_components(self):
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.wakeup_pub = rospy.Publisher('voiceWakeup', String, queue_size=10)
        self.shoot_pub = rospy.Publisher('/shoot', String, queue_size=10)
        
        rospy.Subscriber('target_id_rotating', Int32, self._rotating_id_callback)
        rospy.Subscriber('target_id_moving', Int32, self._moving_id_callback)
        # 修复了这里：去掉了 self 前面多余的单引号
        rospy.Subscriber('/object_position', Point, self._circular_target_handler)
        rospy.Subscriber('/ar_pose_marker', AlvarMarkers, self._ar_marker_handler)

    def publish_audio(self):
        """触发语音识别"""
        publish_count = 2 
        while not rospy.is_shutdown() and publish_count > 0:
            self.wakeup_pub.publish("wakeup")
            rospy.loginfo("已发送语音识别唤醒指令...")
            publish_count -= 1
            rospy.Rate(1).sleep()

    def _rotating_id_callback(self, msg):
        self.target_ids['rotating'] = msg.data
        rospy.loginfo("成功接收旋转靶目标ID: %d", msg.data)

    def _moving_id_callback(self, msg):
        self.target_ids['moving'] = msg.data
        rospy.loginfo("成功接收移动靶目标ID: %d", msg.data)
 
    def _fire_circular(self):
        self.shoot_pub.publish(String("fire"))
        rospy.loginfo("射击指令已发送")

    def _speak_target_id(self, target_type, target_id):
        if not self.tts_enabled:
            return
        try:
            if target_type == 'rotating':
                text = "旋转靶目标编号 {}".format(target_id)
            elif target_type == 'moving':
                text = "移动靶目标编号 {}".format(target_id)
            else:
                text = "目标编号 {}".format(target_id)
            rospy.loginfo("正在播报: %s", text)
            response = self.tts_client(text)
            rospy.loginfo("语音播报完成: %s", response.result)
        except rospy.ServiceException as e:
            rospy.logerr("TTS服务调用失败: %s", str(e))
        except Exception as e:
            rospy.logerr("语音播报异常: %s", str(e))

    def _pid_compute(self, error):
        """PID + 条件积分抗饱和 — 大偏差时衰减积分项防止饱和"""
        current_time = rospy.Time.now().to_sec()
        if self.pid_prev_time is None:
            self.pid_prev_time = current_time
            self.pid_prev_error = error
            self.pid_prev_measurement = 0.0
            return -self.pid_kp * error

        dt = current_time - self.pid_prev_time
        if dt <= 0:
            dt = 0.001

        # P: 比例项
        p_term = self.pid_kp * error

        # I: 条件积分抗饱和 — 小偏差积分，大偏差衰减
        if abs(error) < 50:
            self.pid_integral += error * dt
            self.pid_integral = max(min(self.pid_integral, 1.0), -1.0)
        else:
            self.pid_integral *= 0.95
        i_term = self.pid_ki * self.pid_integral

        # D: 微分项
        derivative = (error - self.pid_prev_error) / dt
        d_term = self.pid_kd * derivative

        output = -(p_term + i_term + d_term)

        self.pid_prev_error = error
        self.pid_prev_measurement = 0.0
        self.pid_prev_time = current_time
        return output

    def _pid_reset(self):
        self.pid_integral = 0.0
        self.pid_prev_error = 0.0
        self.pid_prev_measurement = 0.0
        self.pid_prev_time = None
        self.last_angular_z = 0.0

    def _circular_target_handler(self, data):
        if self.navigation_in_progress:
            return
        if not hasattr(self, 'current_stage') or self.current_stage != "CIRCULAR_STAGE":
            return

        x_offset = data.x - 320
        align_threshold = 50
        rospy.loginfo("订阅的AR位姿 X: %.3f", x_offset)

        if abs(x_offset) > align_threshold:
            self.stable_count = 0
            twist = Twist()
            twist.linear.x = 0
            twist.linear.y = 0
            target_angular_z = self._pid_compute(x_offset)
            target_angular_z = max(min(target_angular_z, 0.3), -0.3)
            twist.angular.z = (self.smooth_factor * target_angular_z +
                               (1 - self.smooth_factor) * self.last_angular_z)
            self.last_angular_z = twist.angular.z
            rospy.loginfo("误差: %.1f, 目标速度: %.3f, 平滑速度: %.3f",
                          x_offset, target_angular_z, twist.angular.z)
            self.cmd_vel_pub.publish(twist)
        else:
            self.stable_count += 1
            rospy.loginfo("目标对准中... 稳定计数: %d/1", self.stable_count)
            if self.stable_count >= 1:
                rospy.loginfo("目标已稳定对准！开始停止运动...")
                self._pid_reset()
                self.cmd_vel_pub.publish(Twist())
                stop_time = 0.2 + abs(self.last_angular_z) * 0.5
                rospy.loginfo("等待 %.2f 秒让机器人停稳...", stop_time)
                rospy.sleep(stop_time)
                self.cmd_vel_pub.publish(Twist())
                rospy.sleep(0.1)
                rospy.loginfo("机器人已停稳，开始射击！")
                self._fire_circular()
                self.stable_count = 0
                self.current_stage = "ROTATING_STAGE"

    def _ar_marker_handler(self, data):
         if not hasattr(self, 'current_stage'):
             return
         if self.current_stage == "ROTATING_STAGE":
             self._process_rotating_target(data.markers)
         elif self.current_stage == "MOVING_STAGE":
             self._process_moving_target(data.markers)

    def lookup_robot_pose(self):
        try:
            self.tf_listener.waitForTransform(
                'map', 'base_footprint', rospy.Time(0), rospy.Duration(0.5))
            trans, rot = self.tf_listener.lookupTransform(
                'map', 'base_footprint', rospy.Time(0))
            _, _, yaw = tf.transformations.euler_from_quaternion(rot)
            return trans[0], trans[1], yaw
        except (tf.Exception, tf.ConnectivityException, tf.LookupException, tf.ExtrapolationException):
            return None

    def _translate_to(self, target_x, target_y, timeout=10.0):
        K_LIN = 0.5
        MAX_LIN_V = 0.2
        MOVE_TOLERANCE = 0.02

        rate = rospy.Rate(20)
        deadline = rospy.Time.now() + rospy.Duration(timeout)

        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                rate.sleep()
                continue
            rx, ry, _ = pose

            ex = target_x - rx
            ey = target_y - ry
            dist = hypot(ex, ey)

            if dist < MOVE_TOLERANCE:
                self.cmd_vel_pub.publish(Twist())
                rospy.loginfo("  到达! 偏差 %.3fm", dist)
                return True

            if rospy.Time.now() > deadline:
                self.cmd_vel_pub.publish(Twist())
                rospy.logwarn("平移超时, 剩余 %.3fm", dist)
                return False

            cmd = Twist()
            cmd.linear.x = max(-MAX_LIN_V, min(MAX_LIN_V, ex * K_LIN))
            cmd.linear.y = max(-MAX_LIN_V, min(MAX_LIN_V, ey * K_LIN))
            self.cmd_vel_pub.publish(cmd)
            rate.sleep()

        return False

    def _process_rotating_target(self, markers):
        if self.navigation_in_progress:
            return
        target_id = self.target_ids['rotating']
        if target_id is None:
            return

        target_found = False
        for marker in markers:
            if marker.id == target_id:
                target_found = True
                x_pos = marker.pose.pose.position.x
                y_pos = marker.pose.pose.position.y
                rospy.loginfo("  X: %.3f, Y: %.3f", x_pos, y_pos)

                if -0.15 < x_pos < 0.15 and -0.26 < y_pos < -0.23:
                    self.stable_count += 1
                    if self.stable_count >= 1:
                        twist = Twist()
                        twist.linear.x = 0
                        twist.angular.y = 0
                        twist.angular.z = 0
                        self.cmd_vel_pub.publish(twist)
                        self._fire_circular()
                        rospy.loginfo("旋转靶射击完成，进入移动靶阶段")
                        self.current_stage = "MOVING_STAGE"
                        self.stable_count = 0
                        rospy.sleep(0.1)
                else:
                    self.stable_count = 0
                break
        if not target_found:
            self.stable_count = 0

             
    def _process_moving_target(self, markers):
        if self.navigation_in_progress:
            return
        target_id = self.target_ids['moving']
        if target_id is None:
            return

        target_found_moving = False

        for marker in markers:
            if marker.id == target_id:
                target_found_moving = True

                x_pos = marker.pose.pose.position.x
                rospy.loginfo("订阅的AR位姿 X: %.3f", x_pos)

                if -0.03< x_pos < 0.06:
                    self.stable_count_moving += 1
                    if self.stable_count_moving >= 2:
                        twist = Twist()
                        twist.linear.x = 0
                        twist.angular.y = 0
                        twist.angular.z = 0
                        self.cmd_vel_pub.publish(twist)
                        self._fire_circular()
                        rospy.loginfo("移动靶射击完成，比赛结束")
                        self.current_stage = "FINISH_STAGE"
                        self.stable_count_moving = 0
                        rospy.sleep(0.1)
                else:
                    self.stable_count_moving = 0
                break
        if not target_found_moving:
            self.stable_count_moving = 0


    def _wait_imu_ready(self, timeout=30.0, stable_time=3.0):
        """等待 IMU 数据融合稳定后再开始导航"""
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
            rospy.logwarn("IMU 数据超时, 无 IMU 保障继续导航")
            return False


    def set_initial_pose(self, x=0.0, y=0.0, yaw_deg=0.0, cov_xy=0.001, cov_yaw=0.001):
        """发布初始位姿到 /initialpose，设置 AMCL 初始估计"""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rospy.Time.now()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        q = transformations.quaternion_from_euler(0.0, 0.0, yaw_deg / 180.0 * pi)
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]
        msg.pose.covariance[0] = cov_xy
        msg.pose.covariance[7] = cov_xy
        msg.pose.covariance[35] = cov_yaw
        self.set_pose_pub.publish(msg)
        rospy.loginfo("已设置初始位姿: (%.3f, %.3f, %.1f°), cov_xy=%.3f, cov_yaw=%.3f",
                      x, y, yaw_deg, cov_xy, cov_yaw)


    def _navigate_to_goal(self, position, timeout=60):
        self.cmd_vel_pub.publish(Twist())
        rospy.sleep(0.2)

        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = position[0]
        goal.target_pose.pose.position.y = position[1]
        q = transformations.quaternion_from_euler(0.0, 0.0, position[2]/180.0*pi)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]

        self.navigation_in_progress = True
        self.move_base.send_goal(goal)
        finished = self.move_base.wait_for_result(rospy.Duration(timeout))

        if not finished:
            self.move_base.cancel_all_goals()
        self.cmd_vel_pub.publish(Twist())
        rospy.sleep(0.3)
        self.navigation_in_progress = False

        if not finished:
            return False
        return self.move_base.get_state() == GoalStatus.SUCCEEDED

    def run_competition(self, goals):
        self._wait_imu_ready(timeout=30.0, stable_time=3.0)
        self.set_initial_pose()
        rospy.sleep(0.5)
        
        # 阶段0：等待启动
        rospy.loginfo("当前处于等待启动阶段，请输入1开始比赛...")
        while not rospy.is_shutdown() and self.current_stage == "WAIT_START":
            user_input = raw_input("请输入1开始比赛: ")
            if user_input == '1':
                # 【修复】输入1后，先切换到等待语音状态，防止视觉回调在等待期间触发
                self.current_stage = "WAITING_VOICE"
                break

        try:
            # 触发语音识别
            self.publish_audio()
            
            # ========== 等待语音识别结果 ==========
            rospy.loginfo("等待语音识别结果 (最多等待20秒)...")
            wait_timeout = 20.0
            start_time = rospy.Time.now()
            
            received_rotating = False
            received_moving = False
            
            while not rospy.is_shutdown():
                # 检查是否接收到ID
                if self.target_ids['rotating'] is not None:
                    received_rotating = True
                if self.target_ids['moving'] is not None:
                    received_moving = True
                    
                # 如果两个ID都收到，立即跳出循环，不用等
                if received_rotating and received_moving:
                    rospy.loginfo("语音识别完成: 旋转靶ID=%d, 移动靶ID=%d", 
                                  self.target_ids['rotating'], self.target_ids['moving'])
                    break
                    
                # 检查超时
                if (rospy.Time.now() - start_time).to_sec() > wait_timeout:
                    rospy.logwarn("语音识别超时! 检查是否收到部分结果...")
                    if not received_rotating:
                        rospy.logwarn("未收到旋转靶ID")
                    if not received_moving:
                        rospy.logwarn("未收到移动靶ID")
                    break
                    
                rospy.sleep(0.1)
            # =====================================================

            # 播报靶号信息
            rospy.loginfo("开始播报靶号信息...")
            if self.target_ids['rotating'] is not None:
                self._speak_target_id('rotating', self.target_ids['rotating'])
                rospy.sleep(0.5)
            if self.target_ids['moving'] is not None:
                self._speak_target_id('moving', self.target_ids['moving'])
                rospy.sleep(0.5)
            rospy.loginfo("靶号播报完成，准备开始导航...")

            # 阶段1：导航到环形靶
            rospy.loginfo("开始导航到环形靶射击位...")
            if self._navigate_to_goal(goals[0]):
                rospy.loginfo("已到达环形靶射击位，等待定位收敛...")
                rospy.sleep(1.5)
                self.cmd_vel_pub.publish(Twist())
                self.current_stage = "CIRCULAR_STAGE"
                self.navigation_in_progress = False

                while self.current_stage == "CIRCULAR_STAGE" and not rospy.is_shutdown():
                    rospy.sleep(0.1)
            else:
                rospy.logerr("导航到环形靶射击位失败，跳过该阶段")
            self.navigation_in_progress = True

            # 阶段2：导航到旋转靶
            rospy.loginfo("开始导航到旋转靶射击位...")
            if self._navigate_to_goal(goals[1]):
                rospy.loginfo("已到达旋转靶射击位，等待定位收敛...")
                rospy.sleep(1.5)
                self.cmd_vel_pub.publish(Twist())
                if self.current_stage == "ROTATING_STAGE":
                    self.navigation_in_progress = False
                    while self.current_stage == "ROTATING_STAGE" and not rospy.is_shutdown():
                        rospy.sleep(0.1)
            else:
                rospy.logerr("导航到旋转靶射击位失败，跳过该阶段")
            self.navigation_in_progress = True

            # 阶段3：导航到移动靶
            rospy.loginfo("开始导航到移动靶射击位...")
            if self._navigate_to_goal(goals[2]):
                rospy.loginfo("已到达移动靶射击位，等待定位收敛...")
                rospy.sleep(1.5)
                self.cmd_vel_pub.publish(Twist())
                if self.current_stage == "MOVING_STAGE":
                    self.navigation_in_progress = False
                    while self.current_stage == "MOVING_STAGE" and not rospy.is_shutdown():
                        rospy.sleep(0.1)
            else:
                rospy.logerr("导航到移动靶射击位失败，跳过该阶段")

            # 阶段4：终点平移（TF闭环，cross-track纠偏）
            rospy.loginfo("所有目标射击完成，执行终点平移...")
            self.cmd_vel_pub.publish(Twist())
            rospy.sleep(0.2)

            pose = self.lookup_robot_pose()
            if pose is not None:
                tx = pose[0] - 1
                ty = pose[1] - 0.5
                rospy.loginfo("终点目标 (%.3f, %.3f)  当前位置 (%.3f, %.3f)", tx, ty, pose[0], pose[1])
                self._translate_to(tx, ty)
            else:
                rospy.logerr("无法获取TF位姿，跳过终点平移")

            rospy.loginfo("已到达终点，比赛圆满完成！")

        except KeyboardInterrupt:
            self.move_base.cancel_all_goals()
            self.cmd_vel_pub.publish(Twist())
            rospy.loginfo("比赛被人工终止")

if __name__ == "__main__":
    rospy.init_node('shooting_competition')
    goal_config = {
        'x': rospy.get_param('~goalListX', '2.0,2.0,3.0'),
        'y': rospy.get_param('~goalListY', '2.0,4.0,1.0'),
        'yaw': rospy.get_param('~goalListYaw', '0,90,180')
    }
    goals = [
        [float(x), float(y), float(yaw)] 
        for x, y, yaw in zip(
            goal_config['x'].replace(u'，', ',').split(','),
            goal_config['y'].replace(u'，', ',').split(','),
            goal_config['yaw'].replace(u'，', ',').split(',')
        )
    ]
    rospy.loginfo("加载目标点配置成功：%s", goals)
    
    try:
        competition = ShootingCompetition()
        competition.run_competition(goals)
    except rospy.ROSInterruptException:
        rospy.loginfo("比赛主控节点已正常关闭")

