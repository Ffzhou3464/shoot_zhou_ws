#!/usr/bin/env python2
# -*- coding: utf-8 -*-
# 声明源码编码为UTF-8，支持中文注释和字符串
"""
机器人比赛主控节点 —— 线索点识别模式（clue mode）

与 shoot_2025_new.py 的唯一区别
  原来：输入1 -> 唤醒语音 -> 等 voice_parser.py 发布 target_id_rotating / target_id_moving
  现在：输入1 -> （可选）导航到线索点 -> 调用 /clue_detection 识别线索图
        -> 自动得到 旋转靶(1~5) / 移动靶(6~8)，并发布同名话题
        -> 其余导航 + 对靶 + 射击流程与原来完全一致

线索获取的三级兜底
  1) 服务 /clue_detection（clue_identify.py 提供）：一次调用阻塞式识别，最可靠
  2) 话题：设置 /detect=1 后等待 target_id_rotating / target_id_moving
  3) 参数 ~fallback_rotating / ~fallback_moving：识别连续失败时按兜底靶号继续比赛
     （默认 0 = 不启用兜底，识别失败就停下不打）

新增可用参数（都在 launch 里以 ~ 私有参数传入）
  ~clue_goal_x / ~clue_goal_y / ~clue_goal_yaw   线索点坐标；不填=原地识别
  ~clue_retry      识别重试次数，默认 3
  ~clue_settle     到线索点后等多少秒再拍照，默认 0.8
  ~fallback_rotating / ~fallback_moving           兜底靶号，默认 0（停用）
"""

# ====================== 依赖包导入 ======================
import rospy
import actionlib
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, Point
from sensor_msgs.msg import Imu, LaserScan
from ar_track_alvar_msgs.msg import AlvarMarkers
from std_msgs.msg import String, Int32
from std_srvs.srv import Trigger, TriggerRequest
import tf
from tf_conversions import transformations
from math import pi, radians, degrees, hypot, atan2, cos, sin
from TTS_audio.srv import StringService
import os
import select
import sys
import subprocess
import threading


# ===================== 靶号录音目录 =====================
#   靶号（AR 标签号）1~8 对应 mp3/01.mp3 … 08.mp3（纯数字，不念水果）
#   开场/结束语音用 start.mp3 / end.mp3（文件名保持纯 ASCII，
#   py2 里中文路径经 rosparam 回来是 unicode，会让 os.system/格式化崩）


def _b(s):
    """py2：把 rosparam 拿到的 unicode 统一转成 UTF-8 字节串（中文路径必须）"""
    if isinstance(s, unicode):
        return s.encode('utf-8')
    return s

def _to_bool(v):
    """launch 参数可能是字符串 "false"/"0"/"no"，bool("false") 是 True，所以要单独判"""
    if isinstance(v, basestring):
        return v.strip().lower() in ('1', 'true', 'yes', 'on')
    return bool(v)



# ===================== 主控类实现 ======================
class ShootingCompetitionClue:
    """射击比赛主控制类（线索点识别版）"""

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

        # 直驱参数 (阶段1 环形靶射击位使用): 边走边转, 失败自动回退 move_base
        self.direct_v = float(rospy.get_param('~direct_v', 0.40))                    # 直驱前进线速度 m/s
        self.direct_yaw_gain = float(rospy.get_param('~direct_yaw_gain', 1.5))       # 航向比例系数
        self.direct_yaw_max = float(rospy.get_param('~direct_yaw_max', 1.2))         # 航向角速度限幅 rad/s
        self.direct_slow_dist = float(rospy.get_param('~direct_slow_dist', 0.45))    # 减速起始距离 m
        self.direct_stop_dist = float(rospy.get_param('~direct_stop_dist', 0.06))    # 到达判定距离 m
        self.direct_front_stop = float(rospy.get_param('~direct_front_stop', 0.22))  # 正前方激光急停距离 m
        self.direct_timeout = float(rospy.get_param('~direct_timeout', 0.0))          # 直驱超时 s, 0=不限
        # 移动靶预判参数 (靶子左右移动, 按估计速度算提前量, 预判落点进瞄准窗才开火)
        self.moving_fire_lead = float(rospy.get_param('~moving_fire_lead', 0.35))       # 提前量 s (停稳+装填+击发总延迟)
        self.moving_aim = float(rospy.get_param('~moving_aim', 0.015))                  # 瞄准点(窗口中心) m
        self.moving_aim_tol = float(rospy.get_param('~moving_aim_tol', 0.015))          # 预判落点允许偏差 m
        self.moving_stable_frames = int(rospy.get_param('~moving_stable_frames', 3))    # 连续满足帧数
        self.moving_min_samples = int(rospy.get_param('~moving_min_samples', 3))        # 估计速度所需最少帧数
        self.moving_est_frames = int(rospy.get_param('~moving_est_frames', 6))          # 参与速度估计的帧数
        self.moving_hard_timeout = float(rospy.get_param('~moving_hard_timeout', 0.0))  # 超时 s, 0=不限
        self.ar_min_z = float(rospy.get_param('~ar_min_z', 0.20))
        self.ar_max_z = float(rospy.get_param('~ar_max_z', 3.50))
        self.moving_hist = []
        self.moving_stable = 0
        self.moving_start = None
        # 旋转靶瞄准参数 (收紧窗口+瞄准点居中+连续帧确认, 取代"进窗口第一帧就开火")
        self.rotating_x_aim = float(rospy.get_param('~rotating_x_aim', 0.0))            # 瞄准横向位置 m
        self.rotating_x_tol = float(rospy.get_param('~rotating_x_tol', 0.03))           # 横向允许偏差 m
        self.rotating_y_lo = float(rospy.get_param('~rotating_y_lo', -0.278))           # Y下限(更负=靶面未转下,偏高)
        self.rotating_y_hi = float(rospy.get_param('~rotating_y_hi', -0.228))           # Y上限
        self.rotating_use_y = _to_bool(rospy.get_param('~rotating_use_y', True))       # Y门槛: 靶未转下不开火
        self.rotating_stable_frames = int(rospy.get_param('~rotating_stable_frames', 2))# 连续满足帧数
        self.rotating_stable = 0
        self.rotating_start = None
        self.clue_direct_v = float(rospy.get_param('~clue_direct_v', 0.45))          # 起点->线索点全向直驱速度 m/s
        self.clue_direct_wz_max = float(rospy.get_param('~clue_direct_wz_max', 0.8)) # 直驱转向角速度限幅 rad/s
        self.clue_direct_yaw_tol = float(rospy.get_param('~clue_direct_yaw_tol', 5.0))  # 到位朝向容差 度
        self.clue_direct_yaw_gain = float(rospy.get_param('~clue_direct_yaw_gain', 1.5))  # 转向比例系数
        self.latest_scan = None
        rospy.Subscriber('/scan_filtered', LaserScan, self._scan_cb, queue_size=1)

        self.tf_listener = tf.TransformListener()

        # TTS语音相关变量
        self.tts_enabled = False
        self.tts_client = None

        # 线索识别参数
        self.clue_client = None
        self.clue_retry = int(rospy.get_param('~clue_retry', 3))
        self.clue_settle = float(rospy.get_param('~clue_settle', 0.8))
        self.fallback_rotating = int(rospy.get_param('~fallback_rotating', 0))
        self.fallback_moving = int(rospy.get_param('~fallback_moving', 0))

        # 现成录音（用 mplayer 播放，不走 TTS）；路径全部转成字节串，避免 py2 的 ascii 编解码崩
        self.mp3_dir = _b(rospy.get_param('~mp3_dir', '/home/abot/shoot_zhou_ws/src/robot_slam/mp3'))
        self.start_mp3 = _b(rospy.get_param('~start_mp3', '/home/abot/shoot_zhou_ws/src/robot_slam/mp3/start.mp3'))
        self.end_mp3 = _b(rospy.get_param('~end_mp3', '/home/abot/shoot_zhou_ws/src/robot_slam/mp3/end.mp3'))
        self.audio_keepalive_enabled = _to_bool(rospy.get_param('~audio_keepalive', True))
        self.silence_wav = _b(rospy.get_param(
            '~silence_wav', os.path.join(self.mp3_dir, '_silence.wav')))
        self.audio_keepalive_stop = threading.Event()
        self.audio_keepalive_proc = None
        self.audio_keepalive_thread = None
        if self.audio_keepalive_enabled and os.path.isfile(self.silence_wav):
            self.audio_keepalive_thread = threading.Thread(target=self._audio_keepalive_loop)
            self.audio_keepalive_thread.setDaemon(True)
            self.audio_keepalive_thread.start()
            rospy.on_shutdown(self._stop_audio_keepalive)
        # 没有对应录音的那些说明性语句，是否用 TTS 补一句
        # 注意：车上火山 TTS 凭据已失效（403 requested resource not granted），默认关闭
        self.tts_fallback = bool(rospy.get_param('~tts_fallback', False))

        # ---- 语音启动总开关（launch 里只这一个开关：voice_start）----
        #   ~voice_start: true=听人说“开始”/“比赛开始”才启动；false=不等语音，直接开始
        #   下面两个是内置默认：累计等 20 秒没听到就静默兜底开始；
        #   每轮唤醒后听 8 秒（讯飞 iat 是一次性会话，没听到就再唤醒一轮）
        self.voice_started = False
        self.voice_start = _to_bool(rospy.get_param('~voice_start', True))
        self.voice_start_timeout = float(rospy.get_param('~voice_start_timeout', 20.0))
        self.voice_listen = float(rospy.get_param('~voice_listen', 8.0))

        # 点位约定（与 mult_goal_shoot_20206.launch 对齐）：
        #   goals[clue_index]              = 线索点（在那里拍照识别靶号）
        #   goals[shoot_indices[0..2]]     = 环形靶 / 旋转靶 / 移动靶 射击位
        self.clue_index = int(rospy.get_param('~clue_index', 0))
        self.shoot_indices = self._parse_indices(rospy.get_param('~shoot_indices', '1,2,3'))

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

        rospy.loginfo("等待线索识别服务 /clue_detection ...")
        try:
            rospy.wait_for_service('clue_detection', timeout=rospy.Duration(20))
            self.clue_client = rospy.ServiceProxy('clue_detection', Trigger)
            rospy.loginfo("线索识别服务已连接")
        except Exception as e:
            rospy.logwarn("线索识别服务连接失败: %s（将退回话题触发方式）", str(e))

    def _init_ros_components(self):
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.shoot_pub = rospy.Publisher('/shoot', String, queue_size=10)

        rospy.Subscriber('target_id_rotating', Int32, self._rotating_id_callback)
        rospy.Subscriber('target_id_moving', Int32, self._moving_id_callback)
        rospy.Subscriber('/object_position', Point, self._circular_target_handler)
        rospy.Subscriber('/ar_pose_marker', AlvarMarkers, self._ar_marker_handler)
        self.wakeup_pub = rospy.Publisher('voiceWakeup', String, queue_size=10)
        rospy.Subscriber('/voice_filtered', String, self._voice_start_cb, queue_size=10)

    def _rotating_id_callback(self, msg):
        self.target_ids['rotating'] = msg.data
        rospy.loginfo("成功接收旋转靶目标ID: %d", msg.data)

    def _moving_id_callback(self, msg):
        self.target_ids['moving'] = msg.data
        rospy.loginfo("成功接收移动靶目标ID: %d", msg.data)

    def _fire_circular(self):
        self.shoot_pub.publish(String("fire"))
        rospy.loginfo("射击指令已发送")
        self._speak("射击")

    def _play_mp3(self, path):
        """播放现成录音（mplayer），成功返回 True"""
        return self._play_mp3s([path])

    def _play_mp3s(self, paths):
        """用单次 mplayer 调用连续播放多段录音，成功返回 True。"""
        paths = [_b(path) for path in paths if path]
        if not paths:
            return False
        for path in paths:
            if not os.path.isfile(path):
                rospy.logwarn("录音文件不存在: %s", path)
                return False

        command = ['mplayer', '-ao', 'alsa', '-nolirc', '-really-quiet'] + paths
        retry_without_keepalive = self.audio_keepalive_enabled
        attempts = 2 if retry_without_keepalive else 1
        for attempt in range(attempts):
            try:
                rospy.loginfo("播放录音: %s", paths)
                with open(os.devnull, 'w') as devnull:
                    result = subprocess.call(command, stdin=devnull,
                                             stdout=devnull, stderr=devnull)
            except OSError as e:
                rospy.logwarn("录音播放失败: %s", str(e))
                return False
            if result == 0:
                return True
            rospy.logwarn("mplayer 播放失败，返回码 %d", result)
            if attempt == 0 and retry_without_keepalive:
                self._stop_audio_keepalive()
        return False

    def _audio_keepalive_loop(self):
        """循环播放 1 秒静音，维持 ALSA 声卡处于唤醒状态。"""
        while not self.audio_keepalive_stop.is_set() and not rospy.is_shutdown():
            try:
                with open(os.devnull, 'w') as devnull:
                    proc = subprocess.Popen(['aplay', '-q', self.silence_wav],
                                            stdin=devnull, stdout=devnull,
                                            stderr=devnull)
            except OSError:
                return

            self.audio_keepalive_proc = proc
            while proc.poll() is None and not self.audio_keepalive_stop.wait(0.05):
                pass
            if proc.poll() is None:
                try:
                    proc.terminate()
                except OSError:
                    pass
            proc.wait()
            if self.audio_keepalive_proc is proc:
                self.audio_keepalive_proc = None
            if self.audio_keepalive_stop.is_set() or proc.returncode != 0:
                return

    def _stop_audio_keepalive(self):
        """停止保活线程当前的 aplay 子进程。"""
        self.audio_keepalive_enabled = False
        self.audio_keepalive_stop.set()
        proc = self.audio_keepalive_proc
        if proc is not None:
            if proc.poll() is None:
                try:
                    proc.terminate()
                except OSError:
                    pass
            proc.wait()
        if self.audio_keepalive_thread is not None:
            self.audio_keepalive_thread.join()

    def _speak(self, text):
        """补充播报：只有「没有录音可用」的说明性语句才走 TTS，失败只告警不中断"""
        if not self.tts_fallback:
            rospy.loginfo("[只放录音] 跳过 TTS: %s", text)
            return
        if not self.tts_enabled:
            rospy.loginfo("[TTS 未连接] %s", text)
            return
        try:
            rospy.loginfo("TTS播报: %s", text)
            self.tts_client(text)
        except rospy.ServiceException as e:
            rospy.logwarn("TTS服务调用失败(%s): %s", text, str(e))
        except Exception as e:
            rospy.logwarn("TTS播报异常(%s): %s", text, str(e))

    def _say_num(self, n):
        """靶号播报：mp3/01~08.mp3（纯数字），缺文件才退回 TTS"""
        n = int(n)
        if self._play_mp3(os.path.join(self.mp3_dir, "%02d.mp3" % n)):
            return
        self._speak(str(n))

    def _say_start(self):
        if not self._play_mp3(self.start_mp3):
            self._speak("比赛开始")

    def _say_end(self):
        if not self._play_mp3(self.end_mp3):
            self._speak("到达终点，比赛结束")

    # ---------------- 语音启动（热词：比赛开始 / 开始）----------------
    def _voice_start_cb(self, msg):
        """voice_filter.py 已经把 '比赛开始' / '开始' 过滤出来了"""
        txt = (msg.data or '').strip()
        if txt and ('开始' in txt):
            self.voice_started = True
            rospy.loginfo("听到热词：%s", txt)

    def publish_audio(self):
        """唤醒讯飞语音识别（发 voiceWakeup，两声）"""
        cnt = 2
        while not rospy.is_shutdown() and cnt > 0:
            self.wakeup_pub.publish(String("wakeup"))
            cnt -= 1
            rospy.sleep(1.0)

    def _wait_voice_start(self):
        """总开关：等“开始”/“比赛开始”。

        ~voice_start=false  -> 不等语音，直接开始
        否则循环：发 wakeup 唤醒 -> 听 ~voice_listen 秒 -> 没听到再唤醒一轮
        累计 ~voice_start_timeout 秒仍没听到 -> 静默兜底开始（不打印任何提示）
        """
        if not self.voice_start:
            return False

        t0 = rospy.get_time()
        rate = rospy.Rate(10)
        round_no = 0
        while not rospy.is_shutdown():
            round_no += 1
            if round_no > 1:
                rospy.loginfo("再唤醒一轮语音识别（第 %d 轮）", round_no)
            self.publish_audio()
            round_start = rospy.get_time()
            while not rospy.is_shutdown():
                if self.voice_started:
                    return True
                now = rospy.get_time()
                if now - t0 > self.voice_start_timeout:
                    return False
                if now - round_start > self.voice_listen:
                    break
                rate.sleep()
        return False

    def _wait_manual_start(self):
        """总控第一道门：等键盘输入 1（和 XGI8CG 的 main.py 一样）。

        没有可交互终端（EOF）时自动继续，不会卡死。
        """
        while not rospy.is_shutdown():
            try:
                user_input = raw_input("请输入1开始比赛: ")
            except (EOFError, IOError):
                rospy.logwarn("当前启动方式没有可交互输入，自动继续")
                return True
            if user_input.strip() == "1":
                return True
        return False

    def _master_start(self):
        """总控：唯一入口，一并控制“识别开始”和“代码开始”。

        第一道：键盘输入 1（和 XGI8CG 的 main.py 一样，没终端时自动继续）
        第二道：~voice_start=true 时等“开始”/“比赛开始”（累计 20s 没听到静默兜底）；
                ~voice_start=false 时不起语音节点、也不等语音
        两道都过了才：解锁识别（清 /detect、/im_flag）→ 进 CLUE_STAGE → 开始播报
        """
        # 第一道：键盘输入 1（没有终端输入时自动继续）
        if not self._wait_manual_start():
            return False

        # 第二道：语音“开始”/“比赛开始”（~voice_start=false 时直接跳过）
        heard = self._wait_voice_start()
        if heard:
            rospy.loginfo("语音启动：听到开始的指令")

        # 识别解锁：把可能残留的触发参数复位，保证第一次识别从这里开始
        try:
            rospy.set_param("/detect", 255)
            rospy.set_param("/im_flag", 255)
        except Exception as e:
            rospy.logwarn("复位识别触发参数失败: %s", str(e)[:80])

        self.current_stage = "CLUE_STAGE"
        self._say_start()
        return True

    def _speak_target_id(self, target_type, target_id):
        """播报：旋转靶 → mp3/spin/{号}.mp3，移动靶 → mp3/move/{号}.mp3"""
        sub = {'rotating': 'spin', 'moving': 'move'}.get(target_type)
        if sub:
            if self._play_mp3(os.path.join(self.mp3_dir, sub, "%d.mp3" % int(target_id))):
                return
        if self._play_mp3(os.path.join(self.mp3_dir, "ar%d.mp3" % int(target_id))):
            return
        self._speak("识别到AR")
        self._say_num(target_id)

    def _announce_targets(self, rot_id, mov_id):
        """播报靶号：**播完才返回**，主流程等它播完再继续前进"""
        try:
            t0 = rospy.get_time()
            rospy.loginfo("播报靶号: 旋转靶%d / 移动靶%d（播完再前进）", rot_id, mov_id)
            targets = [('rotating', rot_id), ('moving', mov_id)]
            paths = []
            all_files_exist = True
            subdirs = {'rotating': 'spin', 'moving': 'move'}
            for target_type, target_id in targets:
                if not target_id:
                    continue
                filename = _b('%d.mp3' % int(target_id))
                primary = os.path.join(self.mp3_dir, _b(subdirs[target_type]), filename)
                fallback = os.path.join(self.mp3_dir, _b('ar%d.mp3' % int(target_id)))
                if os.path.isfile(primary):
                    paths.append(primary)
                elif os.path.isfile(fallback):
                    paths.append(fallback)
                else:
                    all_files_exist = False
            if all_files_exist and len(paths) == 2:
                self._play_mp3s(paths)
            else:
                if rot_id:
                    self._speak_target_id('rotating', rot_id)
                if mov_id:
                    self._speak_target_id('moving', mov_id)
            rospy.loginfo("靶号播报结束，用时 %.2fs，开始前进", rospy.get_time() - t0)
        except Exception as e:
            rospy.logwarn("靶号播报异常: %s", str(e))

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
            self._process_moving_target(data.markers, data.header.stamp)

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

    def _translate_to(self, target_x, target_y, timeout=0.0):
        """timeout <= 0 表示不限时, 一直平移到位"""
        K_LIN = 0.5
        MAX_LIN_V = 0.2
        MOVE_TOLERANCE = 0.02

        rate = rospy.Rate(20)
        deadline = None
        if timeout > 0:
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

            if deadline is not None and rospy.Time.now() > deadline:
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
        """旋转靶射击: 靶面转到瞄准线附近才开火, 一直等到对准为止。

        旧逻辑只要落进 X±15cm / Y-26~-23cm 的大窗口、第一帧就开火,
        导致 X 在 ±15cm 任意位置开火(实测 -14.8~+10.5cm, 差 25cm)。

        现在两个条件都要满足, 且连续多帧成立:
          X: 横向对准 (±rotating_x_tol) —— 枪口左右对准靶心
          Y: 上下已转到位 (rotating_y_lo < Y < rotating_y_hi) —— 防止靶面
             还没转下来就开火。窗口按实测"转正时 Y≈-0.256"设定, 靶面
             朝上/朝下时 Y 会明显超出这个范围。
        不设超时: 靶子不转到位就一直等。
        """
        if self.navigation_in_progress:
            return
        target_id = self.target_ids['rotating']
        if target_id is None:
            return
        now = rospy.Time.now()
        if self.rotating_start is None:
            self.rotating_start = now

        for marker in markers:
            if marker.id != target_id:
                continue
            x_pos = marker.pose.pose.position.x
            y_pos = marker.pose.pose.position.y
            z_pos = marker.pose.pose.position.z
            if not self.ar_min_z <= z_pos <= self.ar_max_z:
                continue
            dx = x_pos - self.rotating_x_aim
            ok = abs(dx) <= self.rotating_x_tol
            y_ok = True
            if self.rotating_use_y:
                y_ok = self.rotating_y_lo < y_pos < self.rotating_y_hi
                ok = ok and y_ok
            if ok:
                self.rotating_stable += 1
            else:
                self.rotating_stable = 0

            rospy.loginfo("旋转靶 X=%.3f Y=%.3f (横向%+.1fcm %s, 上下%s) 稳定=%d/%d",
                          x_pos, y_pos, dx * 100.0,
                          "对准" if abs(dx) <= self.rotating_x_tol else "未对准",
                          "到位" if y_ok else "未到位",
                          self.rotating_stable, self.rotating_stable_frames)

            if self.rotating_stable >= self.rotating_stable_frames:
                self.cmd_vel_pub.publish(Twist())
                self._fire_circular()
                rospy.loginfo("旋转靶射击完成 (X=%.3f Y=%.3f)，进入移动靶阶段", x_pos, y_pos)
                self.current_stage = "MOVING_STAGE"
                self.rotating_stable = 0
                return
            return
        # 这一帧没看到目标
        self.rotating_stable = 0

    def _process_moving_target(self, markers, data_stamp=None):
        """移动靶射击: 靶子左右移动, 用最近几帧 AR 位姿估计横向速度,
        预判"停稳+装填+击发"延迟后的落点, 预判落点落在瞄准窗内并连续多帧
        成立才开火。车停在射击位不动、不跟随; 速度估计不足时不开火;
        超时后在 marker 循环外兜底结束本阶段, 不会永久卡住。"""
        if self.navigation_in_progress:
            return
        target_id = self.target_ids['moving']
        if target_id is None:
            return
        now = rospy.Time.now()
        if self.moving_start is None:
            self.moving_start = now

        # 超时兜底(放在 marker 循环外, 0=不限, 一直等): 即使靶子跑出视野看不到 AR 码,
        # 也要能在超时后结束本阶段, 否则主控会永久卡在移动靶阶段
        if self.moving_hard_timeout > 0 and (now - self.moving_start).to_sec() > self.moving_hard_timeout:
            x_seen = None
            for m in markers:
                z_pos = m.pose.pose.position.z
                if (m.id == target_id and
                        self.ar_min_z <= z_pos <= self.ar_max_z):
                    x_seen = m.pose.pose.position.x
                    break
            if x_seen is not None and -0.03 < x_seen < 0.06:
                self.cmd_vel_pub.publish(Twist())
                self._fire_circular()
                rospy.loginfo("移动靶射击完成(超时回退窗口, X=%.3f)，比赛结束", x_seen)
            else:
                rospy.logwarn("移动靶预判超时 %.0fs, 本阶段结束(未开火)", self.moving_hard_timeout)
            self.cmd_vel_pub.publish(Twist())
            self.current_stage = "FINISH_STAGE"
            self.moving_stable = 0
            return

        for marker in markers:
            if marker.id != target_id:
                continue
            x_pos = marker.pose.pose.position.x
            z_pos = marker.pose.pose.position.z
            if not self.ar_min_z <= z_pos <= self.ar_max_z:
                continue

            sample_time = marker.header.stamp.to_sec()
            if sample_time == 0.0 and data_stamp is not None:
                sample_time = data_stamp.to_sec()
            if sample_time == 0.0:
                sample_time = now.to_sec()

            if self.moving_hist and sample_time <= self.moving_hist[-1][0]:
                return
            if self.moving_hist and abs(x_pos - self.moving_hist[-1][1]) > 0.25:
                self.moving_hist = []
                self.moving_stable = 0

            self.moving_hist.append((sample_time, x_pos))
            if len(self.moving_hist) > self.moving_est_frames:
                self.moving_hist.pop(0)

            # 不做跟随: 车停在射击位不动, 让靶子自己摆动经过瞄准点。
            # (角速度追靶子在靶子大幅横移时会越转越偏, 把靶子带出视野)
            self.cmd_vel_pub.publish(Twist())

            pred = None
            v_est = 0.0
            if len(self.moving_hist) >= self.moving_min_samples:
                n = float(len(self.moving_hist))
                t_mean = sum(h[0] for h in self.moving_hist) / n
                x_mean = sum(h[1] for h in self.moving_hist) / n
                den = sum((h[0] - t_mean) ** 2 for h in self.moving_hist)
                if den > 1e-6:
                    v_est = sum((h[0] - t_mean) * (h[1] - x_mean)
                                for h in self.moving_hist) / den
                    pred = x_pos + v_est * self.moving_fire_lead

            if pred is not None and abs(pred - self.moving_aim) <= self.moving_aim_tol:
                self.moving_stable += 1
            else:
                self.moving_stable = 0

            rospy.loginfo("移动靶 X=%.3f v=%+.3f 预判X=%.3f 偏向=%+.3f 稳定=%d/%d",
                          x_pos, v_est,
                          pred if pred is not None else float('nan'),
                          (pred - self.moving_aim) if pred is not None else float('nan'),
                          self.moving_stable, self.moving_stable_frames)

            if self.moving_stable >= self.moving_stable_frames:
                self.cmd_vel_pub.publish(Twist())
                self._fire_circular()
                rospy.loginfo("移动靶预判射击完成 (v=%+.3f, 预判X=%.3f)，比赛结束", v_est, pred)
                self.current_stage = "FINISH_STAGE"
                self.moving_stable = 0
                return
            return

        # 这一帧没看到目标: 清空历史, 避免跨帧速度估计错误
        self.moving_hist = []
        self.moving_stable = 0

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

    def _navigate_to_goal(self, position, timeout=0.0):
        """timeout <= 0 表示不限时, 一直导航到到位"""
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
        if timeout > 0:
            finished = self.move_base.wait_for_result(rospy.Duration(timeout))
            self.cmd_vel_pub.publish(Twist())
        else:
            self.move_base.wait_for_result()
            finished = True

        if not finished:
            self.move_base.cancel_all_goals()
        self.cmd_vel_pub.publish(Twist())
        rospy.sleep(0.3)
        self.navigation_in_progress = False

        if not finished:
            return False
        return self.move_base.get_state() == GoalStatus.SUCCEEDED

    def _scan_cb(self, msg):
        self.latest_scan = msg

    def _front_min_dist(self):
        """取正前方 ±12° 扇区的最小激光距离; 近场无回波返回 inf"""
        scan = self.latest_scan
        if scan is None or len(scan.ranges) == 0:
            return float('inf')
        ang = scan.angle_min
        inc = scan.angle_increment
        dmin = float('inf')
        for i, r in enumerate(scan.ranges):
            a = ang + i * inc
            if a < -0.21 or a > 0.21:
                continue
            if r != r or r == float('inf'):
                continue
            if r < scan.range_min or r > scan.range_max:
                continue
            if r < dmin:
                dmin = r
        return dmin

    @staticmethod
    def _angle_norm(a):
        while a > pi:
            a -= 2 * pi
        while a < -pi:
            a += 2 * pi
        return a

    def _direct_drive_to_goal(self, position):
        """直驱到目标点: 边走边转, 距离比例减速, 激光急停; 超时/被挡回退 move_base"""
        pose = self.lookup_robot_pose()
        if pose is None:
            rospy.logerr("[DirectDrive] 取不到 map->base_footprint TF, 回退 move_base")
            return self._navigate_to_goal(position)

        gx, gy = position[0], position[1]
        rospy.loginfo("[DirectDrive] 直驱前往 (%.2f, %.2f) v=%.2f m/s", gx, gy, self.direct_v)
        self.navigation_in_progress = True
        rate = rospy.Rate(20)
        start = rospy.Time.now()
        last_log = rospy.Time.now()

        try:
            while not rospy.is_shutdown():
                pose = self.lookup_robot_pose()
                if pose is None:
                    rate.sleep()
                    continue
                rx, ry, ryaw = pose
                dx = gx - rx
                dy = gy - ry
                dist = hypot(dx, dy)
                if dist <= self.direct_stop_dist:
                    rospy.loginfo("[DirectDrive] 已到达目标 (剩余%.3fm)", dist)
                    return True

                if self.direct_timeout > 0 and (rospy.Time.now() - start).to_sec() > self.direct_timeout:
                    rospy.logwarn("[DirectDrive] 超时(%.0fs, 剩余%.2fm), 回退 move_base",
                                  self.direct_timeout, dist)
                    self.cmd_vel_pub.publish(Twist())
                    return self._navigate_to_goal(position)

                front = self._front_min_dist()
                if front < self.direct_front_stop:
                    rospy.logwarn("[DirectDrive] 正前方 %.2fm 有障碍, 停车回退 move_base", front)
                    self.cmd_vel_pub.publish(Twist())
                    return self._navigate_to_goal(position)

                yaw_err = self._angle_norm(atan2(dy, dx) - ryaw)
                v = self.direct_v
                if dist < self.direct_slow_dist:
                    v = max(0.06, self.direct_v * (dist / self.direct_slow_dist))
                wz = max(min(self.direct_yaw_gain * yaw_err, self.direct_yaw_max),
                         -self.direct_yaw_max)

                twist = Twist()
                twist.linear.x = v
                twist.angular.z = wz
                self.cmd_vel_pub.publish(twist)

                if (rospy.Time.now() - last_log).to_sec() > 2.0:
                    rospy.loginfo("[DirectDrive] 剩余%.2fm 前方%.2fm v=%.2f wz=%.2f",
                                  dist, front, v, wz)
                    last_log = rospy.Time.now()
                rate.sleep()
        finally:
            self.navigation_in_progress = False
            self.cmd_vel_pub.publish(Twist())
        return False

    def _direct_drive_omni(self, position):
        """起点->线索点全向直驱: 边走边转.

        平移沿直线指向目标点(车体系分解 vx/vy), 同时角速度把车头拧到
        position[2] 指定的最终朝向, 两个动作并行。到位后回零保持, 让
        AMCL/里程计收敛再拍照。超时/正前方被挡回退 move_base。
        """
        pose = self.lookup_robot_pose()
        if pose is None:
            rospy.logerr("[ClueDirect] 取不到 map->base_footprint TF, 回退 move_base")
            return self._navigate_to_goal(position)

        gx, gy = position[0], position[1]
        target_yaw = radians(position[2])
        rospy.loginfo("[ClueDirect] 全向直驱前往 (%.2f, %.2f, %.0f°) v=%.2f m/s",
                      gx, gy, position[2], self.clue_direct_v)
        self.navigation_in_progress = True
        rate = rospy.Rate(20)
        start = rospy.Time.now()
        last_log = rospy.Time.now()
        K_ANG = self.clue_direct_yaw_gain
        MAX_LIN_V = self.clue_direct_v
        MAX_ANG_V = self.clue_direct_wz_max
        YAW_TOL = radians(self.clue_direct_yaw_tol)
        SLOW_DIST = 0.20

        try:
            while not rospy.is_shutdown():
                pose = self.lookup_robot_pose()
                if pose is None:
                    rate.sleep()
                    continue
                rx, ry, ryaw = pose
                ex = gx - rx
                ey = gy - ry
                dist = hypot(ex, ey)
                yaw_err = self._angle_norm(target_yaw - ryaw)

                if dist <= self.direct_stop_dist and abs(yaw_err) <= YAW_TOL:
                    rospy.loginfo("[ClueDirect] 已到达 (剩余%.3fm, 朝向差%.1f°)",
                                  dist, degrees(yaw_err))
                    return True

                if self.direct_timeout > 0 and (rospy.Time.now() - start).to_sec() > self.direct_timeout:
                    rospy.logwarn("[ClueDirect] 超时(%.0fs, 剩余%.2fm), 回退 move_base",
                                  self.direct_timeout, dist)
                    self.cmd_vel_pub.publish(Twist())
                    return self._navigate_to_goal(position)

                front = self._front_min_dist()
                if front < self.direct_front_stop:
                    rospy.logwarn("[ClueDirect] 正前方 %.2fm 有障碍, 停车回退 move_base", front)
                    self.cmd_vel_pub.publish(Twist())
                    return self._navigate_to_goal(position)

                # 期望车体前进方向 = 指向目标的方位角 - 当前车头
                b = self._angle_norm(atan2(ey, ex) - ryaw)
                if dist <= self.direct_stop_dist:
                    v = 0.0
                elif dist < SLOW_DIST:
                    v = max(0.06, MAX_LIN_V * (dist / SLOW_DIST))
                else:
                    v = MAX_LIN_V
                vx = v * cos(b)
                vy = v * sin(b)
                wz = max(min(K_ANG * yaw_err, MAX_ANG_V), -MAX_ANG_V)

                twist = Twist()
                twist.linear.x = vx
                twist.linear.y = vy
                twist.angular.z = wz
                self.cmd_vel_pub.publish(twist)

                if (rospy.Time.now() - last_log).to_sec() > 2.0:
                    rospy.loginfo("[ClueDirect] 剩余%.2fm 朝向差%.1f° vx=%.2f vy=%.2f wz=%.2f",
                                  dist, degrees(yaw_err), vx, vy, wz)
                    last_log = rospy.Time.now()
                rate.sleep()
        finally:
            self.cmd_vel_pub.publish(Twist())
            rospy.sleep(0.4)
            self.cmd_vel_pub.publish(Twist())
            self.navigation_in_progress = False
        return False

    # ================== 线索识别（新增核心） ==================
    def _call_clue_service(self):
        """调一次 /clue_detection，返回 (math, fruit) 或 None"""
        if self.clue_client is None:
            try:
                rospy.wait_for_service('clue_detection', timeout=rospy.Duration(5))
                self.clue_client = rospy.ServiceProxy('clue_detection', Trigger)
            except Exception as e:
                rospy.logwarn("线索识别服务不可用: %s", str(e))
                return None
        try:
            resp = self.clue_client(TriggerRequest())
        except rospy.ServiceException as e:
            rospy.logerr("线索识别服务调用异常: %s", str(e))
            return None

        txt = (resp.message or "").strip()
        rospy.loginfo("线索识别回包: success=%s message=%s", str(resp.success), txt)
        parts = txt.split(",")
        if len(parts) != 2:
            return None
        try:
            am, fc = int(parts[0]), int(parts[1])
        except ValueError:
            return None
        if am in (1, 2, 3, 4, 5) and fc in (6, 7, 8):
            return am, fc
        return None

    def _wait_ids_from_topic(self, timeout=15.0):
        """兜底：用 /detect=1 触发后等 target_id_* 话题"""
        rospy.loginfo("改用话题触发方式识别线索（/detect=1）...")
        rospy.set_param('/detect', 1)
        start = rospy.Time.now()
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if self.target_ids['rotating'] is not None and self.target_ids['moving'] is not None:
                return self.target_ids['rotating'], self.target_ids['moving']
            if (rospy.Time.now() - start).to_sec() > timeout:
                rospy.logwarn("等待靶号话题超时")
                return None
            rate.sleep()
        return None

    def acquire_targets(self):
        """三级兜底获取靶号，成功返回 True；全失败则转人工输入，不让流程硬崩"""
        while not rospy.is_shutdown():
            for attempt in range(1, self.clue_retry + 1):
                rospy.loginfo("===== 线索点识别 第 %d/%d 次 =====", attempt, self.clue_retry)
                res = self._call_clue_service()
                if res is not None:
                    self.target_ids['rotating'], self.target_ids['moving'] = res
                    rospy.loginfo("线索识别成功: 旋转靶=%d, 移动靶=%d", res[0], res[1])
                    return True
                if self.clue_client is None:
                    res = self._wait_ids_from_topic()
                    if res is not None:
                        self.target_ids['rotating'], self.target_ids['moving'] = res
                        return True
                rospy.sleep(1.0)

            if self.fallback_rotating and self.fallback_moving:
                rospy.logwarn("识别连续失败，启用兜底靶号: 旋转靶=%d, 移动靶=%d",
                              self.fallback_rotating, self.fallback_moving)
                self.target_ids['rotating'] = self.fallback_rotating
                self.target_ids['moving'] = self.fallback_moving
                return True

            # 不直接终止：转人工，最差情况手输靶号也能继续比赛
            rospy.logwarn("线索识别连续失败 %d 次（若日志里是 403 AccessDenied，就是接入点和 key 不匹配）",
                          self.clue_retry)
            self._speak("线索识别失败，请手动输入")
            try:
                line = raw_input("  [人工] 输入 旋转靶1-5,移动靶6-8（例如 3,7）；回车=重新识别；q=退出: ")
            except EOFError:
                rospy.logerr("没有终端可用（stdin 已关闭），放弃比赛")
                return False
            line = line.strip()
            if line.lower() in ('q', 'quit', 'exit'):
                rospy.logerr("人工退出比赛")
                return False
            if not line:
                continue
            pair = self._parse_pair(line)
            if pair is None:
                rospy.logwarn("输入不合法（要 1~5 的旋转靶 + 6~8 的移动靶，如 3,7）：%s", line)
                continue
            self.target_ids['rotating'], self.target_ids['moving'] = pair
            rospy.loginfo("人工指定靶号: 旋转靶=%d, 移动靶=%d", pair[0], pair[1])
            return True
        return False

    @staticmethod
    def _parse_pair(text):
        """从 '3,7' / '3 7' / '3和7' 里取出 (math, fruit)"""
        digits = [int(c) for c in text if c.isdigit()]
        if len(digits) != 2:
            return None
        am, fc = digits[0], digits[1]
        if am in (1, 2, 3, 4, 5) and fc in (6, 7, 8):
            return am, fc
        return None

    @staticmethod
    def _parse_indices(text):
        """'1,2,3' -> [1,2,3]；解析失败退回默认"""
        try:
            idx = [int(x) for x in str(text).replace('，', ',').split(',') if x.strip() != '']
        except Exception:
            idx = []
        if len(idx) < 3:
            rospy.logwarn("~shoot_indices=%s 不合法，退回 1,2,3", text)
            return [1, 2, 3]
        return idx[:3]

    @staticmethod
    def _goal_at(goals, idx, what):
        """按索引取点位，越界时报错并返回 None（不会让整个流程崩掉）"""
        if 0 <= idx < len(goals):
            g = goals[idx]
            rospy.loginfo("%s -> 点位[%d] = %s", what, idx, g)
            return g
        rospy.logerr("%s -> 点位索引 %d 越界（launch 里只有 %d 个点）", what, idx, len(goals))
        return None

    def run_competition(self, goals):
        self._wait_imu_ready(timeout=30.0, stable_time=3.0)
        self.set_initial_pose()
        rospy.sleep(0.5)

        # 阶段0：总控（唯一入口，一并控制识别开始 + 代码开始）
        #   开关在 launch: <param name="voice_start" value="true"/>
        if rospy.is_shutdown():
            return
        if not self._master_start():
            return

        try:
            # ========== 阶段0.5：去线索点拍照识别（替代原语音获取靶号） ==========
            rospy.loginfo("点位表共 %d 个：线索点=索引 %d，射击点=索引 %s",
                          len(goals), self.clue_index, self.shoot_indices)
            clue_goal = self._goal_at(goals, self.clue_index, "线索点")
            if clue_goal is not None:
                rospy.loginfo("先导航到线索点: %s", clue_goal)
                self._speak("前往线索点")
                if self._direct_drive_omni(clue_goal):
                    rospy.loginfo("已到达线索点，等 %.2fs 让车身稳定后拍照", self.clue_settle)
                    self._speak("到达线索点，开始识别")
                else:
                    rospy.logwarn("导航到线索点失败，就地识别")
                    self._speak("线索点导航失败，就地识别")
                self.cmd_vel_pub.publish(Twist())
                rospy.sleep(self.clue_settle)
            else:
                rospy.logwarn("点位表里取不到线索点，直接在起点识别")

            if not self.acquire_targets():
                rospy.logerr("没有拿到靶号，比赛终止")
                self.current_stage = "ABORT"
                return

            # 线索一出来就播靶号：播完才继续前进
            rospy.loginfo("线索结果：旋转靶AR%d / 移动靶AR%d —— 播报后前进",
                          self.target_ids['rotating'], self.target_ids['moving'])
            self._announce_targets(self.target_ids['rotating'], self.target_ids['moving'])

            # 阶段1：导航到环形靶
            rospy.loginfo("开始导航到环形靶射击位...")
            self._speak("前往环形靶")
            circular_goal = self._goal_at(goals, self.shoot_indices[0], "环形靶")
            if circular_goal is not None and self._navigate_to_goal(circular_goal):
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
            self._speak("前往旋转靶")
            rotating_goal = self._goal_at(goals, self.shoot_indices[1], "旋转靶")
            if rotating_goal is not None and self._navigate_to_goal(rotating_goal):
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
            self._speak("前往移动靶")
            moving_goal = self._goal_at(goals, self.shoot_indices[2], "移动靶")
            if moving_goal is not None and self._navigate_to_goal(moving_goal):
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
            self._speak("前往终点")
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
            self._say_end()

        except KeyboardInterrupt:
            self.move_base.cancel_all_goals()
            self.cmd_vel_pub.publish(Twist())
            rospy.loginfo("比赛被人工终止")


if __name__ == "__main__":
    rospy.init_node('shooting_competition_clue')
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
        competition = ShootingCompetitionClue()
        competition.run_competition(goals)
    except rospy.ROSInterruptException:
        rospy.loginfo("比赛主控节点已正常关闭")
