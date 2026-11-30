#!/home/abot/anaconda3/bin/python3
# -*- coding: utf-8 -*-
"""
clue_identify.py —— 线索点识别节点（替代语音获取靶号）

比赛流程改造点
  原来：开局喊话 -> voice_parser.py 解析语音里的两个数字 -> 发布靶号
  现在：开局拍一张线索点照片 -> 视觉大模型识别 -> 发布靶号

线索图规则（与 identify.py 一致）
  上方：小学数学应用题  -> 答案 1~5  = 旋转靶 target_id_rotating
  下方：水果照片        -> 榴莲=6 / 杨桃=7 / 山竹=8 = 移动靶 target_id_moving
  识别不到 -> 0（0 视为无效，主控会重试）

对外接口
  1) 服务（推荐）：rosservice call /clue_detection "{}"
        触发一次识别，返回 message="math,fruit" 例如 "3,7"
        success=False 表示本次识别失败，message 里仍是上一次的有效缓存
  2) 话题：/clue_result (std_msgs/String) 每次识别后发布 "math,fruit"
  3) 参数触发：rosparam set /detect 1
        与 identify.py 相同的老用法，识别完自动复位为 255
  4) 发布结果话题：/target_id_rotating  /target_id_moving (std_msgs/Int32)
        与 shoot_2025_new.py 订阅的话题同名，可直接替换 voice_parser.py

运行
  rosrun abot_vlm clue_identify.py
  或 roslaunch robot_slam clue_shoot_2025.launch（已包含本节点）

可调参数
  ~model         默认 ep-20260929235523-b5gmc（火山方舟视觉接入点）
  ~api_key       默认取 API_KEY.py 的 CLUE_KEY，为空则退回 YI_KEY
  ~base_url      默认 https://ark.cn-beijing.volces.com/api/v3
  ~image_topic   默认 /usb_cam/image_raw
  ~trigger_param 默认 /detect
  ~retry         默认 3
  ~timeout       单次请求超时秒数，默认 30
  ~save_debug    默认 false，true 时把识别用的图存到 ~/.ros/clue_last.jpg
"""
import base64
import json
import os
import re
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image as ROSImage
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger, TriggerResponse

import openai

try:
    from API_KEY import YI_KEY
except Exception:                                    # 兼容 key 文件缺失的情况
    YI_KEY = ""
try:
    from API_KEY import CLUE_KEY
except Exception:
    CLUE_KEY = ""

NEW_API = hasattr(openai, "OpenAI")                  # openai 1.x -> True, 0.x -> False
ARK_BASE = "https://ark.cn-beijing.volces.com/api/v3"
DEFAULT_MODEL = "ep-20260929235523-b5gmc"
OPENAI_CLIENTS = {}
OPENAI_CLIENTS_LOCK = threading.Lock()
ONNX_SESSIONS = {}
ONNX_SESSIONS_LOCK = threading.Lock()
OCR_ENGINE = [None]
OCR_ENGINE_LOCK = threading.Lock()

MATH_RANGE = (1, 2, 3, 4, 5)                         # 旋转靶
FRUIT_CODES = (6, 7, 8)   # 移动靶：榴莲/杨桃/山竹
# 水果名 -> 移动靶编号（榴莲=6 / 杨桃=7 / 山竹=8），只认这三个
FRUIT_NAME_TO_CODE = {
    u"榴莲": 6,
    u"杨桃": 7,
    u"山竹": 8,
}

PROMPT_NAME = (
    "图片分为上下两部分：上方是小学数学应用题，下方是水果照片。\n"
    "任务1：识别上方数学题并计算答案，答案必须在1~5之间；无数学题则math_ans=0。\n"
    "任务2：说出下方水果的名字，只能是下面四个之一：榴莲 / 杨桃 / 山竹 / 其他。\n"
    "  外观特征（务必按形状判断，不要猜）：\n"
    "    榴莲：体型最大，外壳密布粗大的三角尖刺，绿褐或黄褐色；\n"
    "    杨桃：黄色或黄绿色，五棱长条，横切面是五角星；\n"
    "    山竹：拳头大小、深紫红发黑的圆果，光滑无刺，顶部常有绿色果蒂；\n"
    "    其他：以上都不是。\n"
    "   看不清或拿不准时一律写 其他，不要勉强选一个。\n"
    "要求：只输出一行JSON，不要任何解释、换行、多余文字，格式严格如下：\n"
    '{"math_ans":数字,"fruit":"榴莲|杨桃|山竹|其他"}'
)

# 老模式：模型直接给 6/7/8（~fruit_by_name=false 时用）
PROMPT_CODE = (
    "图片分为上下两部分：上方是小学数学应用题，下方是水果照片。\n"
    "任务1：识别上方数学题并计算答案，答案必须在1~5之间；无数学题则math_ans=0。\n"
    "任务2：识别下方水果，编码规则：榴莲=6，杨桃=7，山竹=8；没有这三种水果则fruit_code=0。\n"
    "要求：只输出一行JSON，不要任何解释、换行、多余文字，格式严格如下：\n"
    '{"math_ans":数字,"fruit_code":数字}'
)


def _to_bool(v):
    """launch 里 value="false" 是字符串，bool("false") 会变 True"""
    if isinstance(v, str):
        return v.strip().lower() in ("1", "true", "yes", "on")
    return bool(v)


IMG = [None]          # 最近一帧 bgr
IMG_TS = [0.0]        # 最近一帧时间戳
CACHE = [0, 0]        # [math_ans, fruit_code]
BUSY = [False]


# --------------------------------------------------------------------------- #
# 基础工具
# --------------------------------------------------------------------------- #
def imgmsg_to_cv2(msg):
    dtype = np.dtype("uint8").newbyteorder('>' if msg.is_bigendian else '<')
    img = np.ndarray(shape=(msg.height, msg.width, 3), dtype=dtype, buffer=msg.data)
    if msg.is_bigendian == (sys.byteorder == 'little'):
        img = img.byteswap().newbyteorder()
    if msg.encoding == "rgb8":
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    elif msg.encoding == "mono8":
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    elif msg.encoding != "bgr8":
        rospy.logerr_throttle(10.0, "不支持的图像编码: %s", msg.encoding)
        return None
    return img.copy()


def on_image(msg):
    try:
        img = imgmsg_to_cv2(msg)
        if img is not None:
            IMG[0] = img
            IMG_TS[0] = time.time()
    except Exception as e:
        rospy.logerr_throttle(5.0, "图像转换失败: %s", e)


def parse_json(text):
    if not text:
        return None
    m = re.search(r"\{[^{}]*\}", text, re.S)
    if not m:
        return None
    try:
        return json.loads(m.group(0))
    except Exception:
        return None


def _api_key():
    key = rospy.get_param("~api_key", "") or os.environ.get("ARK_API_KEY", "") or CLUE_KEY or YI_KEY
    return key.strip()


def _openai_client(key, base):
    """复用同一凭据与服务地址对应的 OpenAI 客户端。"""
    cache_key = (key, base)
    with OPENAI_CLIENTS_LOCK:
        client = OPENAI_CLIENTS.get(cache_key)
        if client is None:
            client = openai.OpenAI(api_key=key, base_url=base)
            OPENAI_CLIENTS[cache_key] = client
        return client


def _chat_completion(model, messages, timeout, key, base, reasoning_effort=None):
    extra = {}
    if reasoning_effort is not None:
        extra["reasoning_effort"] = reasoning_effort
    if NEW_API:
        return _openai_client(key, base).chat.completions.create(
            model=model, messages=messages, timeout=timeout, **extra)
    openai.api_key = key
    openai.api_base = base
    return openai.ChatCompletion.create(
        model=model, messages=messages, request_timeout=timeout, **extra)


def vision_api(img):
    """调一次视觉大模型，返回 (math_ans, fruit_code)；失败返回 (0, 0)"""
    model = rospy.get_param("~model", DEFAULT_MODEL)
    base = rospy.get_param("~base_url", ARK_BASE)
    timeout = float(rospy.get_param("~timeout", 10))
    retry = max(1, int(rospy.get_param("~retry", 2)))
    key = _api_key()
    if not key:
        rospy.logerr("没有可用的 API Key（~api_key / ARK_API_KEY / API_KEY.py）")
        return 0, 0

    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        rospy.logerr("图像 JPEG 编码失败")
        return 0, 0
    image_url = "data:image/jpeg;base64," + base64.b64encode(buf.tobytes()).decode()

    if rospy.get_param("~save_debug", False):
        try:
            p = os.path.expanduser("~/.ros/clue_last.jpg")
            cv2.imwrite(p, img)
            rospy.loginfo("调试图已存: %s", p)
        except Exception:
            pass

    use_name = _to_bool(rospy.get_param("~fruit_by_name", True))
    prompt = PROMPT_NAME if use_name else PROMPT_CODE

    msg = [{"role": "user", "content": [
        {"type": "text", "text": prompt},
        {"type": "image_url", "image_url": image_url}]}]

    for i in range(retry):
        try:
            resp = _chat_completion(model, msg, timeout, key, base)
            txt = resp.choices[0].message.content
        except Exception as e:
            err = str(e)
            rospy.logerr("视觉API第 %d/%d 次失败: %s", i + 1, retry, err[:300])
            if ("403" in err or "AccessDenied" in err or "401" in err or "Unauthorized" in err) and i == 0:
                rospy.logerr("↑ 这是「接入点与 API Key 不匹配」：端点 %s 需要用同账号的 key。"
                             "请在 API_KEY.py 填 CLUE_KEY，或 rosparam set /clue_identify/api_key <key> 后重试。", model)
            if i + 1 < retry:
                time.sleep(0.2)
            continue

        rospy.loginfo("模型回话: %s", (txt or "").strip()[:200])
        d = parse_json(txt)
        if d is None:
            rospy.logwarn("回话无合法 JSON，重试 %d/%d", i + 1, retry)
            if i + 1 < retry:
                time.sleep(0.2)
            continue
        try:
            am = int(d.get("math_ans", 0))
        except Exception:
            rospy.logwarn("数学答案解析失败: %s", d)
            if i + 1 < retry:
                time.sleep(0.2)
            continue

        # 水果：模型报名字 -> 本地映射编号；老格式 fruit_code 也兼容
        name = (d.get("fruit") or u"").strip()
        if name:
            fc = FRUIT_NAME_TO_CODE.get(name, 0)
            if not fc:          # 模型可能回“榴莲（带刺）”这类，做包含匹配
                for k, v in FRUIT_NAME_TO_CODE.items():
                    if k in name:
                        fc = v
                        break
            rospy.loginfo("水果识别: %s -> 编号 %d", name, fc)
        else:
            try:
                fc = int(d.get("fruit_code", 0))
            except Exception:
                fc = 0
            rospy.loginfo("水果识别(旧格式 fruit_code): %d", fc)
        if am not in (0,) + MATH_RANGE or fc not in (0,) + FRUIT_CODES:
            rospy.logwarn("超范围 math=%s fruit=%s，重试 %d/%d", am, fc, i + 1, retry)
            if i + 1 < retry:
                time.sleep(0.2)
            continue
        return am, fc

    rospy.logerr("重试 %d 次仍失败，返回 0,0", retry)
    return 0, 0


def _fruit_onnx_session(model_path):
    """按模型路径缓存 ONNX Runtime 会话。"""
    with ONNX_SESSIONS_LOCK:
        session = ONNX_SESSIONS.get(model_path)
        if session is None:
            import onnxruntime as ort
            session = ort.InferenceSession(
                model_path, providers=["CPUExecutionProvider"])
            ONNX_SESSIONS[model_path] = session
        return session


def _recognize_local_fruit(img):
    """识别图像中的三种目标水果，未命中时返回 None。"""
    if not _to_bool(rospy.get_param("~use_local_fruit", True)):
        return None
    model_path = rospy.get_param("~fruit_model_path", "")
    if not model_path or not os.path.isfile(model_path):
        rospy.logwarn_throttle(30.0, "本地水果模型不可用: %s", model_path or "未配置")
        return None

    try:
        session = _fruit_onnx_session(model_path)
        h, w = img.shape[:2]
        fruit_top_ratio = float(rospy.get_param("~fruit_top_ratio", 0.0))
        crop = img if fruit_top_ratio <= 0.0 else img[int(h * fruit_top_ratio):, :]
        if crop.size == 0:
            return None
        rgb = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)
        rgb = cv2.resize(rgb, (224, 224), interpolation=cv2.INTER_LINEAR)
        tensor = rgb.astype(np.float32) / 255.0
        tensor = (tensor - np.asarray([0.485, 0.456, 0.406], dtype=np.float32))
        tensor = tensor / np.asarray([0.229, 0.224, 0.225], dtype=np.float32)
        tensor = np.transpose(tensor, (2, 0, 1))[np.newaxis, ...]
        logits = session.run(None, {"input": tensor})[0][0]
        shifted = logits - np.max(logits)
        probs = np.exp(shifted) / np.sum(np.exp(shifted))
        class_id = int(np.argmax(probs))
        confidence = float(probs[class_id])
        threshold = float(rospy.get_param("~fruit_conf_thresh", 0.70))
        if class_id not in (0, 1, 2) or confidence < threshold:
            rospy.loginfo("本地水果未命中: class=%d confidence=%.3f", class_id, confidence)
            return None
        code = (6, 7, 8)[class_id]
        rospy.loginfo("本地水果识别: class=%d confidence=%.3f 编码=%d",
                      class_id, confidence, code)
        return code
    except ImportError as e:
        rospy.logwarn_throttle(30.0, "本地水果识别缺少 onnxruntime: %s", e)
    except Exception as e:
        rospy.logwarn("本地水果识别失败，将使用视觉模型补齐: %s", str(e)[:200])
    return None


def _text_model_answer(text):
    """只把 OCR 题面文本发送给轻量文本模型，成功返回 1~5，否则 None。"""
    key = _api_key()
    if not key:
        rospy.logwarn_throttle(30.0, "文本题面识别缺少 API Key")
        return None
    text_model = rospy.get_param("~text_model", "")
    model = text_model or rospy.get_param("~model", DEFAULT_MODEL)
    base = rospy.get_param("~base_url", ARK_BASE)
    timeout = float(rospy.get_param("~timeout", 10))
    retry = max(1, int(rospy.get_param("~retry", 2)))
    messages = [{"role": "user", "content": (
        "计算下面小学数学应用题，只输出 JSON：{\"math_ans\": 数字}。"
        "答案必须是 1 到 5 的整数；无法确定时输出 {\"math_ans\": 0}。\n题目：" + text)}]
    for i in range(retry):
        try:
            resp = _chat_completion(
                model, messages, timeout, key, base,
                reasoning_effort="none" if text_model else None)
            txt = resp.choices[0].message.content
            parsed = parse_json(txt)
            answer = int(parsed.get("math_ans", 0)) if parsed is not None else 0
            if answer in MATH_RANGE:
                rospy.loginfo("OCR 纯文本识别答案=%d", answer)
                return answer
            rospy.logwarn("文本模型未返回有效答案: %s", (txt or "")[:160])
        except Exception as e:
            rospy.logwarn("文本模型第 %d/%d 次失败: %s", i + 1, retry, str(e)[:200])
        if i + 1 < retry:
            time.sleep(0.2)
    return None


def _rapid_ocr_engine():
    """按需创建并复用关闭方向分类器的 RapidOCR 实例。"""
    from rapidocr_onnxruntime import RapidOCR
    with OCR_ENGINE_LOCK:
        if OCR_ENGINE[0] is None:
            OCR_ENGINE[0] = RapidOCR(use_cls=False)
        return OCR_ENGINE[0]


def _recognize_ocr_text(img):
    """识别题面文本，结果仅以纯文本发给文本模型。"""
    if not _to_bool(rospy.get_param("~use_ocr_text_llm", True)):
        return None
    try:
        engine = _rapid_ocr_engine()
    except ImportError as e:
        rospy.logwarn_throttle(30.0, "题面 OCR 缺少 rapidocr_onnxruntime: %s", e)
        return None
    try:
        h = img.shape[0]
        split_ratio = float(rospy.get_param("~split_ratio", 1.0))
        crop = img if split_ratio >= 1.0 else img[:int(h * split_ratio), :]
        if crop.size == 0:
            return None
        ocr_start = time.perf_counter()
        results, _elapsed = engine(crop, use_cls=False)
        ocr_elapsed = time.perf_counter() - ocr_start
        text = "".join(str(item[1]) for item in (results or []) if len(item) > 1)
        text = " ".join(text.split())
        rospy.loginfo("OCR 题面(%.2fs): %s", ocr_elapsed, text[:160] or "（无文字）")
        if len(text) < 4:
            rospy.loginfo("OCR 题面字符不足 4 个，改用视觉模型补齐")
            return None
        return _text_model_answer(text)
    except Exception as e:
        rospy.logwarn("OCR 题面识别失败，将使用视觉模型补齐: %s", str(e)[:200])
        return None


def _warmup_models():
    """节点启动时预加载并预跑本地模型，失败不阻止 ROS 节点启动。"""
    zero_img = np.zeros((480, 640, 3), dtype=np.uint8)

    if _to_bool(rospy.get_param("~use_local_fruit", True)):
        model_path = rospy.get_param("~fruit_model_path", "")
        try:
            if not model_path:
                raise ValueError("未配置 ~fruit_model_path")
            session = _fruit_onnx_session(model_path)
            zero_tensor = np.zeros((1, 3, 224, 224), dtype=np.float32)
            start = time.perf_counter()
            session.run(None, {"input": zero_tensor})
            rospy.loginfo("水果 ONNX 预热完成(%.2fs)", time.perf_counter() - start)
        except Exception as e:
            rospy.logwarn("水果 ONNX 预热失败，节点继续启动: %s", str(e)[:200])

    if _to_bool(rospy.get_param("~use_ocr_text_llm", True)):
        try:
            engine = _rapid_ocr_engine()
            start = time.perf_counter()
            engine(zero_img, use_cls=False)
            rospy.loginfo("RapidOCR 预热完成(%.2fs)", time.perf_counter() - start)
        except Exception as e:
            rospy.logwarn("RapidOCR 预热失败，节点继续启动: %s", str(e)[:200])


def recognize_hybrid(img):
    """并行执行本地水果和 OCR 文本分支，只将缺失字段交给视觉模型补齐。"""
    with ThreadPoolExecutor(max_workers=2) as pool:
        fruit_future = pool.submit(_recognize_local_fruit, img)
        math_future = pool.submit(_recognize_ocr_text, img)
        fruit = fruit_future.result()
        math = math_future.result()
    if fruit is None or math is None:
        visual_math, visual_fruit = vision_api(img)
        if math is None:
            math = visual_math if visual_math in MATH_RANGE else 0
        if fruit is None:
            fruit = visual_fruit if visual_fruit in FRUIT_CODES else 0
    return math or 0, fruit or 0


# --------------------------------------------------------------------------- #
# 识别入口（服务 / 参数触发共用）
# --------------------------------------------------------------------------- #
PUB_ROT = [None]
PUB_MOV = [None]
PUB_STR = [None]


def recognize_once(wait_frame=3.0):
    """取最新帧识别一次，成功返回 (math, fruit)，失败返回 None"""
    t_end = time.time() + wait_frame
    while IMG[0] is None and time.time() < t_end and not rospy.is_shutdown():
        rospy.sleep(0.1)
    if IMG[0] is None:
        rospy.logwarn("还没收到图像（等 %s）", rospy.get_param("~image_topic", "/usb_cam/image_raw"))
        return None

    t0 = time.time()
    am, fc = recognize_hybrid(IMG[0])
    rospy.loginfo("识别完成(%.2fs): 数学答案=%d 水果编码=%d", time.time() - t0, am, fc)

    if am in MATH_RANGE and fc in FRUIT_CODES:
        CACHE[0], CACHE[1] = am, fc
        PUB_ROT[0].publish(Int32(am))
        PUB_MOV[0].publish(Int32(fc))
        PUB_STR[0].publish(String("%d,%d" % (am, fc)))
        rospy.loginfo("已发布靶号: 旋转靶=%d  移动靶=%d", am, fc)
        return am, fc
    rospy.logwarn("本次结果无效(math=%d fruit=%d)，不发布靶号", am, fc)
    return None


def handle_clue(req):
    if BUSY[0]:
        return TriggerResponse(success=True, message="%d,%d" % (CACHE[0], CACHE[1]))
    BUSY[0] = True
    try:
        res = recognize_once()
    finally:
        BUSY[0] = False
    if res is None:
        return TriggerResponse(success=False, message="%d,%d" % (CACHE[0], CACHE[1]))
    return TriggerResponse(success=True, message="%d,%d" % res)


def handle_check(req):
    """预检：只发一次纯文本请求，验证 endpoint 与 key 是否匹配（不花图片 token）"""
    model = rospy.get_param("~model", DEFAULT_MODEL)
    base = rospy.get_param("~base_url", ARK_BASE)
    key = _api_key()
    if not key:
        return TriggerResponse(success=False, message="没有 API Key")
    try:
        if NEW_API:
            resp = _chat_completion(
                model,
                [{"role": "user", "content": "回复两个字：正常"}],
                20, key, base)
        else:
            openai.api_key = key
            openai.api_base = base
            resp = openai.ChatCompletion.create(
                model=model,
                messages=[{"role": "user", "content": "回复两个字：正常"}],
                request_timeout=20)
        return TriggerResponse(success=True, message="OK: %s" % resp.choices[0].message.content.strip()[:40])
    except Exception as e:
        return TriggerResponse(success=False, message="FAIL: %s" % str(e)[:200])


def poll_trigger(_evt=None):
    """0.2s 轮询 /detect：设 1 就识别一次，然后复位 255（与 identify.py 兼容）"""
    trig = rospy.get_param("~trigger_param", "/detect")
    try:
        if int(rospy.get_param(trig, 255)) != 1:
            return
    except Exception:
        return
    if BUSY[0]:
        return
    BUSY[0] = True
    try:
        rospy.set_param(trig, 255)
        rospy.loginfo("收到 /detect 触发，开始识别线索点...")
        recognize_once()
    finally:
        BUSY[0] = False


def main():
    rospy.init_node("clue_identify")
    topic = rospy.get_param("~image_topic", "/usb_cam/image_raw")
    trig = rospy.get_param("~trigger_param", "/detect")
    model = rospy.get_param("~model", DEFAULT_MODEL)
    _warmup_models()

    PUB_ROT[0] = rospy.Publisher("target_id_rotating", Int32, queue_size=5)
    PUB_MOV[0] = rospy.Publisher("target_id_moving", Int32, queue_size=5)
    PUB_STR[0] = rospy.Publisher("/clue_result", String, queue_size=5)

    rospy.Subscriber(topic, ROSImage, on_image, queue_size=1)
    rospy.Service("clue_detection", Trigger, handle_clue)
    rospy.Service("clue_check", Trigger, handle_check)
    rospy.set_param(trig, 255)
    rospy.Timer(rospy.Duration(0.2), poll_trigger)

    rospy.loginfo("线索点识别服务已启动")
    rospy.loginfo("  模型=%s", model)
    rospy.loginfo("  图像=%s  触发=%s=1  服务=/clue_detection  /clue_check(只验key)", topic, trig)
    rospy.loginfo("  key=%s", ("有" if _api_key() else "缺失"))
    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
