#!/usr/bin/env python3
"""ROS 2 port of the clue classifier: ONNX fruit, RapidOCR math, and Doubao fallback."""

import base64
import json
import os
import re
import threading
import time
from pathlib import Path

import cv2
cv2.setNumThreads(2)
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger

from illumination import preprocess_illumination


FRUIT_CODES = {"榴莲": 6, "杨桃": 7, "山竹": 8}
FINALS_SCENE_CODES = {
    "火焰": 6, "篝火": 6, "火": 6, "水源": 7, "溪流": 7, "河流": 7, "水": 7,
    "山坡": 8, "草坡": 8, "山地": 8, "草地": 8, "山": 8,
}
CLASS_TO_TARGET = (6, 7, 8)
ARK_BASE = "https://ark.cn-beijing.volces.com/api/v3"


def parse_json(text):
    match = re.search(r"\{[^{}]*\}", text or "", re.S)
    if not match:
        return None
    try:
        return json.loads(match.group(0))
    except json.JSONDecodeError:
        return None


class ClueDetectionNode(Node):
    def __init__(self):
        super().__init__("shoot_clue_detection")
        share = Path(get_package_share_directory("shoot_vision_ros2"))
        default_fruit_model_path = share / "models" / "fruit_cls.onnx"
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("clue_mode", os.environ.get("CLUE_MODE", "finals"))
        use_sim_time = bool(self.get_parameter("use_sim_time").value)
        env_undistort = os.environ.get("CAMERA_UNDISTORT", "0").strip().lower() in (
            "1", "true", "yes", "on"
        )
        self.declare_parameter("undistort_image", True if use_sim_time else env_undistort)
        self.declare_parameter("fruit_model_path", str(share / "models" / "fruit_cls.onnx"))
        self.declare_parameter("confidence_threshold", 0.80)
        self.declare_parameter("api_timeout", 4.0)
        self.declare_parameter("api_retry", 1)
        self.declare_parameter("illumination_preprocess", True)
        self.declare_parameter("illumination_clip_limit", 2.0)
        self.declare_parameter("illumination_grid_size", 8)
        self.declare_parameter("illumination_target_luma", 128.0)
        self.bridge = CvBridge()
        self.frame_message = None
        self.frame_received_monotonic = 0.0
        self.frame_lock = threading.Lock()
        self._image_cb_group = MutuallyExclusiveCallbackGroup()
        self._service_cb_group = MutuallyExclusiveCallbackGroup()
        self.undistort_image = bool(self.get_parameter("undistort_image").value)
        self.camera_matrix = None
        self.distortion = None
        self.undistort_size = None
        self.undistort_map1 = None
        self.undistort_map2 = None
        self.session = None
        self.ocr = None
        self.last_ocr_text = ""
        self.last_ocr_min_score = 0.0
        self.last_fruit_confidence = 0.0
        self.client = None
        self.model_path = Path(str(self.get_parameter("fruit_model_path").value))
        clue_mode = str(self.get_parameter("clue_mode").value).strip().lower()
        if clue_mode not in ("finals", "fruit"):
            self.get_logger().warning("Invalid clue_mode={!r}; using finals".format(clue_mode))
            clue_mode = "finals"
        self.clue_mode = clue_mode
        if self.clue_mode == "finals" and self.model_path == default_fruit_model_path:
            self.model_path = share / "models" / "finals_scene_cls.onnx"
        self.confidence_threshold = float(self.get_parameter("confidence_threshold").value)
        self.api_timeout = float(self.get_parameter("api_timeout").value)
        self.api_retry = max(1, int(self.get_parameter("api_retry").value))
        self.disable_thinking = os.environ.get("DOUBAO_DISABLE_THINKING", "1").strip() != "0"
        self.illumination_enabled = bool(self.get_parameter("illumination_preprocess").value)
        clip_limit = float(self.get_parameter("illumination_clip_limit").value)
        grid_size = int(self.get_parameter("illumination_grid_size").value)
        if clip_limit <= 0.0 or grid_size < 2:
            raise ValueError("illumination_clip_limit and illumination_grid_size must be positive")
        self.illumination_target_luma = float(self.get_parameter("illumination_target_luma").value)
        self.illumination_clahe = cv2.createCLAHE(
            clipLimit=clip_limit, tileGridSize=(grid_size, grid_size)
        )
        self.create_subscription(
            Image,
            str(self.get_parameter("image_topic").value),
            self.image_callback,
            qos_profile_sensor_data,
            callback_group=self._image_cb_group,
        )
        self.create_subscription(
            CameraInfo,
            str(self.get_parameter("camera_info_topic").value),
            self.camera_info_callback,
            qos_profile_sensor_data,
        )
        self.service = self.create_service(
            Trigger,
            "/clue_detection",
            self.detect_clue,
            callback_group=self._service_cb_group,
        )
        self._warmup()
        self.get_logger().info(
            "/clue_detection ready; clue_mode={} model_path={}".format(
                self.clue_mode, self.model_path
            )
        )

    def image_callback(self, message):
        with self.frame_lock:
            self.frame_message = message
            self.frame_received_monotonic = time.monotonic()

    def camera_info_callback(self, message):
        if len(message.k) != 9 or message.k[0] <= 0.0:
            return
        self.camera_matrix = np.asarray(message.k, dtype=np.float64).reshape(3, 3)
        self.distortion = np.asarray(message.d, dtype=np.float64)
        self.undistort_size = None
        self.undistort_map1 = self.undistort_map2 = None
        if self.undistort_image and np.any(self.distortion) and message.width > 0 and message.height > 0:
            size = (int(message.width), int(message.height))
            new_matrix, _roi = cv2.getOptimalNewCameraMatrix(
                self.camera_matrix, self.distortion, size, 0, size,
            )
            self.undistort_map1, self.undistort_map2 = cv2.initUndistortRectifyMap(
                self.camera_matrix, self.distortion, None, new_matrix,
                size, cv2.CV_16SC2,
            )
            self.undistort_size = size

    def _undistort(self, image):
        height, width = image.shape[:2]
        if not self.undistort_image or self.camera_matrix is None or self.distortion is None or not np.any(self.distortion):
            return image
        size = (width, height)
        if self.undistort_size != size:
            new_matrix, _roi = cv2.getOptimalNewCameraMatrix(
                self.camera_matrix, self.distortion, size, 0, size,
            )
            self.undistort_map1, self.undistort_map2 = cv2.initUndistortRectifyMap(
                self.camera_matrix, self.distortion, None, new_matrix,
                size, cv2.CV_16SC2,
            )
            self.undistort_size = size
        return cv2.remap(image, self.undistort_map1, self.undistort_map2, cv2.INTER_LINEAR)

    def _load_onnx(self):
        if self.session is None:
            import onnxruntime as ort
            sess_options = ort.SessionOptions()
            sess_options.intra_op_num_threads = 2
            sess_options.inter_op_num_threads = 1
            self.session = ort.InferenceSession(
                str(self.model_path),
                sess_options=sess_options,
                providers=["CPUExecutionProvider"],
            )
        return self.session

    @staticmethod
    def _fruit_tensor(image):
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        rgb = cv2.resize(rgb, (224, 224), interpolation=cv2.INTER_LINEAR)
        tensor = rgb.astype(np.float32) / 255.0
        tensor = (tensor - np.asarray([0.485, 0.456, 0.406], dtype=np.float32))
        tensor = tensor / np.asarray([0.229, 0.224, 0.225], dtype=np.float32)
        return np.transpose(tensor, (2, 0, 1))[np.newaxis, ...]

    def _fruit_code(self, image):
        if not self.model_path.is_file():
            raise FileNotFoundError("fruit ONNX model is missing: {}".format(self.model_path))
        height, width = image.shape[:2]
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        board_thresh = max(135, min(200, int(np.percentile(gray, 80))))
        mask = cv2.morphologyEx(cv2.threshold(gray, board_thresh, 255, cv2.THRESH_BINARY)[1],
                                cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7)))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        boxes = [cv2.boundingRect(c) for c in contours if cv2.contourArea(c) > 500]
        boxes = [b for b in boxes if b[2] >= 80 and b[3] >= 100 and b[2] < width * .8
                 and b[3] / b[2] > .75 and b[0] > 5 and b[1] > 5
                 and b[0] + b[2] < width - 5 and b[1] + b[3] < height - 5]
        if boxes:
            x, y, w, h = max(boxes, key=lambda b: b[2] * b[3])
            image = image[y:y+h, x:x+w]
            self.get_logger().info("Fruit inference on complete board crop {}".format((x, y, w, h)))
        tensor = self._fruit_tensor(image)
        inference_start = time.perf_counter()
        logits = self._load_onnx().run(None, {"input": tensor})[0][0]
        self.get_logger().info("TIMING fruit_onnx_ms={:.2f}".format((time.perf_counter() - inference_start) * 1000.0))
        shifted = logits - np.max(logits)
        probabilities = np.exp(shifted) / np.sum(np.exp(shifted))
        class_id = int(np.argmax(probabilities))
        confidence = float(probabilities[class_id])
        self.last_fruit_confidence = confidence
        if class_id not in range(3) or confidence < self.confidence_threshold:
            self.get_logger().warning(
                "Local fruit model has no confident match (class={}, confidence={:.3f})".format(
                    class_id, confidence
                )
            )
            return None
        code = CLASS_TO_TARGET[class_id]
        self.get_logger().info("ONNX fruit target={} confidence={:.3f}".format(code, confidence))
        return code

    def _load_ocr(self):
        if self.ocr is None:
            from rapidocr_onnxruntime import RapidOCR
            try:
                self.ocr = RapidOCR(
                    use_cls=False,
                    text_score=0.5,
                    det_limit_side_len=736,
                    det_limit_type="max",
                    rec_batch_num=8,
                    intra_op_num_threads=2,
                    inter_op_num_threads=1,
                )
            except TypeError:
                self.ocr = RapidOCR(use_cls=False)
        return self.ocr

    def _api_key(self):
        return os.environ.get("DOUBAO_API_KEY") or os.environ.get("ARK_API_KEY")

    def _openai_client(self):
        if self.client is None:
            from openai import OpenAI
            self.client = OpenAI(
                api_key=self._api_key(),
                base_url=(os.environ.get("DOUBAO_BASE_URL") or "").strip() or ARK_BASE,
                timeout=self.api_timeout,
                max_retries=0,
            )
        return self.client

    def _ask_doubao(self, prompt, image=None):
        key = self._api_key()
        model = os.environ.get("DOUBAO_MODEL") or os.environ.get("DOUBAO_ENDPOINT_ID")
        if not key or not model:
            return None
        content = [{"type": "text", "text": prompt}]
        if image is not None:
            ok, buffer = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])
            if not ok:
                raise RuntimeError("Could not JPEG-encode the clue frame")
            data_url = "data:image/jpeg;base64," + base64.b64encode(buffer.tobytes()).decode("ascii")
            content.append({"type": "image_url", "image_url": {"url": data_url}})
        for attempt in range(self.api_retry):
            try:
                request = {
                    "model": model,
                    "messages": [{"role": "user", "content": content}],
                }
                client = self._openai_client()
                if self.disable_thinking:
                    try:
                        response = client.chat.completions.create(
                            **request,
                            extra_body={"thinking": {"type": "disabled"}},
                        )
                    except Exception as error:
                        error_mentions_thinking = "thinking" in str(error).lower()
                        is_bad_request = (
                            getattr(error, "status_code", None) == 400
                            or type(error).__name__ == "BadRequestError"
                        )
                        if not error_mentions_thinking or not is_bad_request:
                            raise
                        self.disable_thinking = False
                        response = client.chat.completions.create(**request)
                else:
                    response = client.chat.completions.create(**request)
                raw_response = response.choices[0].message.content
                result = parse_json(raw_response)
                if result is not None:
                    return result
                raw_excerpt = str(raw_response or "").replace("\r", " ").replace("\n", " ")[:200]
                self.get_logger().warning(
                    "Doubao response did not contain a JSON object; raw={!r}".format(
                        raw_excerpt
                    )
                )
            except Exception as error:
                self.get_logger().warning(
                    "Doubao attempt {}/{} failed: {}".format(attempt + 1, self.api_retry, error)
                )
                if attempt + 1 < self.api_retry:
                    time.sleep(0.2)
        return None

    @staticmethod
    def _math_answer(text):
        result = re.search(r'"math_ans"\s*:\s*(\d+)', text or "")
        if result:
            value = int(result.group(1))
            return value if value in range(1, 6) else None
        return None

    def _recognize_math(self, image):
        start = time.perf_counter()
        ocr_ms = 0.0
        doubao_text_ms = 0.0
        ocr = self._load_ocr()

        def read_text(frame):
            nonlocal ocr_ms
            ocr_start = time.perf_counter()
            result, _ = ocr(frame, use_cls=False)
            ocr_ms += (time.perf_counter() - ocr_start) * 1000.0
            scores = []
            for item in (result or []):
                if len(item) > 2:
                    try:
                        scores.append(float(item[2]))
                    except (TypeError, ValueError):
                        pass
            self.last_ocr_min_score = min(scores) if scores else 0.0
            return " ".join(" ".join(str(item[1]) for item in (result or []) if len(item) > 1).split())

        def local_answer(text):
            text = re.sub(r"\s+", "", text or "")
            chinese_digits = {
                "零": 0, "〇": 0, "一": 1, "二": 2, "两": 2, "俩": 2,
                "三": 3, "四": 4, "五": 5, "六": 6, "七": 7, "八": 8, "九": 9,
            }

            def replace_chinese_number(match):
                number = match.group(0)
                if number == "一" and match.string[match.end():].startswith(("共", "样")):
                    return number
                if "十" not in number:
                    return str(chinese_digits[number]) if number in chinese_digits else number
                tens, ones = number.split("十", 1)
                if "十" in ones or (tens and tens not in chinese_digits) or (ones and ones not in chinese_digits):
                    return number
                tens_value = chinese_digits[tens] if tens else 1
                ones_value = chinese_digits[ones] if ones else 0
                return str(tens_value * 10 + ones_value)

            text = re.sub(r"[零〇一二两俩三四五六七八九十]+", replace_chinese_number, text)
            expression = re.search(
                r"(?<![\d+\-*/×÷])(\d{1,2})\s*([+\-*/×÷])\s*(\d{1,2})(?![\d+\-*/×÷])",
                text,
            )
            if expression:
                first_value = int(expression.group(1))
                second_value = int(expression.group(3))
                operator = expression.group(2)
                if operator == "+":
                    result = first_value + second_value
                elif operator == "-":
                    result = first_value - second_value
                elif operator in ("*", "×"):
                    result = first_value * second_value
                elif second_value == 0 or first_value % second_value:
                    return None
                else:
                    result = first_value // second_value
                if result in range(1, 6):
                    return result

            units = (
                r"(?:厘米|个|只|支|枝|辆|朵|颗|本|件|块|根|瓶|张|条|棵|把|枚|双|盒|头|匹|尾|粒|株|片|"
                r"盆|名|位|人|天|页|道|题|袋|箱|杯|盘|碗|元|角|分|米|斤|克|份)"
            )
            counts = list(re.finditer(r"(?<!\d)(\d{1,2})" + units, text))
            if not counts:
                return None

            subtraction_words = (
                "送给", "送出", "送走", "送了", "借给", "借出", "借走", "吃掉", "吃了", "喝掉", "喝了",
                "拿走", "拿了", "取走", "取出", "摘走", "摘了", "飞走", "飞了", "开走了", "开走", "跑走",
                "跑了", "游走", "游了", "用掉", "用去", "用了", "剪掉", "剪去", "减去", "拿出", "带走",
                "卖掉", "卖出", "丢了", "弄丢", "坏了", "破了", "破掉", "少了", "去掉", "划掉", "删掉", "剩下", "还剩",
                "分给", "分出",
            )
            addition_words = (
                "又买来", "买来", "买了", "又飞来", "飞来", "又开来", "开来", "又来了", "来了", "又跑来",
                "跑来", "增加了", "增加", "加上", "又来", "多了", "放入", "放进", "收到", "借来", "捡到",
                "捡了", "合起来", "一共", "共有", "总共", "拿来", "再走来", "又走来", "走来",
            )
            subtraction = r"(?:" + "|".join(sorted(subtraction_words, key=len, reverse=True)) + r")"
            addition = r"(?:" + "|".join(sorted(addition_words, key=len, reverse=True)) + r")"
            actions = r"(?:" + "|".join(sorted(
                subtraction_words + addition_words, key=len, reverse=True
            )) + r")"

            no_action = re.search(r"(?:没有|没|未)(?:[\u4e00-\u9fff]{0,8})?" + actions, text)
            if no_action and no_action.start() >= counts[0].end():
                value = int(counts[0].group(1))
                return value if value in range(1, 6) else None

            comparison = r"(?:多几个|少几个|多多少|少多少|相差|差多少)"
            if re.search(comparison, text) and len(counts) == 2:
                result = abs(int(counts[0].group(1)) - int(counts[1].group(1)))
                return result if result in range(1, 6) else None

            group_unit = r"(?:组|排|盒|袋)"
            per_group = re.search(
                r"(?<!\d)(\d{1,2})" + group_unit + r"[^0-9]{0,24}每[^0-9]{0,12}(\d{1,2})" + units,
                text,
            )
            each_group = re.search(
                r"每[^0-9]{0,16}(\d{1,2})" + units + r"[^0-9]{0,32}(\d{1,2})" + group_unit
                + r"[^0-9]{0,12}(?:共|一共|总共)",
                text,
            )
            each_then_group = re.search(
                r"每[^0-9]{0,16}(\d{1,2})" + units + r"[^0-9]{0,16}(?:共|一共|总共)"
                + r"[^0-9]{0,12}(\d{1,2})" + group_unit,
                text,
            )
            multiplication = per_group or each_group or each_then_group
            if multiplication:
                result = int(multiplication.group(1)) * int(multiplication.group(2))
                return result if result in range(1, 6) else None

            average_division = re.search(r"(?:平均分给|平均分|分成\d{1,2}份|每[^0-9]{0,12}分)", text)
            if average_division and len(counts) >= 2:
                total = int(counts[0].group(1))
                parts = int(counts[1].group(1))
                if parts > 0 and total % parts == 0:
                    result = total // parts
                    return result if result in range(1, 6) else None
                return None

            sum_matches = list(re.finditer(r"(?:一共|总共|合起来)", text))
            if sum_matches and sum_matches[-1].start() >= counts[-1].end():
                if not re.search(subtraction, text):
                    result = sum(int(match.group(1)) for match in counts)
                    return result if result in range(1, 6) else None

            result = int(counts[0].group(1))
            for first, second in zip(counts, counts[1:]):
                operation = text[first.end():second.start()]
                is_subtraction = bool(re.search(subtraction, operation))
                is_addition = bool(re.search(addition, operation))
                if is_subtraction == is_addition:
                    return None
                if is_subtraction:
                    result -= int(second.group(1))
                else:
                    result += int(second.group(1))
            if len(counts) == 1:
                return None
            return result if result in range(1, 6) else None

        roi = image[:max(1, int(image.shape[0] * 0.82)), :]
        text = read_text(roi)
        self.get_logger().info(
            "RapidOCR ROI text (min_score={:.2f}): {}".format(
                self.last_ocr_min_score, text[:180] or "<empty>"
            )
        )
        self.last_ocr_text = text
        answer = local_answer(text)
        if answer is not None:
            self.get_logger().info("Local arithmetic parse returned {} from OCR".format(answer))
            self.get_logger().info(
                "TIMING rapidocr_ocr_ms={:.2f} doubao_text_ms={:.2f} total_math_ms={:.2f}".format(
                    ocr_ms,
                    doubao_text_ms,
                    (time.perf_counter() - start) * 1000.0,
                )
            )
            return answer

        # 已配置豆包凭据时由 detect_clue 统一调用一次 VLM，避免重复发起纯文本请求。
        if False and len(text) >= 4 and self._api_key() and (
            os.environ.get("DOUBAO_MODEL") or os.environ.get("DOUBAO_ENDPOINT_ID")
        ):
            doubao_start = time.perf_counter()
            result = self._ask_doubao(
                "计算下面小学数学应用题，只输出 JSON：{\"math_ans\": 数字}。"
                "答案必须是 1 到 5 的整数；无法确定时输出 {\"math_ans\": 0}。题目：" + text
            )
            doubao_text_ms = (time.perf_counter() - doubao_start) * 1000.0
            answer = self._math_answer(json.dumps(result, ensure_ascii=False)) if result else None
        else:
            answer = None
        self.get_logger().info(
            "TIMING rapidocr_ocr_ms={:.2f} doubao_text_ms={:.2f} total_math_ms={:.2f}".format(
                ocr_ms,
                doubao_text_ms,
                (time.perf_counter() - start) * 1000.0,
            )
        )
        return answer

    def _recognize_vlm(self, image):
        doubao_start = time.perf_counter()
        if self.clue_mode == "finals":
            prompt = (
                "看图识别上方数学应用题答案和下方自然场景图。只输出 JSON，格式为 "
                "{\"math_ans\":1到5整数,\"scene\":火焰/水源/山坡}；其中篝火火焰填火焰，"
                "溪流水面填水源，草地山坡填山坡；无法识别字段填0或空字符串。"
            )
        else:
            prompt = (
                "看图识别题目答案和下方水果。只输出 JSON，格式为 "
                "{\"math_ans\":1到5整数,\"fruit\":榴莲/杨桃/山竹}；无法识别字段填0或空字符串。"
            )
        response = self._ask_doubao(
            prompt,
            image,
        )
        self.get_logger().info(
            "TIMING doubao_vlm_ms={:.2f}".format((time.perf_counter() - doubao_start) * 1000.0)
        )
        if response is None:
            return None, None
        try:
            math_answer = int(response.get("math_ans", 0))
        except (TypeError, ValueError):
            math_answer = 0
        if math_answer not in range(1, 6):
            math_answer = None
        fruit = str(response.get("scene") or response.get("fruit", "")).strip()
        scene_codes = FINALS_SCENE_CODES if self.clue_mode == "finals" else FRUIT_CODES
        fruit_code = scene_codes.get(fruit)
        if fruit_code is None:
            fruit_code = next((code for name, code in scene_codes.items() if name in fruit), None)
        if fruit_code not in (6, 7, 8):
            fruit_code = None
        return math_answer, fruit_code

    def _warmup(self):
        dummy = np.zeros((480, 640, 3), dtype=np.uint8)
        start = time.perf_counter()
        preprocess_illumination(
            dummy,
            self.illumination_clahe,
            self.illumination_enabled,
            self.illumination_target_luma,
        )
        self.get_logger().info(
            "Illumination preprocessing warmup completed in {:.2f}ms".format(
                (time.perf_counter() - start) * 1000.0
            )
        )
        try:
            start = time.perf_counter()
            self._load_onnx().run(None, {"input": np.zeros((1, 3, 224, 224), dtype=np.float32)})
            self.get_logger().info("Fruit ONNX warmup completed in {:.2f}s".format(time.perf_counter() - start))
        except Exception as error:
            self.get_logger().warning("Fruit ONNX warmup unavailable: {}".format(error))
        try:
            start = time.perf_counter()
            self._load_ocr()(dummy, use_cls=False)
            self.get_logger().info("RapidOCR warmup completed in {:.2f}s".format(time.perf_counter() - start))
        except Exception as error:
            self.get_logger().warning("RapidOCR warmup unavailable: {}".format(error))

    def detect_clue(self, _request, response):
        request_started = time.monotonic()
        deadline = request_started + 8.5
        frame_deadline = request_started + 0.35
        self.last_ocr_text = ""
        self.last_ocr_min_score = 0.0
        collected_frames = []
        last_ts = request_started
        while time.monotonic() < frame_deadline and len(collected_frames) < 3:
            candidate_msg = None
            candidate_ts = None
            with self.frame_lock:
                if (
                    self.frame_message is not None
                    and self.frame_received_monotonic > last_ts
                ):
                    candidate_msg = self.frame_message
                    candidate_ts = self.frame_received_monotonic
            if candidate_msg is not None:
                last_ts = candidate_ts
                try:
                    bgr = self.bridge.imgmsg_to_cv2(candidate_msg, desired_encoding="bgr8")
                    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                    sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
                    collected_frames.append((sharpness, bgr))
                except Exception as error:
                    self.get_logger().warning("Could not decode candidate frame: {}".format(error))
            else:
                time.sleep(min(0.02, max(0.0, frame_deadline - time.monotonic())))

        image = None
        if collected_frames:
            best_sharpness, image = max(collected_frames, key=lambda item: item[0])
            self.get_logger().info(
                "Selected sharpest clue frame from {} candidate(s): laplacian_var={:.2f}".format(
                    len(collected_frames), best_sharpness
                )
            )
        else:
            frame_message = None
            with self.frame_lock:
                frame_message = self.frame_message
            self.get_logger().warning(
                "No fresh camera frame arrived within 0.35 s of clue request; using latest available frame"
            )
            if frame_message is None:
                response.success = False
                response.message = "No /camera/image_raw frame received"
                return response
            try:
                image = self.bridge.imgmsg_to_cv2(frame_message, desired_encoding="bgr8")
            except Exception as error:
                response.success = False
                response.message = "Could not convert /camera/image_raw: {}".format(error)
                self.get_logger().error(response.message)
                return response

        image = self._undistort(image)
        raw_image = image.copy()
        try:
            if not cv2.imwrite("/ws/real_logs/last_clue_raw.jpg", raw_image):
                self.get_logger().warning("Could not write raw clue frame to /ws/real_logs/last_clue_raw.jpg")
        except Exception as error:
            self.get_logger().warning("Could not write raw clue frame: {}".format(error))
        preprocess_started = time.perf_counter()
        image = preprocess_illumination(
            image,
            self.illumination_clahe,
            self.illumination_enabled,
            self.illumination_target_luma,
        )
        self.get_logger().info(
            "TIMING clue_preprocess_ms={:.2f} enabled={}".format(
                (time.perf_counter() - preprocess_started) * 1000.0,
                self.illumination_enabled,
            )
        )
        self.get_logger().info("Clue inference on {}x{} full frame".format(image.shape[1], image.shape[0]))
        fruit = None
        math_answer = None
        try:
            fruit = self._fruit_code(image)
        except Exception as error:
            self.get_logger().warning("Local fruit recognition failed: {}".format(error))
        try:
            math_answer = self._recognize_math(raw_image)
        except Exception as error:
            self.get_logger().warning("RapidOCR/text recognition failed: {}".format(error))
        if fruit is None:
            scene_codes = FINALS_SCENE_CODES if self.clue_mode == "finals" else FRUIT_CODES
            for name, code in scene_codes.items():
                if name in self.last_ocr_text:
                    fruit = code
                    self.get_logger().info("OCR clue-board fruit label={} target={}".format(name, code))
                    break
        has_doubao = bool(
            self._api_key()
            and (os.environ.get("DOUBAO_MODEL") or os.environ.get("DOUBAO_ENDPOINT_ID"))
        )
        need_vlm = (
            (math_answer not in range(1, 6))
            or (fruit not in (6, 7, 8))
            or (self.last_ocr_min_score < 0.88)
        )
        if has_doubao and need_vlm:
            if deadline - time.monotonic() < 1.5:
                self.get_logger().warning(
                    "Skipping Doubao VLM check because the clue deadline has less than 1.5 s remaining"
                )
            else:
                visual_math, visual_fruit = self._recognize_vlm(raw_image)
                if visual_math in range(1, 6):
                    if math_answer is not None and visual_math != math_answer:
                        self.get_logger().info(
                            "Doubao VLM corrected OCR math result: {} -> {}".format(
                                math_answer, visual_math
                            )
                        )
                    math_answer = visual_math
                fruit = fruit or visual_fruit
        elif has_doubao:
            self.get_logger().info(
                "Skipping Doubao VLM (math={}, fruit={}, last_ocr_min_score={:.2f})".format(
                    math_answer, fruit, self.last_ocr_min_score
                )
            )
        if math_answer not in range(1, 6) or fruit not in (6, 7, 8):
            response.success = False
            response.message = "Clue incomplete: math={}, fruit={}; configure Doubao credentials/model for fallback".format(math_answer, fruit)
            return response
        response.success = True
        response.message = "{},{}".format(math_answer, fruit)
        self.get_logger().info("Clue result rotating={}, moving={}".format(math_answer, fruit))
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ClueDetectionNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
