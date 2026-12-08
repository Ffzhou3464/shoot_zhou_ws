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
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger

from illumination import preprocess_illumination


FRUIT_CODES = {"榴莲": 6, "杨桃": 7, "山竹": 8}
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
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        use_sim_time = bool(self.get_parameter("use_sim_time").value)
        env_undistort = os.environ.get("CAMERA_UNDISTORT", "0").strip().lower() in (
            "1", "true", "yes", "on"
        )
        self.declare_parameter("undistort_image", True if use_sim_time else env_undistort)
        self.declare_parameter("fruit_model_path", str(share / "models" / "fruit_cls.onnx"))
        self.declare_parameter("confidence_threshold", 0.90)
        self.declare_parameter("api_timeout", 6.0)
        self.declare_parameter("api_retry", 2)
        self.declare_parameter("illumination_preprocess", True)
        self.declare_parameter("illumination_clip_limit", 2.0)
        self.declare_parameter("illumination_grid_size", 8)
        self.declare_parameter("illumination_target_luma", 128.0)
        self.bridge = CvBridge()
        self.frame_message = None
        self.frame_lock = threading.Lock()
        self.undistort_image = bool(self.get_parameter("undistort_image").value)
        self.camera_matrix = None
        self.distortion = None
        self.undistort_size = None
        self.undistort_map1 = None
        self.undistort_map2 = None
        self.session = None
        self.ocr = None
        self.last_ocr_text = ""
        self.last_fruit_confidence = 0.0
        self.client = None
        self.model_path = Path(str(self.get_parameter("fruit_model_path").value))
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
        )
        self.create_subscription(
            CameraInfo,
            str(self.get_parameter("camera_info_topic").value),
            self.camera_info_callback,
            qos_profile_sensor_data,
        )
        self.service = self.create_service(Trigger, "/clue_detection", self.detect_clue)
        self._warmup()
        self.get_logger().info("/clue_detection ready; expecting a full 640x480 camera frame")

    def image_callback(self, message):
        with self.frame_lock:
            self.frame_message = message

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
            self.session = ort.InferenceSession(
                str(self.model_path), providers=["CPUExecutionProvider"]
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
            ok, buffer = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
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
                result = parse_json(response.choices[0].message.content)
                if result is not None:
                    return result
                self.get_logger().warning("Doubao response did not contain a JSON object")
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
            return " ".join(" ".join(str(item[1]) for item in (result or []) if len(item) > 1).split())

        def local_answer(text):
            text = re.sub(r"\s+", "", text or "")
            chinese_digits = {
                "零": 0, "一": 1, "二": 2, "两": 2, "三": 3,
                "四": 4, "五": 5, "六": 6, "七": 7, "八": 8, "九": 9,
            }

            def replace_chinese_number(match):
                number = match.group(0)
                if "十" not in number:
                    return str(chinese_digits[number])
                tens, ones = number.split("十", 1)
                return str((chinese_digits[tens] if tens else 1) * 10 + (chinese_digits[ones] if ones else 0))

            text = re.sub(
                r"[一二两三四五六七八九]?十[一二两三四五六七八九]?|[零一二两三四五六七八九]",
                replace_chinese_number,
                text,
            )
            expression = re.search(r"(?<!\d)(\d{1,2})([+-])(\d{1,2})(?!\d)", text)
            if expression:
                first_value = int(expression.group(1))
                second_value = int(expression.group(3))
                result = first_value + second_value if expression.group(2) == "+" else first_value - second_value
                if result in range(1, 6):
                    return result

            units = r"(?:个|只|支|辆|朵|颗|本|件|块|根|瓶|张|条|棵|把|枚|双|盒|头|匹|尾|粒|株|片)"
            counts = list(re.finditer(r"(?<!\d)(\d{1,2})" + units, text))
            if not counts:
                return None

            subtraction = r"(?:送给|送走|吃掉|吃了|拿走|取走|摘走|飞走|开走|用掉|用去|剪掉|减去|拿出|取出|带走)"
            addition = r"(?:买来|买了|飞来|开来|增加|加上|又来|多了|放入|放进|收到)"
            no_action = re.search(
                r"(?:没有|没|未)(?:[\u4e00-\u9fff]{0,8})?(?:拿走|取走|吃掉|送走|送给|摘走|飞走|开走|用掉|带走)",
                text,
            )
            if no_action and no_action.start() >= counts[0].end():
                value = int(counts[0].group(1))
                return value if value in range(1, 6) else None

            for first, second in zip(counts, counts[1:]):
                operation = text[first.end():second.start()]
                if re.search(subtraction, operation):
                    result = int(first.group(1)) - int(second.group(1))
                    if result in range(1, 6):
                        return result
                elif re.search(addition, operation):
                    result = int(first.group(1)) + int(second.group(1))
                    if result in range(1, 6):
                        return result
            return None

        text = read_text(image)
        self.get_logger().info("RapidOCR full-frame text: {}".format(text[:180] or "<empty>"))
        if len(text) < 4 or local_answer(text) is None:
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            board_thresh = max(135, min(200, int(np.percentile(gray, 80))))
            mask = cv2.inRange(gray, board_thresh, 255)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            candidates = []
            height, width = gray.shape
            for contour in contours:
                x, y, w, h = cv2.boundingRect(contour)
                if w >= 60 and h >= 50 and w < width * .85 and h < height * .95:
                    candidates.append((cv2.contourArea(contour), x, y, w, h))
            if candidates:
                _, x, y, w, h = max(candidates)
                crop = image[max(0, y-8):min(height, y+h+8), max(0, x-8):min(width, x+w+8)]
                board_text = read_text(cv2.resize(crop, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC))
                self.get_logger().info("RapidOCR enlarged-board text: {}".format(board_text[:180] or "<empty>"))
                if len(board_text) > len(text):
                    text = board_text
        doubao_answer = None
        if len(text) >= 4 and self._api_key() and (
            os.environ.get("DOUBAO_MODEL") or os.environ.get("DOUBAO_ENDPOINT_ID")
        ):
            doubao_start = time.perf_counter()
            result = self._ask_doubao(
                "计算下面小学数学应用题，只输出 JSON：{\"math_ans\": 数字}。"
                "答案必须是 1 到 5 的整数；无法确定时输出 {\"math_ans\": 0}。题目：" + text
            )
            doubao_text_ms = (time.perf_counter() - doubao_start) * 1000.0
            doubao_answer = self._math_answer(json.dumps(result, ensure_ascii=False)) if result else None
        self.last_ocr_text = text
        if doubao_answer is not None:
            answer = doubao_answer
        else:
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

    def _recognize_vlm(self, image):
        doubao_start = time.perf_counter()
        response = self._ask_doubao(
            "看图识别题目答案和下方水果。只输出 JSON，格式为 "
            "{\"math_ans\":1到5整数,\"fruit\":榴莲/杨桃/山竹}；无法识别字段填0或空字符串。",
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
        fruit = str(response.get("fruit", "")).strip()
        fruit_code = FRUIT_CODES.get(fruit)
        if fruit_code is None:
            fruit_code = next((code for name, code in FRUIT_CODES.items() if name in fruit), None)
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
        self.last_ocr_text = ""
        with self.frame_lock:
            frame_message = self.frame_message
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
            math_answer = self._recognize_math(image)
        except Exception as error:
            self.get_logger().warning("RapidOCR/text recognition failed: {}".format(error))
        if fruit is None:
            for name, code in FRUIT_CODES.items():
                if name in self.last_ocr_text:
                    fruit = code
                    self.get_logger().info("OCR clue-board fruit label={} target={}".format(name, code))
                    break
        if math_answer is None or fruit is None:
            visual_math, visual_fruit = self._recognize_vlm(image)
            math_answer = math_answer or visual_math
            fruit = fruit or visual_fruit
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
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
