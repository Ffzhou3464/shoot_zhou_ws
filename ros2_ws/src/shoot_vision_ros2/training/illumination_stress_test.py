#!/usr/bin/env python3
"""Compare clue and ArUco recognition under four repeatable lighting shifts."""

import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory


SOURCE_SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if SOURCE_SCRIPTS.is_dir():
    sys.path.insert(0, str(SOURCE_SCRIPTS))

from clue_detection_node import ClueDetectionNode
from illumination import preprocess_illumination
from target_detector_node import detect_aruco, make_aruco_parameters


LIGHTING = ("normal", "low_0.45x", "overexposed_1.55x", "warm_yellow")
CLUE_CASES = (
    ("durian", "clue_board.png", 6, 1),
    ("starfruit", "clue_starfruit.png", 7, 1),
    ("mangosteen", "clue_mangosteen.png", 8, 1),
)


def apply_lighting(image, mode):
    if mode == "normal":
        return image.copy()
    if mode == "low_0.45x":
        return cv2.convertScaleAbs(image, alpha=0.45, beta=0)
    if mode == "overexposed_1.55x":
        return cv2.convertScaleAbs(image, alpha=1.55, beta=0)
    gains = np.asarray((0.80, 1.08, 1.25), dtype=np.float32)
    return np.clip(image.astype(np.float32) * gains.reshape(1, 1, 3), 0, 255).astype(np.uint8)


def fruit_result(node, image):
    started = time.perf_counter()
    code = node._fruit_code(image)
    return code, (time.perf_counter() - started) * 1000.0, node.last_fruit_confidence


def make_marker_tile(path):
    marker = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if marker is None:
        raise FileNotFoundError("ArUco texture missing: {}".format(path))
    marker = cv2.resize(marker, (44, 44), interpolation=cv2.INTER_AREA)
    frame = np.full((480, 640, 3), 235, dtype=np.uint8)
    frame[218:262, 298:342] = marker
    return frame


def run():
    cv2.setNumThreads(2)
    bringup = Path(get_package_share_directory("shoot_bringup"))
    clue_dir = bringup / "models/shoot_clue_board/materials/textures"
    marker_dir = bringup / "models/shoot_tag_textures/materials/textures"
    boards = []
    for name, filename, expected_fruit, expected_math in CLUE_CASES:
        image = cv2.imread(str(clue_dir / filename), cv2.IMREAD_COLOR)
        if image is None:
            raise FileNotFoundError("Official clue texture missing: {}".format(clue_dir / filename))
        image = cv2.resize(image, (640, 480), interpolation=cv2.INTER_AREA)
        boards.append((name, image, expected_fruit, expected_math))

    rclpy.init()
    node = ClueDetectionNode()
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    preprocess_illumination(np.zeros((480, 640, 3), dtype=np.uint8), clahe, True, 128.0)
    detector_parameters = make_aruco_parameters()
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    try:
        print("LIGHTING_STRESS begin boards=3 tags=8 enabled=raw,LAB_CLAHE+chroma_balance+gamma")
        for mode in LIGHTING:
            for enabled in (False, True):
                fruit_ok = 0
                math_ok = 0
                fruit_ms = []
                ocr_ms = []
                preprocess_ms = []
                for _name, source, expected_fruit, expected_math in boards:
                    frame = apply_lighting(source, mode)
                    if enabled:
                        started = time.perf_counter()
                        frame = preprocess_illumination(frame, clahe, True, 128.0)
                        preprocess_ms.append((time.perf_counter() - started) * 1000.0)
                    fruit, elapsed, confidence = fruit_result(node, frame)
                    fruit_ms.append(elapsed)
                    if fruit == expected_fruit and confidence >= node.confidence_threshold:
                        fruit_ok += 1
                    started = time.perf_counter()
                    math_answer = node._recognize_math(frame)
                    ocr_ms.append((time.perf_counter() - started) * 1000.0)
                    if math_answer == expected_math:
                        math_ok += 1
                    print(
                        "LIGHTING_CASE light={} preprocess={} clue={} fruit={} "
                        "class_id={} confidence={:.3f} expected_fruit={} math={} expected_math={}".format(
                            mode,
                            enabled,
                            _name,
                            fruit,
                            None if fruit is None else fruit - 6,
                            confidence,
                            expected_fruit,
                            math_answer,
                            expected_math,
                        )
                    )

                aruco_ok = 0
                aruco_ms = []
                for marker_id in range(1, 9):
                    frame = apply_lighting(make_marker_tile(marker_dir / "aruco_{}.png".format(marker_id)), mode)
                    if enabled:
                        started = time.perf_counter()
                        frame = preprocess_illumination(frame, clahe, True, 128.0)
                        preprocess_ms.append((time.perf_counter() - started) * 1000.0)
                    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    started = time.perf_counter()
                    _corners, ids, _rejected = detect_aruco(gray, dictionary, detector_parameters)
                    aruco_ms.append((time.perf_counter() - started) * 1000.0)
                    if ids is not None and marker_id in ids.flatten().tolist():
                        aruco_ok += 1

                print(
                    "LIGHTING_SUMMARY light={} preprocess={} ocr={}/3 avg_ms={:.1f} "
                    "fruit_onnx={}/3 avg_ms={:.2f} aruco={}/8 avg_ms={:.2f} "
                    "preprocess_avg_ms={:.2f}".format(
                        mode,
                        enabled,
                        math_ok,
                        float(np.mean(ocr_ms)),
                        fruit_ok,
                        float(np.mean(fruit_ms)),
                        aruco_ok,
                        float(np.mean(aruco_ms)),
                        float(np.mean(preprocess_ms)) if preprocess_ms else 0.0,
                    )
                )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run()
