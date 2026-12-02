"""Small OpenCV illumination normalizer shared by clue and target vision."""

import cv2
import numpy as np


def preprocess_illumination(image, clahe, enabled=True, target_luma=128.0):
    if not enabled:
        return image

    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)
    lightness, channel_a, channel_b = cv2.split(lab)
    mean_luma = float(cv2.mean(lightness)[0])
    mean_a = float(cv2.mean(channel_a)[0])
    mean_b = float(cv2.mean(channel_b)[0])
    channel_a = cv2.addWeighted(
        channel_a, 1.0, channel_a, 0.0, float(np.clip(128.0 - mean_a, -18.0, 18.0))
    )
    channel_b = cv2.addWeighted(
        channel_b, 1.0, channel_b, 0.0, float(np.clip(128.0 - mean_b, -22.0, 22.0))
    )
    lightness = clahe.apply(lightness)
    mean_luma = float(cv2.mean(lightness)[0])
    if 1.0 < mean_luma < 254.0:
        gamma = float(np.clip(
            np.log(target_luma / 255.0) / np.log(mean_luma / 255.0), 0.75, 1.30
        ))
        lookup = np.clip(
            np.power(np.arange(256, dtype=np.float32) / 255.0, gamma) * 255.0,
            0,
            255,
        ).astype(np.uint8)
        lightness = cv2.LUT(lightness, lookup)
    return cv2.cvtColor(
        cv2.merge((lightness, channel_a, channel_b)), cv2.COLOR_LAB2BGR
    )
