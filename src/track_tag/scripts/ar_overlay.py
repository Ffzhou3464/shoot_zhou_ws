#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import threading

import cv2
import numpy as np
import rospy
from ar_track_alvar_msgs.msg import AlvarMarkers
from sensor_msgs.msg import CameraInfo, Image


class AROverlay(object):
    def __init__(self):
        self.marker_size = float(rospy.get_param('~marker_size', 0.07))
        self.lock = threading.Lock()
        self.camera_matrix = None
        self.markers = []

        self.image_pub = rospy.Publisher('/ar_debug_image', Image, queue_size=1)
        self.camera_info_sub = rospy.Subscriber(
            '/usb_cam/camera_info', CameraInfo, self._camera_info_callback, queue_size=1)
        self.marker_sub = rospy.Subscriber(
            '/ar_pose_marker', AlvarMarkers, self._marker_callback, queue_size=1)
        self.image_sub = rospy.Subscriber(
            '/usb_cam/image_rect_color', Image, self._image_callback, queue_size=1)

    def _camera_info_callback(self, message):
        matrix = np.asarray(message.K, dtype=np.float64).reshape((3, 3))
        if abs(matrix[0, 0]) < 1e-9 or abs(matrix[1, 1]) < 1e-9:
            rospy.logwarn_throttle(5.0, 'AR overlay: camera_info has invalid focal lengths.')
            return
        with self.lock:
            self.camera_matrix = matrix

    def _marker_callback(self, message):
        with self.lock:
            self.markers = list(message.markers)

    def _decode_image(self, message):
        encodings = {
            'bgr8': (3, None),
            '8UC3': (3, None),
            'rgb8': (3, cv2.COLOR_RGB2BGR),
            'bgra8': (4, cv2.COLOR_BGRA2BGR),
            'rgba8': (4, cv2.COLOR_RGBA2BGR),
        }
        if message.encoding not in encodings:
            rospy.logwarn_throttle(
                5.0, 'AR overlay: unsupported image encoding %s.', message.encoding)
            return None

        channels, conversion = encodings[message.encoding]
        if (message.width <= 0 or message.height <= 0 or
                message.step < message.width * channels or
                len(message.data) < message.height * message.step):
            rospy.logwarn_throttle(5.0, 'AR overlay: malformed image dimensions or data.')
            return None

        rows = np.frombuffer(
            message.data, dtype=np.uint8, count=message.height * message.step)
        rows = rows.reshape((message.height, message.step))
        image = rows[:, :message.width * channels]
        image = image.reshape((message.height, message.width, channels)).copy()
        if conversion is not None:
            image = cv2.cvtColor(image, conversion)
        return image

    def _draw_marker(self, image, marker, camera_matrix):
        position = marker.pose.pose.position
        x_pos = position.x
        y_pos = position.y
        z_pos = position.z
        if z_pos <= 0.0 or not np.isfinite(z_pos):
            return

        half_size = self.marker_size / 2.0
        corners = np.asarray([
            [x_pos - half_size, y_pos - half_size, z_pos],
            [x_pos + half_size, y_pos - half_size, z_pos],
            [x_pos + half_size, y_pos + half_size, z_pos],
            [x_pos - half_size, y_pos + half_size, z_pos],
        ], dtype=np.float64)
        projected = np.dot(corners, camera_matrix.T)
        if np.any(projected[:, 2] <= 0.0) or not np.all(np.isfinite(projected)):
            return
        pixels = projected[:, :2] / projected[:, 2:3]

        image_height, image_width = image.shape[:2]
        min_x = float(np.min(pixels[:, 0]))
        max_x = float(np.max(pixels[:, 0]))
        min_y = float(np.min(pixels[:, 1]))
        max_y = float(np.max(pixels[:, 1]))
        if max_x < 0 or max_y < 0 or min_x >= image_width or min_y >= image_height:
            return

        x1 = max(0, min(image_width - 1, int(round(min_x))))
        y1 = max(0, min(image_height - 1, int(round(min_y))))
        x2 = max(0, min(image_width - 1, int(round(max_x))))
        y2 = max(0, min(image_height - 1, int(round(max_y))))
        color = (0, 255, 0) if 1 <= marker.id <= 8 else (0, 255, 255)
        cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)

        label = 'ID:%d size:%.1fcm Z:%.2fm X:%.2fm' % (
            marker.id, self.marker_size * 100.0, z_pos, x_pos)
        font = cv2.FONT_HERSHEY_SIMPLEX
        text_size, baseline = cv2.getTextSize(label, font, 0.4, 1)
        text_x = max(0, min(x1, image_width - text_size[0] - 2))
        if y1 >= text_size[1] + baseline + 4:
            text_y = y1 - 4
        else:
            text_y = min(image_height - baseline - 1, y2 + text_size[1] + baseline + 4)
        cv2.rectangle(
            image,
            (text_x, max(0, text_y - text_size[1] - baseline)),
            (min(image_width - 1, text_x + text_size[0] + 2), min(image_height - 1, text_y + baseline)),
            (0, 0, 0),
            -1)
        cv2.putText(image, label, (text_x + 1, text_y), font, 0.4, color, 1, cv2.LINE_AA)

    def _image_callback(self, message):
        with self.lock:
            camera_matrix = self.camera_matrix
            markers = list(self.markers)
        if camera_matrix is None:
            return

        image = self._decode_image(message)
        if image is None:
            return
        for marker in markers:
            self._draw_marker(image, marker, camera_matrix)

        output = Image()
        output.header = message.header
        output.height = image.shape[0]
        output.width = image.shape[1]
        output.encoding = 'bgr8'
        output.is_bigendian = 0
        output.step = image.shape[1] * 3
        output.data = image.tostring()
        self.image_pub.publish(output)


if __name__ == '__main__':
    rospy.init_node('ar_overlay')
    AROverlay()
    rospy.spin()
