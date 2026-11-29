#!/usr/bin/env python2
# -*- coding: utf-8 -*-
# TTS语音合成服务 (Python 2 同步版 — 无需 Anaconda)
# 依赖: pip install websocket-client
import rospy
import websocket
import uuid
import json
import gzip
import copy
import os
import struct
from StringIO import StringIO
from TTS_audio.srv import StringService, StringServiceResponse

# 消息类型映射
MESSAGE_TYPES = {11: "音频服务器响应", 12: "前端服务器响应", 15: "服务器错误消息"}
MESSAGE_TYPE_SPECIFIC_FLAGS = {0: "无序列号", 1: "序列号 > 0", 2: "服务器最后一条消息", 3: "序列号 < 0"}
MESSAGE_SERIALIZATION_METHODS = {0: "无序列化", 1: "JSON", 15: "自定义类型"}
MESSAGE_COMPRESSIONS = {0: "无压缩", 1: "gzip", 15: "自定义压缩方法"}

# 应用配置
appid = os.environ.get("VOLC_TTS_APPID", "YOUR_APPID")
token = os.environ.get("VOLC_TTS_TOKEN", "YOUR_TOKEN")
cluster = "volcano_tts"
voice_type = "BV002_streaming"
host = "openspeech.bytedance.com"
api_url = "wss://{}/api/v1/tts/ws_binary".format(host)

# 默认请求头
default_header = bytearray(b'\x11\x10\x11\x00')

# 请求JSON模板
request_json = {
    "app": {"appid": appid, "token": token, "cluster": cluster},
    "user": {"uid": os.environ.get("VOLC_TTS_UID", "YOUR_UID")},
    "audio": {
        "voice_type": voice_type,
        "encoding": "mp3",
        "speed_ratio": 1.2,
        "volume_ratio": 1.1,
        "pitch_ratio": 1.0,
    },
    "request": {
        "reqid": "uuid",
        "text": "字节跳动语音合成。",
        "text_type": "plain",
        "operation": "submit"
    }
}

def parse_response(res, file_handle):
    """
    解析服务器响应
    :param res: 服务器返回的原始字节数据 (Python2 str/bytes)
    :param file_handle: 用于保存音频数据的文件对象
    :return: 是否完成解析 (True/False)
    """
    if isinstance(res, str):
        res = bytearray(res)
    protocol_version = res[0] >> 4
    header_size = res[0] & 0x0f
    message_type = res[1] >> 4
    message_type_specific_flags = res[1] & 0x0f
    serialization_method = res[2] >> 4
    message_compression = res[2] & 0x0f
    # reserved = res[3]
    # header_extensions = res[4:header_size * 4]
    payload = res[header_size * 4:]

    # 音频服务器响应
    if message_type == 0xb:
        if message_type_specific_flags == 0:  # 无序列号 (ACK)
            return False
        sequence_number = struct.unpack('>i', str(payload[:4]))[0]
        payload_size = struct.unpack('>I', str(payload[4:8]))[0]
        payload = payload[8:]
        file_handle.write(str(payload))
        if sequence_number < 0:
            return True
        return False
    elif message_type == 0xf:  # 错误消息
        return True
    elif message_type == 0xc:  # 前端服务器响应
        return False
    else:
        return True

def send_tts_request(text):
    """
    同步发送TTS请求到服务器并保存音频文件 (Python 2 同步版)
    :param text: 待合成的文本
    :return: 保存的音频文件路径
    """
    submit_request_json = copy.deepcopy(request_json)
    submit_request_json["request"]["reqid"] = str(uuid.uuid4())
    submit_request_json["request"]["text"] = text

    payload_bytes = bytearray(json.dumps(submit_request_json))
    buf = StringIO()
    with gzip.GzipFile(fileobj=buf, mode='wb') as gz:
        gz.write(str(payload_bytes))
    payload_bytes = bytearray(buf.getvalue())

    # 构建完整请求
    full_client_request = bytearray(default_header)
    full_client_request.extend(struct.pack('>I', len(payload_bytes)))
    full_client_request.extend(payload_bytes)

    header = {"Authorization": "Bearer; {}".format(token)}

    ws = websocket.WebSocket()
    ws.connect(api_url, header=header)
    ws.send(str(full_client_request))

    file_to_save = open("output.mp3", "wb")
    while True:
        res = ws.recv()
        done = parse_response(res, file_to_save)
        if done:
            file_to_save.close()
            break
    ws.close()
    return "output.mp3"

def handle_tts_request(req):
    """处理TTS服务请求 (ROS service callback)"""
    text = req.data
    rospy.loginfo("收到TTS请求: %s", text)

    try:
        audio_path = send_tts_request(text)
        rospy.loginfo("音频保存至: %s", audio_path)
        os.system("mplayer {}".format(audio_path))
        return StringServiceResponse("TTS处理完成")
    except Exception as e:
        rospy.logerr("TTS处理出错: %s", str(e))
        return StringServiceResponse("错误: {}".format(str(e)))

def tts_server():
    rospy.init_node('tts_server')
    s = rospy.Service('tts_service', StringService, handle_tts_request)
    rospy.loginfo("TTS服务已启动，等待请求...")
    rospy.spin()

if __name__ == '__main__':
    tts_server()
