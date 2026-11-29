#!/home/abot/anaconda3/bin/python3
# -*- coding: utf-8 -*-
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image as ROSImage
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from abot_vlm.srv import LLMQuery, LLMQueryResponse
import base64
import sys
import os
import openai
from API_KEY import YI_KEY

openai.api_key = YI_KEY
openai.api_base = "https://ark.cn-beijing.volces.com/api/v3"

result_pub = None
im_flag = 255
latest_image_bgr = None
service_image_bgr = None

PRE_PROMPT = '''这是一段话，代表一个数字，需要你根据这段话来解谜出这个相关数字。
只输出最终的答案数字，不要任何其他内容。
有效答案范围：31, 32, 33, 40, 41, 42, 49, 50, 51
例如：如果答案是31，你只输出31'''

def imgmsg_to_cv2(img_msg):
    dtype = np.dtype("uint8")
    dtype = dtype.newbyteorder('>' if img_msg.is_bigendian else '<')
    image_opencv = np.ndarray(shape=(img_msg.height, img_msg.width, 3), dtype=dtype, buffer=img_msg.data)
    if img_msg.is_bigendian == (sys.byteorder == 'little'):
        image_opencv = image_opencv.byteswap().newbyteorder()
    if img_msg.encoding == "rgb8":
        image_opencv = cv2.cvtColor(image_opencv, cv2.COLOR_RGB2BGR)
    return image_opencv

def compress_image_to_base64(img_bgr, quality=85, max_width=1280):
    if img_bgr is None:
        return None
    
    h, w = img_bgr.shape[:2]
    if w > max_width:
        scale = max_width / w
        img_bgr = cv2.resize(img_bgr, (max_width, int(h * scale)), interpolation=cv2.INTER_AREA)
    
    encode_params = [cv2.IMWRITE_JPEG_QUALITY, quality]
    _, buffer = cv2.imencode('.jpg', img_bgr, encode_params)
    return base64.b64encode(buffer).decode()

def call_vision_api_from_memory(img_bgr, prompt="数学题只输出数字"):
    try:
        img_base64 = compress_image_to_base64(img_bgr)
        if img_base64 is None:
            return "0"
        
        resp = openai.ChatCompletion.create(
            model="doubao-1-5-vision-pro-32k-250115",
            messages=[{
                "role": "user",
                "content": [
                    {"type": "text", "text": prompt},
                    {"type": "image_url", "image_url": "data:image/jpeg;base64," + img_base64}
                ]
            }]
        )
        return resp.choices[0].message.content.strip()
    except Exception as e:
        rospy.logerr("视觉API调用失败: {}".format(str(e)))
        return "0"

def handle_llm_query(req):
    last_PROMPT = req.query
    while True:
        try:
            PROMPT = PRE_PROMPT + last_PROMPT
            completion = openai.ChatCompletion.create(
                model='doubao-1-5-vision-pro-32k-250115',
                messages=[{"role": "user", "content": PROMPT}]
            )
            result = completion.choices[0].message.content.strip()
            rospy.loginfo("LLM原始返回结果: {}".format(result))
            
            valid_results = ['31', '32', '33', '40', '41', '42', '49', '50', '51']
            if result.isdigit() and result in valid_results:
                rospy.loginfo("LLM有效结果: {}".format(result))
                return LLMQueryResponse(result)
            else:
                rospy.logwarn("结果无效，重新请求...")
        except Exception as e:
            rospy.logerr("大模型调用异常: {}".format(str(e)))
            continue

def handle_math_detection(req):
    global service_image_bgr
    if service_image_bgr is None:
        rospy.logerr("服务模式：未捕获到图像")
        return TriggerResponse(success=False, message="0")
    
    result = call_vision_api_from_memory(service_image_bgr, "数学题只输出数字")
    rospy.loginfo("数学识别结果: {}".format(result))
    return TriggerResponse(success=True, message=result)

def image_callback(image_msg):
    global latest_image_bgr, im_flag
    img_bgr = imgmsg_to_cv2(image_msg)
    latest_image_bgr = img_bgr.copy()
    
    im_flag = rospy.get_param('/im_flag', 255)
    
    if im_flag == 1 and img_bgr is not None:
        rospy.set_param('/im_flag', 255)
        result = call_vision_api_from_memory(img_bgr, "计算数学题，只输出纯数字")
        rospy.loginfo("自动识别结果: {}".format(result))
        result_pub.publish(result)

def service_image_callback(image_msg):
    global service_image_bgr
    service_image_bgr = imgmsg_to_cv2(image_msg)

def main():
    global result_pub
    rospy.init_node('vlm_node', anonymous=False)
    
    rospy.Service('llm_query', LLMQuery, handle_llm_query)
    rospy.loginfo("LLM文本服务 [llm_query] 已启动")
    
    rospy.Service('math_detection', Trigger, handle_math_detection)
    rospy.loginfo("数学识别服务 [math_detection] 已启动")
    
    rospy.Subscriber('/usb_cam/image_raw', ROSImage, image_callback)
    result_pub = rospy.Publisher('result', String, queue_size=10)
    rospy.set_param('/im_flag', 255)
    rospy.loginfo("图像订阅者已启动，监听话题: /usb_cam/image_raw")
    
    rospy.loginfo("=== VLM节点启动完成（优化版：内存直传+图像压缩）===")
    rospy.spin()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
