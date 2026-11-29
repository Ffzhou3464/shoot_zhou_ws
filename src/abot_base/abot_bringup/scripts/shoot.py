#!/usr/bin/env python2

import rospy
import serial
import time
from std_msgs.msg import String

serialPort = "/dev/shoot"
baudRate = 9600
ser = serial.Serial(port=serialPort, baudrate=baudRate, parity="N", bytesize=8, stopbits=1)


class AbotShoot():
    def __init__(self):
        rospy.init_node('abot_shoot', anonymous=False)
        
        self.is_shooting = False
        
        rospy.Subscriber('/shoot', String, self.shoot_once)
        
        rospy.loginfo("Shoot node ready - single shot mode")
        
    def shoot_once(self, msg):
        if self.is_shooting:
            rospy.logwarn("Shooting in progress, request ignored")
            return
        
        self.is_shooting = True
        
        rospy.loginfo("Received shoot command: %s", msg.data)
        
        ser.write(b'\x55\x01\x12\x00\x00\x00\x01\x69')
        time.sleep(0.18)
        ser.write(b'\x55\x01\x11\x00\x00\x00\x01\x68')
        
        time.sleep(0.6)
        
        rospy.loginfo("Single shot completed")
        
        self.is_shooting = False

if __name__ == '__main__':
    try:
        AbotShoot()
        rospy.sleep(0.1)
        rospy.spin()
    except Exception as e:
        rospy.logerr("Shoot node error: %s", str(e))
