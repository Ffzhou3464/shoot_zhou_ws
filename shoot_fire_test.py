#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""
射击测试程序（串口直连版）—— 2026-11-02

直接往 /dev/shoot 写和 shoot.py 完全相同的两帧指令，不依赖 roscore / ROS 节点。
适合台架试枪和上场前检查射击模块。

用法:
    python2 shoot_fire_test.py          # 交互菜单
    python2 shoot_fire_test.py 1        # 打一发后退出
    python2 shoot_fire_test.py 2        # 双联发后退出
    python2 shoot_fire_test.py 3        # 每隔 5 秒持续发射，Ctrl+C 停止
    （加 --force 跳过串口占用确认）

菜单:
    1  单发        一次完整射击序列（装填帧 + 击发帧）
    2  双联发      连续两发，间隔约 1 秒
    3  持续发射    每隔 5 秒打一发，Ctrl+C 停止并回到菜单
    s  状态        查看串口占用和累计发射数
    q  退出

注意:
    - shoot.launch 里的 shoot.py 运行时也占用 /dev/shoot，同时写会导致
      指令交错；本程序启动时会扫描 /proc 检查占用并提示。
    - 帧序列与 shoot.py 保持一致:
        b'\\x55\\x01\\x12\\x00\\x00\\x00\\x01\\x69'   装填
        等待 0.18s
        b'\\x55\\x01\\x11\\x00\\x00\\x00\\x01\\x68'   击发
        冷却 0.6s
"""
from __future__ import print_function

import os
import sys
import time

try:
    from serial import Serial
except ImportError:
    Serial = None

SHOOT_PORT = "/dev/shoot"
BAUD_RATE = 9600
FRAME_ARM = b'\x55\x01\x12\x00\x00\x00\x01\x69'
FRAME_FIRE = b'\x55\x01\x11\x00\x00\x00\x01\x68'
FRAME_GAP = 0.18
COOLDOWN = 0.6
CONTINUOUS_INTERVAL = 5.0
DOUBLE_GAP = 1.0

_shot_count = [0]


def _input(prompt):
    if sys.version_info[0] >= 3:
        return input(prompt)
    return raw_input(prompt)


def port_users(dev_path):
    """扫描 /proc，找出正打开该串口的进程（不依赖 lsof）"""
    real = os.path.realpath(dev_path)
    users = []
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        fd_dir = '/proc/%s/fd' % pid
        try:
            fds = os.listdir(fd_dir)
        except OSError:
            continue
        for fd in fds:
            try:
                link = os.readlink(os.path.join(fd_dir, fd))
            except OSError:
                continue
            if link == dev_path or link == real:
                try:
                    with open('/proc/%s/cmdline' % pid, 'rb') as f:
                        cmd = f.read().replace(b'\x00', b' ').strip().decode('utf-8', 'replace')
                except (IOError, OSError):
                    cmd = '?'
                users.append((pid, cmd))
                break
    return users


def open_port(force=False):
    if Serial is None:
        print("错误: 没有 pyserial，请先安装 (sudo apt install python-serial)")
        return None
    if not os.path.exists(SHOOT_PORT):
        print("错误: 串口 %s 不存在，请检查射击模块 USB 是否插好" % SHOOT_PORT)
        return None
    users = port_users(SHOOT_PORT)
    if users:
        print("警告: %s 正被以下进程占用:" % SHOOT_PORT)
        for pid, cmd in users:
            print("  PID %s: %s" % (pid, cmd))
        print("同时写入会导致指令交错，建议先停掉 ROS 射击节点 (shoot.launch)。")
        if not force:
            try:
                ans = _input("仍要继续吗? (y/N): ").strip().lower()
            except EOFError:
                ans = ''
            if ans != 'y':
                return None
    try:
        ser = Serial(port=SHOOT_PORT, baudrate=BAUD_RATE, parity="N",
                     bytesize=8, stopbits=1)
    except Exception as e:
        print("错误: 打开串口失败: %s" % e)
        return None
    return ser


def fire_once(ser):
    """一次完整射击序列（装填帧 + 击发帧 + 冷却），与 shoot.py 相同"""
    ser.write(FRAME_ARM)
    time.sleep(FRAME_GAP)
    ser.write(FRAME_FIRE)
    time.sleep(COOLDOWN)
    _shot_count[0] += 1


def do_single(ser):
    print("-> 单发...")
    fire_once(ser)
    print("   完成 (累计 %d 发)" % _shot_count[0])


def do_double(ser):
    print("-> 双联发...")
    for i in (1, 2):
        print("   第 %d 发" % i)
        fire_once(ser)
        if i == 1:
            time.sleep(DOUBLE_GAP)
    print("   完成 (累计 %d 发)" % _shot_count[0])


def do_continuous(ser, interval=CONTINUOUS_INTERVAL):
    print("-> 持续发射: 每隔 %.1fs 一发，Ctrl+C 停止" % interval)
    try:
        while True:
            start = time.time()
            fire_once(ser)
            print("   [%s] 已发射 (累计 %d 发)" % (time.strftime('%H:%M:%S'), _shot_count[0]))
            wait = interval - (time.time() - start)
            if wait > 0:
                time.sleep(wait)
    except KeyboardInterrupt:
        print("")
        print("   已停止持续发射 (累计 %d 发)" % _shot_count[0])


def show_status(ser):
    exists = os.path.exists(SHOOT_PORT)
    print("串口: %s%s" % (SHOOT_PORT, "" if exists else "  (不存在)"))
    users = port_users(SHOOT_PORT) if exists else []
    if users:
        print("占用: " + ", ".join("PID %s" % p for p, _ in users))
    elif exists:
        print("占用: 只有本程序")
    print("累计发射: %d 发" % _shot_count[0])


MENU = """=== 射击测试 ===
  1  单发
  2  双联发
  3  每隔 5s 持续发射 (Ctrl+C 停止)
  s  状态
  q  退出
"""


def main():
    args = [a for a in sys.argv[1:]]
    force = '--force' in args
    args = [a for a in args if a != '--force']

    ser = open_port(force=force)
    if ser is None:
        return 1
    try:
        if args:
            cmd = args[0]
            if cmd == '1':
                do_single(ser)
            elif cmd == '2':
                do_double(ser)
            elif cmd == '3':
                do_continuous(ser)
            else:
                print("未知参数: %s (可用: 1 2 3，可加 --force)" % cmd)
                return 2
            return 0

        print(MENU)
        while True:
            try:
                cmd = _input("命令: ").strip()
            except EOFError:
                break
            if cmd == '1':
                do_single(ser)
            elif cmd == '2':
                do_double(ser)
            elif cmd == '3':
                do_continuous(ser)
            elif cmd in ('s', 'status'):
                show_status(ser)
            elif cmd in ('h', 'help', '') :
                print(MENU)
            elif cmd in ('q', 'quit', 'exit'):
                break
            else:
                print("无效命令，h 查看帮助")
    finally:
        try:
            ser.close()
        except Exception:
            pass
    print("退出，本次共发射 %d 发" % _shot_count[0])
    return 0


if __name__ == '__main__':
    sys.exit(main())
