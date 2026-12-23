# -*- coding: utf-8 -*-
"""
@file vision_qr.py
@brief OpenMV Cam H7 Plus 二维码识别与上报（MicroPython）

功能：
    1. 循环调用 find_qrcodes() 识别二维码；
    2. 同一 payload 连续稳定 QR_STABLE_FRAMES 帧确认后上报中心坐标与尺寸；
    3. 识别不到时周期发送 NONE；连续超时发送 TIMEOUT；
    4. 控制 5V LED 补光灯提高识别稳定性。

串口协议（与 Arduino_Mega_AutoCar/vision_comm.cpp 严格一致）：
    QR,<payload>,<x>,<y>,<w>,<h>\\n   识别到二维码（x/y 为中心坐标，w/h 为尺寸）
    NONE\\n                           当前帧未识别到二维码
    TIMEOUT\\n                        连续识别超时

接线：OpenMV UART3 TX(P4) -> Mega RX1(19)，RX(P5) -> Mega TX1(18)，GND 共地，
      5V 降压供电至 VIN。详见 README.txt。
"""

import sensor
import image
import time
from pyb import UART, Pin, LED

# ==================== 可配置参数 ====================
UART_BAUD = 115200              # 串口波特率（与 config.h VISION_BAUD 一致）
QR_STABLE_FRAMES = 5            # 同一 payload 连续稳定帧数确认阈值（与 config.h 一致）
NONE_REPORT_INTERVAL_MS = 200   # 未识别到时 NONE 上报周期
TIMEOUT_MS = 3000               # 连续识别超时阈值，超时发送 TIMEOUT
LIGHT_PIN = "P0"                # 补光灯控制引脚（通过三极管/MOS 驱动灯条）
LIGHT_ON = True                 # 是否开启补光灯

# ==================== 初始化 ====================
sensor.reset()
sensor.set_pixformat(sensor.GRAYSCALE)     # 灰度图，二维码识别快且稳定
sensor.set_framesize(sensor.QVGA)          # 320x240，中心 x = 160（与 config.h 一致）
sensor.skip_frames(time=1000)              # 等待画面稳定
sensor.set_auto_gain(False)                # 关闭自动增益，避免亮度波动
sensor.set_auto_whitebal(False)            # 关闭自动白平衡

uart = UART(3, UART_BAUD)                  # UART3: TX=P4, RX=P5
light = Pin(LIGHT_PIN, Pin.OUT_PP)
light.value(1 if LIGHT_ON else 0)
LED(1).on() if LIGHT_ON else LED(1).off()  # 板载红灯辅助指示

# ==================== 状态变量 ====================
stable_payload = None      # 当前已确认的稳定 payload
stable_count = 0           # 连续相同 payload 帧计数
last_payload = None        # 上一帧 payload
last_none_ms = 0           # 上次发送 NONE 的时刻
first_seen_ms = 0          # 首次连续未识别到的时刻
clock = time.clock()       # 帧率时钟


def send_line(text):
    """通过 UART 发送一行协议文本。"""
    try:
        uart.write(text + "\n")
    except Exception:
        pass  # 串口异常不中断主循环，由 Mega 侧超时机制兜底


# ==================== 主循环 ====================
while True:
    clock.tick()
    img = sensor.snapshot()
    payload, cx, cy, w, h = None, 0, 0, 0, 0

    codes = img.find_qrcodes()
    if codes:
        # 取面积最大的二维码，避免多个码时误判
        qr = max(codes, key=lambda c: c.w() * c.h())
        payload = qr.payload()
        cx = int(qr.x() + qr.w() / 2)
        cy = int(qr.y() + qr.h() / 2)
        w = int(qr.w())
        h = int(qr.h())
        img.draw_rectangle(qr.rect(), color=127)
        img.draw_string(qr.x(), qr.y() - 10, str(payload)[:16], color=127)

    now = time.ticks_ms()

    if payload is not None:
        # 连续稳定帧确认
        if payload == last_payload:
            stable_count += 1
        else:
            last_payload = payload
            stable_count = 1
        first_seen_ms = now

        if stable_count >= QR_STABLE_FRAMES:
            stable_payload = payload
            # 稳定后每帧上报最新坐标，供 Mega 在识别区实时微调对准
            send_line("QR,%s,%d,%d,%d,%d" % (payload, cx, cy, w, h))
        else:
            # 尚未达到稳定帧数，保持上报 NONE，避免 Mega 提前动作
            if time.ticks_diff(now, last_none_ms) >= NONE_REPORT_INTERVAL_MS:
                send_line("NONE")
                last_none_ms = now
    else:
        # 未识别到二维码，打断稳定计数
        stable_count = 0
        last_payload = None
        stable_payload = None
        if first_seen_ms == 0:
            first_seen_ms = now

        lost_ms = time.ticks_diff(now, first_seen_ms)
        if lost_ms >= TIMEOUT_MS:
            # 连续超时，周期发送 TIMEOUT 供 Mega 侧兜底
            if time.ticks_diff(now, last_none_ms) >= NONE_REPORT_INTERVAL_MS:
                send_line("TIMEOUT")
                last_none_ms = now
        elif time.ticks_diff(now, last_none_ms) >= NONE_REPORT_INTERVAL_MS:
            send_line("NONE")
            last_none_ms = now
