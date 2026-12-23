OpenMV 视觉模块说明（vision_qr.py）
========================================

一、硬件与接线
----------------------------------------
1. 模块：OpenMV Cam H7 Plus（MicroPython 固件，原生支持 find_qrcodes()）。
2. 供电：7.4V 动力电池经 LM2596 降压至 5V 后接 OpenMV VIN 引脚。
         严禁将 7.4V 直接接入 VIN（要求 3.6~5V），否则会烧毁模块。
3. 串口：使用 UART3（TX=P4，RX=P5），与 Arduino Mega 2560 的 Serial1 交叉接线：
         OpenMV P4(TX)  ---->  Mega RX1(19)
         OpenMV P5(RX)  <----  Mega TX1(18)
         OpenMV GND     <----> Mega GND（必须共地）
4. 补光灯：5V LED 灯条经三极管/MOS 管由 P0 控制（light 引脚），
           可在 vision_qr.py 中设置 LIGHT_ON = False 关闭。
5. 摄像头安装：用可调角度支架固定在车头，镜头俯角对准识别区二维码，
               QVGA(320x240) 下画面中心 x = 160，与 config.h 的 QR_IMAGE_CENTER_X 对应。

二、串口通信协议（与 vision_comm.cpp 严格一致）
----------------------------------------
波特率：115200
  QR,<payload>,<x>,<y>,<w>,<h>\n   识别到二维码并稳定后上报
                                   payload：二维码内容（与目标 ID TARGET_QR_ID 比对）
                                   x, y   ：二维码中心像素坐标
                                   w, h   ：二维码宽高像素
  NONE\n                           当前未识别到或稳定帧数不足
  TIMEOUT\n                        连续 TIMEOUT_MS 未识别到二维码（识别超时）

三、关键参数（在 vision_qr.py 顶部集中配置）
----------------------------------------
  UART_BAUD               = 115200     串口波特率
  QR_STABLE_FRAMES        = 5          同一 payload 连续稳定帧数
  NONE_REPORT_INTERVAL_MS = 200        NONE/TIMEOUT 上报周期
  TIMEOUT_MS              = 3000       连续识别超时阈值
  LIGHT_PIN / LIGHT_ON    = "P0"/True  补光灯控制

四、烧录与运行
----------------------------------------
1. 用 USB Type-C 数据线连接 OpenMV 与电脑，打开 OpenMV IDE。
2. 打开本目录 vision_qr.py，点击“下载并运行”即可（或保存到 OpenMV 内部存储上电自启）。
3. 在串口终端可观察 QR,... / NONE / TIMEOUT 输出，确认摄像头对准与补光效果。
4. 注意：应先烧录 OpenMV 并确认其正常输出，再烧录 Mega 主程序。

五、调试提示
----------------------------------------
- 若识别不稳定：调整俯角、补光亮度、QR_STABLE_FRAMES，或改用彩色图提升对比度。
- 若 Mega 侧一直识别超时：检查 TX/RX 是否交叉、GND 是否共地、波特率是否一致。
