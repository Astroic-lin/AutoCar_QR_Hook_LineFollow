# 智能小车软件工程（software）

本目录为智能小车自主拾取物体与巡线跑图项目的软件部分，包含 **OpenMV 视觉端** 与 **Arduino Mega 2560 主控端** 两套程序，共同实现[项目主流程](../../README.md#小车运行流程)与[异常/手柄介入流程](../../README.md#异常与手柄介入流程)。

---

## 目录

- [工程结构](#工程结构)
- [设计与架构](#设计与架构)
- [代码文件与功能](#代码文件与功能)
- [依赖与环境](#依赖与环境)
- [引脚与串口协议](#引脚与串口协议)
- [状态机与故障码](#状态机与故障码)
- [编译与烧录](#编译与烧录)
- [参数标定](#参数标定)
- [自测说明](#自测说明)

---

## 工程结构

```text
software/
├─ README.md                                  # 本文件
└─ AutoCar_QR_Hook_LineFollow/                 # 工程根目录
   ├─ Arduino_Mega_AutoCar/
   │  ├─ Arduino_Mega_AutoCar.ino              # 主状态机入口
   │  ├─ config.h                              # 全局配置
   │  ├─ motor_driver.h / .cpp                 # 电机驱动
   │  ├─ encoder_speed.h / .cpp                # 编码器测速与速度闭环
   │  ├─ line_follow.h / .cpp                  # 5 路循迹与转向 PID
   │  ├─ hook_mechanism.h / .cpp               # 机械杆动作序列
   │  ├─ ps2_control.h / .cpp                  # PS2 手柄
   │  ├─ vision_comm.h / .cpp                  # OpenMV 串口通信
   │  ├─ PS2X_lib.h / .cpp                     # PS2 手柄驱动库（第三方）
   │  └─ README.txt                            # 引脚表、按键定义、烧录步骤
   └─ OpenMV/
      ├─ vision_qr.py                          # 二维码识别上报
      └─ README.txt                            # 接线、串口协议、补光灯说明
```

---

## 设计与架构

- **两端协同**：OpenMV 负责二维码识别并通过 UART 上报坐标/尺寸；Mega 负责全部执行与决策，轮询传感器、运行状态机、控制电机与机械杆、响应手柄。
- **非阻塞调度**：Mega 主循环以 `millis()` 定时（20ms 控制周期）驱动各模块，无阻塞 `delay`，机械杆动作队列同样用 `millis()` 推进，保证急停与故障能即时响应。
- **优先级**：`急停(ESTOP) > 故障暂停/手柄接管(FAULT_PAUSE / MANUAL_TAKEOVER) > 自动状态机`。自动态忽略摇杆输入，仅响应急停键与接管键；所有异常统一由 `enterFault()` 进入 `FAULT_PAUSE` 且**不自动继续**。
- **fail-safe**：故障/急停时 `failSafeStop()` 立即将电机 PWM 置零并短路制动，`holdPosition()` 停止机械杆动作队列并保持当前角度。

---

## 代码文件与功能

| 文件 | 运行端 | 实现功能 | 关键接口 |
|---|---|---|---|
| `OpenMV/vision_qr.py` | OpenMV Cam H7 Plus | 初始化摄像头与 UART；`find_qrcodes()` 识别二维码；同一 payload 连续 N 帧确认后上报中心坐标与尺寸；识别不到周期发 `NONE`、连续超时发 `TIMEOUT`；控制补光灯 | `find_qrcodes()`、`uart.write()`、`time.ticks_ms()` |
| `Arduino_Mega_AutoCar.ino` | Mega 2560 | 自动主状态机、故障暂停、手柄接管、复位、急停调度；`millis()` 非阻塞轮询 | `setup()`、`loop()`、`runStateMachine()`、`enterFault()`、`handleEstop()` |
| `config.h` | Mega 2560 | 引脚、PWM、舵机角度表、PID、超时、目标二维码 ID、故障码、状态枚举 | 宏定义、`enum State`、`enum FaultCode` |
| `motor_driver.h/.cpp` | Mega 2560 | TB6612 双电机正反转、PWM 调速、差速混控、刹车与 fail-safe 停转 | `motorInit()`、`drive()`、`setWheelPWM()`、`stopBrake()`、`failSafeStop()` |
| `encoder_speed.h/.cpp` | Mega 2560 | 编码器 A 相外部中断计数、测速、速度闭环增量 PID、里程累计、堵转检测 | `encoderInit()`、`updateSpeed()`、`speedPID()`、`getDistance()`、`isStalled()` |
| `line_follow.h/.cpp` | Mega 2560 | 5 路红外数字量读取、加权偏差、位置式 PID 转向、丢线/全黑/横线上升沿识别 | `lineInit()`、`readLine()`、`linePID()`、`detectCross()`、`isLost()` |
| `hook_mechanism.h/.cpp` | Mega 2560 | 升降/伸缩舵机角度表；钩取与脱钩动作序列（`millis()` 非阻塞队列，每步设超时）；故障时保持角度；无夹爪开合 | `hookInit()`、`hookPickSequence()`、`unhookPlaceSequence()`、`holdPosition()`、`update()` |
| `ps2_control.h/.cpp` | Mega 2560 | 自动态仅检测急停/接管键；故障暂停下开放摇杆与机械杆手动控制；复位确认 | `ps2Init()`、`ps2Poll()`、`manualDrive()`、`manualHook()`、`wasResetPressed()` |
| `vision_comm.h/.cpp` | Mega 2560 | `Serial1` 按行缓冲解析 `QR,...` / `NONE` / `TIMEOUT`；连续稳定帧确认；payload 与目标 ID 比对；超时上报 | `visionInit()`、`pollVision()`、`parseQR()`、`qrMatched()`、`visionTimeout()` |
| `PS2X_lib.h/.cpp` | Mega 2560 | 第三方 PS2 手柄驱动库（Bill Porter v1.8，GPLv3），随工程附带以便直接编译 | `config_gamepad()`、`read_gamepad()`、`Button()`、`Analog()` |

---

## 依赖与环境

- **Arduino IDE**：选择开发板 `Arduino Mega or Mega 2560`。
- **库依赖**：`Servo`（内置）、`PS2X_lib`（本工程已附带）。
- **OpenMV IDE**：用于烧录与调试 `vision_qr.py`（MicroPython 固件）。
- 无需其他第三方库，PID 与状态机均为本工程实现。

---

## 引脚与串口协议

完整引脚表与手柄按键定义见 `Arduino_Mega_AutoCar/README.txt` 与 `OpenMV/README.txt`。概要如下：

**Mega 2560 引脚**（与 `config.h` 一致）：

| 功能 | 引脚 |
|---|---|
| OpenMV 通信 Serial1 | TX=18, RX=19 |
| 左/右电机 TB6612 PWM | PWMA=5, PWMB=6；方向 24/25、26/27；STBY=28 |
| 左/右编码器 | A=2(INT0)/3(INT1)，B=22/23 |
| 5 路循迹（左→右） | 30, 31, 32, 33, 34 |
| PS2 接收器 | DAT=7, CMD=8, SEL=9, CLK=10 |
| 升降 / 伸缩舵机 | 11 / 12 |
| 电池检测 / 蜂鸣器 / 状态灯 | A0 / 13 / 29 |

**OpenMV ↔ Mega 串口协议**（115200，交叉接线 TX→RX、GND 共地）：

```text
QR,<payload>,<x>,<y>,<w>,<h>\n   # 稳定二维码：内容、中心 x/y、宽高 w/h
NONE\n                           # 未识别到或稳定帧数不足
TIMEOUT\n                        # OpenMV 连续识别超时
```

---

## 状态机与故障码

**自动状态**：`SELF_CHECK` → `ZONE_ALIGN` → `QR_VERIFY` → `HOOK_PICK` → `LINE_FOLLOW` → `END_DETECT` → `UNHOOK_PLACE` → `DONE`

**异常/人工状态**：`FAULT_PAUSE`、`MANUAL_TAKEOVER`、`RECOVER_RESET`、`ESTOP`

**故障码**（`enum FaultCode`）：电池低压、视觉超时、二维码不匹配、丢线、循迹异常、电机堵转、串口丢失、机械杆动作超时、限位异常、终点确认超时、自检失败。

状态迁移与异常处理详见[根 README](../../README.md#小车运行流程)。

---

## 编译与烧录

1. **先烧录 OpenMV**：OpenMV IDE 打开 `OpenMV/vision_qr.py` 下载运行，串口确认输出 `QR,...` / `NONE`，并保证补光灯与镜头俯角合适。
2. **再烧录 Mega**：Arduino IDE 选择 `Arduino Mega or Mega 2560`，打开 `Arduino_Mega_AutoCar.ino` 上传（同目录所有 `.h`/`.cpp` 与 `PS2X_lib` 一并编译）。
3. **调试**：打开串口监视器（115200），观察 `[STATE]` 状态迁移与 `[FAULT]` 故障码日志。

---

## 参数标定

所有可调参数集中在 `config.h`，标有"需实车标定"，首次实车运行前建议逐项确认：

- `TARGET_QR_ID`：目标物件二维码 payload（**必须按实际场地修改**）
- `FINISH_CROSS_COUNT`：终点横线计数阈值
- `PWM_MAX` / `PWM_MIN_START` / `LINE_TARGET_RPM` / `ALIGN_TARGET_RPM`：速度与 PWM
- `SPEED_KP/KI/KD` 与 `LINE_KP/KI/KD`：速度环与循迹环 PID
- `ENCODER_PPR` / `WHEEL_DIAMETER_M`：编码器与轮径
- `LIFT_*_ANGLE` / `EXTEND_*_ANGLE`：机械杆各姿态角度
- `BATT_LOW_VOLTAGE` / `BATT_DIVIDER_RATIO`：电池低压与分压比
- 各类 `*_TIMEOUT_MS`：动作与流程超时

> 建议首次上电先断开机械杆舵机，单独验证循线与二维码对准，再接入机械杆动作。

---

## 自测说明

本工程在无实车条件下完成了主机侧静态编译与状态机逻辑核查：

- 使用主机 `g++` 搭配 Arduino API 桩（mock）编译 Mega 端全部 `.cpp` 与 `.ino`，验证无语法/类型/未定义引用错误；
- `vision_qr.py` 通过 Python 语法检查；
- 校验引脚无重复冲突、OpenMV 与 Mega 串口协议一致、工程文件齐全；
- 对主流程 8 状态迁移、异常进 `FAULT_PAUSE`、急停最高优先级、自动态忽略摇杆、复位回自检等逻辑进行了走查。

实车标定项（见上节）需在装配真实小车后实测调整。
