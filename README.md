# 智能小车自主拾取物体与巡线跑图项目

> 仓库名 `AutoCar_QR_Hook_LineFollow`（GitHub 仓库名仅支持 ASCII 字母、数字及 `.` `-` `_`，故采用英文命名；本地项目文件夹为「智能小车取物与跑图项目」）

一个基于 **Arduino Mega 2560 + OpenMV Cam H7 Plus** 的智能小车系统：在识别区通过二维码确认目标物件，驱动 3D 打印机械杆钩取物体，随后沿黑线自主巡线跑图至终点并脱钩放置。全流程自动运行，**仅当自动执行失效时，才由操作者使用 PS2 手柄介入**，人工排除故障后复位恢复自动。

---

## 目录

- [项目组成与各部分成果](#项目组成与各部分成果)
- [小车运行流程](#小车运行流程)
- [异常与手柄介入流程](#异常与手柄介入流程)
- [硬件概览](#硬件概览)
- [仓库结构](#仓库结构)
- [快速上手](#快速上手)
- [作者](#作者)

---

## 项目组成与各部分成果

整个项目分为 **零件拼装、机械杆设计、代码开发** 三个部分，前两部分已完成实物，第三部分为本仓库核心代码交付。

| 部分 | 成果 | 位置 |
|---|---|---|
| ① 零件拼装 | 对照成品示意图，依据零件清单完成整车装配：两轮差速底盘、TB6612 驱动、带编码器减速电机、5 路红外循迹、OpenMV 视觉（含降压供电与补光灯）、PS2 无线手柄、机械杆舵机 | [`hardware/小车零件清单.csv`](hardware/小车零件清单.csv) |
| ② 机械杆设计 | 使用 SolidWorks 绘制并完成 3D 打印的 4 个机械杆结构件：底座、抬杆2、舵机杆、连杆挖洞3；机械杆通过钩头穿过物件顶部挂钩实现吊起，由升降/伸缩两个自由度驱动 | [`hardware/机械杆设计/`](hardware/机械杆设计/) |
| ③ 代码开发 | OpenMV 端二维码识别上报程序 + Mega 端自动主状态机及 6 个功能模块，完整实现主流程与异常/手柄介入流程 | [`software/`](software/) |

### 代码开发部分的功能模块

- **OpenMV 端**：`vision_qr.py` —— 二维码识别、连续稳定帧确认、解析 payload、上报中心坐标与尺寸、识别超时上报、补光灯控制。
- **Mega 端**：
  - `Arduino_Mega_AutoCar.ino` —— 自动主状态机、故障暂停、手柄接管、复位、急停调度；
  - `config.h` —— 引脚、PWM、舵机角度表、PID、超时、目标二维码 ID、故障码、状态枚举；
  - `motor_driver` —— TB6612 双电机正反转、PWM 调速、差速混控、刹车与 fail-safe 停转；
  - `encoder_speed` —— 编码器中断计数、测速、速度闭环 PID、里程累计与堵转检测；
  - `line_follow` —— 5 路红外循迹、偏差计算、PID 转向、丢线/横线/路口识别；
  - `hook_mechanism` —— 机械杆升降/伸缩、钩取与脱钩动作序列、动作超时与保持；
  - `ps2_control` —— 自动态监管键、故障态手动驾驶与机械杆控制、复位确认；
  - `vision_comm` —— 与 OpenMV 的 UART 通信、行缓冲解析、稳定帧确认、目标 ID 比对、超时上报。

---

## 小车运行流程

正常自动流程如下（对应 [`自动化主流程.csv` 思路](hardware/)）：

```mermaid
flowchart LR
    A[SELF_CHECK<br/>自检] --> B[ZONE_ALIGN<br/>识别区对准]
    B --> C[QR_VERIFY<br/>二维码校验]
    C -->|匹配| D[HOOK_PICK<br/>机械杆钩取]
    C -->|不匹配| B
    D --> E[LINE_FOLLOW<br/>循线跑图]
    E --> F[END_DETECT<br/>终点检测]
    F --> G[UNHOOK_PLACE<br/>脱钩放置]
    G --> H[DONE<br/>完成]
```

| 阶段 | 状态 | 主要动作 | 正常退出 |
|---|---|---|---|
| 1 | `SELF_CHECK` | 检查电池、5 路循迹、OpenMV 串口、PS2 接收器、编码器、机械杆中位与限位 | 全部通过 → `ZONE_ALIGN` |
| 2 | `ZONE_ALIGN` | 低速小步微调，OpenMV 返回二维码 x/y/尺寸，用偏差控制对准 | 二维码连续稳定且居中 → `QR_VERIFY` |
| 3 | `QR_VERIFY` | 校验 payload 与目标物件 ID | 匹配 → `HOOK_PICK`；不匹配 → 回 `ZONE_ALIGN` |
| 4 | `HOOK_PICK` | 底盘停稳；机械杆伸出→下降对准→钩住→抬升→缩回安全位 | 动作完成 → `LINE_FOLLOW` |
| 5 | `LINE_FOLLOW` | 5 路红外 PID 转向 + 编码器速度闭环；横线/路口计数 | 检测到终点横线 → `END_DETECT` |
| 6 | `END_DETECT` | 减速停车，确认到达指定放置区域 | 确认成功 → `UNHOOK_PLACE` |
| 7 | `UNHOOK_PLACE` | 机械杆下降/伸出到脱钩位→脱钩→缩回→抬升回安全位 | 放置完成 → `DONE` |
| 8 | `DONE` | 电机停、机械杆保持安全位、完成指示 | 等待人工复位 |

**调度优先级**：`急停(ESTOP) > 故障暂停/手柄接管 > 自动状态机`。正常自动状态下摇杆输入完全忽略，仅响应急停键与接管键。

---

## 异常与手柄介入流程

当视觉超时、二维码不匹配超时、丢线超时、电机堵转、串口丢失、电池低压、机械杆动作超时或限位异常时，系统统一进入 `FAULT_PAUSE`，**不自动继续**，需操作者用手柄介入：

```mermaid
flowchart TD
    F[FAULT_PAUSE<br/>故障暂停<br/>电机停·机械杆保持·蜂鸣闪灯] -->|按接管| M[MANUAL_TAKEOVER<br/>手动驾驶与机械杆控制]
    F -->|按复位| R[RECOVER_RESET<br/>放回安全位·机械杆回安全位·重新自检]
    M -->|按复位确认| R
    R --> S[SELF_CHECK<br/>恢复自动]
    E[ESTOP 急停<br/>任意状态最高优先级] -->|松开急停+按复位| S
```

| 状态 | 触发条件 | 系统行为 | 退出条件 |
|---|---|---|---|
| `FAULT_PAUSE` | 视觉/二维码/丢线超时、堵转、串口丢失、低压、机械杆超时、限位异常 | 电机立即停、机械杆保持当前角度、蜂鸣/闪灯提示、不自动继续 | 按接管 → `MANUAL_TAKEOVER`；按复位 → `RECOVER_RESET` |
| `MANUAL_TAKEOVER` | 操作者按接管键 | 开放摇杆控制底盘脱困/复位，按键控制机械杆升降、伸缩、钩住/脱钩；不自动恢复 | 按复位确认 → `RECOVER_RESET` |
| `RECOVER_RESET` | 操作者按复位键 | 人工将车放回安全位置或识别区；机械杆回安全位；重新自检 | 确认 → `SELF_CHECK` |
| `ESTOP` | 任意状态按急停键 | 电机立即停、机械杆保持、最高优先级 | 松开急停并按复位 → `SELF_CHECK` |

---

## 硬件概览

| 子系统 | 主要器件 |
|---|---|
| 主控与编程 | Arduino Mega 2560 + 扩展板 |
| 视觉 | OpenMV Cam H7 Plus + 可调支架 + 5V LED 补光灯 |
| 动力与驱动 | 2×310 直流减速电机带编码器（1:20）+ TB6612FNG 双路驱动 |
| 抓取执行 | 南古 10kg 高速舵机 ×2（驱动机械杆升降/伸缩）+ 自制 3D 打印机械杆 |
| 循迹 | 5 路 LM393 红外循迹模块 |
| 手柄操纵 | PS2 无线手柄 + 接收器 |
| 电源 | 7.4V 2000mAh 动力锂电池 + LM2596 5V 降压模块 + 平衡充电器 |
| 连接与结构 | 两轮差速底盘套件 + PH2.0/杜邦线 + M3 紧固件 |

> 完整清单与规格见 [`hardware/小车零件清单.csv`](hardware/小车零件清单.csv)。OpenMV 电源必须经 LM2596 降压至 5V，严禁直连 7.4V。

---

## 仓库结构

```text
AutoCar_QR_Hook_LineFollow/
├─ README.md                                  # 本文件：项目总览
├─ .gitignore
├─ hardware/                                  # 硬件资料
│  ├─ 小车零件清单.csv
│  └─ 机械杆设计/
│     ├─ 底座.SLDPRT
│     ├─ 抬杆2.SLDPRT
│     ├─ 舵机杆.SLDPRT
│     └─ 连杆挖洞3.SLDPRT
└─ software/                                  # 软件工程（详见 software/README.md）
   └─ AutoCar_QR_Hook_LineFollow/
      ├─ Arduino_Mega_AutoCar/
      │  ├─ Arduino_Mega_AutoCar.ino
      │  ├─ config.h
      │  ├─ motor_driver.h / .cpp
      │  ├─ encoder_speed.h / .cpp
      │  ├─ line_follow.h / .cpp
      │  ├─ hook_mechanism.h / .cpp
      │  ├─ ps2_control.h / .cpp
      │  ├─ vision_comm.h / .cpp
      │  ├─ PS2X_lib.h / .cpp                 # PS2 手柄依赖库
      │  └─ README.txt                        # 引脚表、按键定义、烧录步骤
      └─ OpenMV/
         ├─ vision_qr.py
         └─ README.txt                        # 接线、串口协议、补光灯说明
```

---

## 快速上手

1. **装配与供电**：按零件清单完成整车拼装与机械杆安装；OpenMV 由 7.4V 经 LM2596 降压至 5V 供电，并与 Mega 交叉接线、共地。
2. **烧录视觉**：OpenMV IDE 打开 `OpenMV/vision_qr.py` 下载运行，串口确认输出 `QR,...` / `NONE`。
3. **烧录主控**：Arduino IDE 选择 `Arduino Mega or Mega 2560`，打开 `Arduino_Mega_AutoCar.ino` 上传。
4. **参数标定**：`config.h` 中目标二维码 ID `TARGET_QR_ID`、终点横线计数、PID 参数、舵机角度表、超时等均标注"需实车标定"，按实际场地与结构微调。
5. **运行与介入**：上电后自动执行；异常时按手柄接管键手动脱困，按复位键重新自检恢复自动；任意状态可按红键急停。

详细接线、引脚与按键定义见 [`software/README.md`](software/README.md) 及各工程目录内的 `README.txt`。

---

## 作者

**Astroic-lin**（邮箱：392871945@qq.com）

本项目为个人智能小车实践项目，欢迎通过 Issue 交流。
