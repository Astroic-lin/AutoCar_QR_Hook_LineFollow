#ifndef CONFIG_H
#define CONFIG_H

/**
 * @file config.h
 * @brief 智能小车全局配置：引脚、PWM、舵机角度表、PID 参数、超时、故障码与状态枚举
 * @platform Arduino Mega 2560
 *
 * 说明：本文件集中定义全部硬件引脚与可调参数。
 *       标有“需实车标定”的常量为初始值，装配完成后应结合场地与机械结构实测微调。
 */

#include <Arduino.h>
#include <stdint.h>

// ============================================================
// 一、调试与通信串口
// ============================================================
#define DEBUG_BAUD          115200   ///< USB 调试串口波特率（Serial）
#define VISION_BAUD         115200   ///< OpenMV 串口波特率（Serial1）
#define SERIAL_TIMEOUT_MS   1000     ///< 视觉串口长时间无有效帧判定为串口丢失（需实车标定）

// ============================================================
// 二、引脚分配（Arduino Mega 2560）
// ------------------------------------------------------------
// 编号经过统一规划，无重复冲突；修改引脚时请同步更新 README.txt 引脚表。
// ============================================================

// --- 电机驱动 TB6612FNG（两路 PWM + 方向 + 待机）---
#define PIN_PWMA            5        ///< 左电机 PWM（需 PWM 引脚）
#define PIN_AIN1            24       ///< 左电机方向 1
#define PIN_AIN2            25       ///< 左电机方向 2
#define PIN_PWMB            6        ///< 右电机 PWM（需 PWM 引脚）
#define PIN_BIN1            26       ///< 右电机方向 1
#define PIN_BIN2            27       ///< 右电机方向 2
#define PIN_STBY            28       ///< TB6612 待机/使能（HIGH 使能）

// --- 编码器（A 相接外部中断，B 相判方向）---
#define PIN_ENC_LEFT_A      2        ///< 左编码器 A 相（INT0）
#define PIN_ENC_LEFT_B      22       ///< 左编码器 B 相
#define PIN_ENC_RIGHT_A     3        ///< 右编码器 A 相（INT1）
#define PIN_ENC_RIGHT_B     23       ///< 右编码器 B 相

// --- 5 路 LM393 红外循迹（从左到右 0~4）---
#define PIN_LINE_0          30       ///< 最左
#define PIN_LINE_1          31
#define PIN_LINE_2          32       ///< 中间
#define PIN_LINE_3          33
#define PIN_LINE_4          34       ///< 最右
#define LINE_SENSOR_COUNT   5

// --- PS2 无线手柄接收器 ---
#define PS2_DAT             7        ///< 数据
#define PS2_CMD             8        ///< 命令
#define PS2_SEL             9        ///< 片选
#define PS2_CLK             10       ///< 时钟

// --- 机械杆舵机（升降 + 伸缩两路）---
#define PIN_SERVO_LIFT      11       ///< 升降舵机（驱动物件上下）
#define PIN_SERVO_EXTEND    12       ///< 伸缩舵机（驱动机械杆伸出/缩回）

// --- 电池电压检测与故障提示 ---
#define PIN_BATT_ADC        A0       ///< 电池分压检测（模拟输入）
#define PIN_BUZZER          13       ///< 蜂鸣器（故障/急停提示）
#define PIN_STATUS_LED      29       ///< 状态指示灯（故障闪烁）

// ============================================================
// 三、控制周期与电机/编码器参数
// ============================================================
#define CONTROL_INTERVAL_MS 20       ///< 主控制周期（毫秒，50Hz）
#define PWM_MAX             220      ///< 电机 PWM 上限（留余量，需实车标定）
#define PWM_MIN_START       35       ///< 电机克服静摩擦的最小 PWM（需实车标定）

#define ENCODER_PPR         11       ///< 编码器电机轴每转脉冲数（需按实车确认）
#define GEAR_RATIO          20.0f    ///< 减速比 1:20
#define WHEEL_DIAMETER_M    0.065f   ///< 轮径（米，需实车标定）
#define PULSES_PER_WHEEL_REV (ENCODER_PPR * GEAR_RATIO)  ///< 输出轴每转脉冲数

#define STALL_PULSE_THRESHOLD 2      ///< 有 PWM 输出时低于此脉冲数视为堵转（需实车标定）
#define STALL_TIME_MS        800     ///< 持续堵转超过此时间上报故障（需实车标定）

// ============================================================
// 四、PID 参数（借鉴指导老师参考代码，需实车标定）
// ============================================================
// 速度闭环：增量式 PID，输出范围 [-1, 1]
#define SPEED_KP            0.15f
#define SPEED_KI            0.50f
#define SPEED_KD            0.00f

// 速度闭环：增量式 PID 输出 [-1, 1]，再换算为 PWM（需实车标定）
#define SPEED_PID_TO_PWM    200.0f   ///< 增量 PID 输出 → PWM 的比例系数
#define LINE_TARGET_RPM     80.0f    ///< 循迹目标轮速（rpm，需实车标定）
#define ALIGN_TARGET_RPM    35.0f    ///< 识别区微调目标轮速（rpm，需实车标定）
#define MANUAL_MAX_RPM      90.0f    ///< 手动接管最大轮速（rpm，需实车标定）
#define TURN_RPM_SCALE      0.5f     ///< 转向量 → 左右轮转速差系数（rpm/单位转向）

// 循迹转向：位置式 PID，输出为转向量 [-TURN_LIMIT, TURN_LIMIT]
#define LINE_KP             6.0f
#define LINE_KI             0.00f
#define LINE_KD             0.30f
#define TURN_LIMIT          90.0f    ///< 转向量限幅（差速混控量）
#define LINE_BASE_SPEED     110      ///< 循迹基础线速度（PWM 备用，需实车标定）
#define ALIGN_BASE_SPEED    70       ///< 识别区微调基础速度（PWM 备用，需实车标定）

// 5 路循迹加权偏差权重（左负右正，用于计算偏差）
// 0 最左 → 4 最右；中心传感器不产生转向偏差
static const float LINE_WEIGHTS[LINE_SENSOR_COUNT] = { -8.0f, -4.0f, 0.0f, 4.0f, 8.0f };

// ============================================================
// 五、电池电压与低压阈值
// ============================================================
#define BATT_DIVIDER_RATIO  3.0f     ///< 分压比（上 20k / 下 10k，需按实际电阻确认）
#define BATT_ADC_VREF       5.0f     ///< ADC 参考电压
#define BATT_LOW_VOLTAGE    6.8f     ///< 低压阈值（2S 锂电，需实车标定）

// ============================================================
// 六、机械杆舵机角度表（需实车标定）
// ------------------------------------------------------------
// 两个舵机：升降（LIFT）、伸缩（EXTEND），角度以 90° 为中位。
// 通过若干“姿态”组合描述机械杆的空间位置：
//   安全位   ：升降中位(抬起) + 伸缩缩回
//   伸出位   ：升降保持高位 + 伸缩伸出至物件上方
//   下降钩挂位：升降下降 + 伸缩保持伸出，钩头对准物件挂钩
//   抬升位   ：升降抬升吊起物件 + 伸缩保持伸出
// ============================================================
#define SERVO_ANGLE_MIN     5        ///< 舵机机械限位下限
#define SERVO_ANGLE_MAX     175      ///< 舵机机械限位上限

// 升降舵机角度
#define LIFT_SAFE_ANGLE     90       ///< 安全位（中位/抬起）
#define LIFT_HIGH_ANGLE     75       ///< 高位（伸出与抬升时的高度）
#define LIFT_DOWN_ANGLE     140      ///< 下降位（对准物件挂钩）
#define LIFT_HOOK_ANGLE     148      ///< 钩住微调位（钩头完全穿入）
#define LIFT_UNHOOK_ANGLE   142      ///< 脱钩位（回摆脱钩）

// 伸缩舵机角度
#define EXTEND_SAFE_ANGLE   90       ///< 安全位（缩回）
#define EXTEND_OUT_ANGLE    150      ///< 伸出位（物件上方/钩挂位）
#define EXTEND_UNHOOK_ANGLE 140      ///< 脱钩时略回缩

// 动作到位等待时间与单步超时
#define HOOK_STEP_SETTLE_MS 450      ///< 每个舵机动作到位稳定时间（需实车标定）
#define HOOK_STEP_TIMEOUT_MS 2500    ///< 单步动作超时（需实车标定）
#define PICK_TOTAL_TIMEOUT_MS  15000 ///< 钩取序列总超时（5 步，需实车标定）
#define PLACE_TOTAL_TIMEOUT_MS 12000 ///< 脱钩序列总超时（4 步，需实车标定）

// ============================================================
// 七、视觉与流程参数（需实车标定）
// ============================================================
#define TARGET_QR_ID        "TARGET_01"   ///< 目标物件二维码 payload（按实际场地修改）
#define QR_STABLE_FRAMES    5             ///< 同一 payload 连续稳定帧数确认阈值
#define QR_IMAGE_CENTER_X   160           ///< 摄像头画面中心 x 坐标（像素，按分辨率标定）
#define QR_CENTER_TOLERANCE 30            ///< 二维码居中像素容差（x 偏差小于此值视为居中）
#define QR_ALIGN_TIMEOUT_MS 15000         ///< 识别区对准超时
#define QR_VERIFY_TIMEOUT_MS 8000         ///< 二维码校验超时
#define QR_MISMATCH_MAX     3             ///< 连续不匹配次数上限，超限进 FAULT_PAUSE

#define FINISH_CROSS_COUNT  2             ///< 终点横线计数阈值（到达终点判定）
#define LINE_LOST_TIMEOUT_MS 1500         ///< 丢线超时（不长时间自行搜索）
#define LINE_ALLBLACK_TIMEOUT_MS 1200     ///< 持续全黑异常超时（短暂全黑为横线，需实车标定）
#define LINE_ABNORMAL_ALL_BLACK true      ///< 全黑视为异常（可进 FAULT_PAUSE）
#define END_DETECT_TIMEOUT_MS 6000        ///< 终点确认超时
#define END_CONFIRM_MS       500          ///< 终点停车稳定确认时间
#define SELF_CHECK_TIMEOUT_MS 3000        ///< 自检超时

// ============================================================
// 八、状态枚举（对应自动化主流程.csv 与异常时手柄介入流程.csv）
// ============================================================
enum State {
  SELF_CHECK = 0,       ///< 1 上电/复位自检
  ZONE_ALIGN,           ///< 2 识别区二维码对准
  QR_VERIFY,            ///< 3 二维码 payload 校验
  HOOK_PICK,            ///< 4 机械杆钩取物件
  LINE_FOLLOW,          ///< 5 循线跑图
  END_DETECT,           ///< 6 终点检测与确认
  UNHOOK_PLACE,         ///< 7 脱钩放置
  DONE,                 ///< 8 完成
  FAULT_PAUSE,          ///< 异常故障暂停（不自动继续）
  MANUAL_TAKEOVER,      ///< 手柄接管手动驾驶
  RECOVER_RESET,        ///< 人工复位确认
  ESTOP                 ///< 急停（最高优先级）
};

// ============================================================
// 九、故障码枚举
// ============================================================
enum FaultCode {
  FAULT_NONE = 0,       ///< 无故障
  FAULT_BATTERY_LOW,    ///< 电池低压
  FAULT_VISION_TIMEOUT, ///< 视觉识别/串口超时
  FAULT_QR_MISMATCH,    ///< 二维码多次不匹配
  FAULT_LINE_LOST,      ///< 循迹丢线超时
  FAULT_LINE_ABNORMAL,  ///< 循迹全黑/全白异常
  FAULT_MOTOR_STALL,    ///< 电机堵转
  FAULT_SERIAL_LOST,    ///< OpenMV 串口丢失
  FAULT_HOOK_TIMEOUT,   ///< 机械杆动作超时
  FAULT_LIMIT_ERROR,    ///< 机械杆限位/中位异常
  FAULT_END_TIMEOUT,    ///< 终点确认超时
  FAULT_SELF_CHECK      ///< 自检未通过
};

#endif // CONFIG_H
