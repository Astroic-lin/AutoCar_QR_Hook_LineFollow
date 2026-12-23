/**
 * @file Arduino_Mega_AutoCar.ino
 * @brief 智能小车自动主状态机（Arduino Mega 2560）
 *
 * 调度优先级：急停(ESTOP) > 故障暂停/手柄接管(FAULT_PAUSE/MANUAL_TAKEOVER) > 自动状态机
 * 自动状态：SELF_CHECK → ZONE_ALIGN → QR_VERIFY → HOOK_PICK → LINE_FOLLOW
 *           → END_DETECT → UNHOOK_PLACE → DONE
 * 正常自动时忽略摇杆，仅响应急停键与接管键；所有异常统一进入 FAULT_PAUSE。
 *
 * 各模块详见同目录对应 .h/.cpp 文件；引脚与参数集中在 config.h。
 */

#include "config.h"
#include "motor_driver.h"
#include "encoder_speed.h"
#include "line_follow.h"
#include "hook_mechanism.h"
#include "ps2_control.h"
#include "vision_comm.h"

// ==================== 函数原型 ====================
void enterState(State s);
void enterFault(FaultCode code);
void handleEstop();
void handleSupervisorKeys();
void runStateMachine();
void checkRuntimeFaults();
void updateIndicators();

void doSelfCheck();
void doZoneAlign();
void doQrVerify();
void doHookPick();
void doLineFollow();
void doEndDetect();
void doUnhookPlace();
void doDone();
void doManualTakeover();

float readBatteryVoltage();
const char* stateName(State s);

// ==================== 全局状态 ====================
State         g_state        = SELF_CHECK;   ///< 当前状态
FaultCode     g_fault        = FAULT_NONE;   ///< 最近故障码
unsigned long g_stateEnterMs = 0;            ///< 进入当前状态的时刻
unsigned long g_lastTickMs   = 0;            ///< 上次控制周期时刻

// --- 流程计数与计时 ---
int           g_qrMismatchCount = 0;         ///< 二维码连续不匹配次数
int           g_crossCount      = 0;         ///< 终点横线计数
unsigned long g_lostMs          = 0;         ///< 丢线累计时长
unsigned long g_allBlackMs      = 0;         ///< 持续全黑累计时长
unsigned long g_actionStartMs   = 0;         ///< 机械杆动作总计时
bool          g_actionStarted   = false;     ///< 机械杆序列是否已启动
bool          g_doneBeeped      = false;     ///< 完成提示音是否已响

// ==================== 初始化 ====================
void setup() {
  Serial.begin(DEBUG_BAUD);
  Serial.println(F("[AutoCar] 系统启动，开始初始化..."));

  motorInit();       // 电机 fail-safe 停转
  encoderInit();     // 编码器外部中断
  resetStall();      // 清除堵转锁存，保证上电状态确定
  lineInit();        // 5 路循迹
  hookInit();        // 机械杆回安全位
  ps2Init();         // PS2 手柄
  visionInit();      // OpenMV 串口

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_STATUS_LED, LOW);

  g_stateEnterMs = millis();
  Serial.print(F("[AutoCar] 初始状态: "));
  Serial.println(stateName(g_state));
}

// ==================== 主循环（millis 非阻塞） ====================
void loop() {
  unsigned long now = millis();

  // --- 1. 固定周期采样各传感器与动作队列 ---
  if (now - g_lastTickMs >= CONTROL_INTERVAL_MS) {
    g_lastTickMs = now;
    ps2Poll();        // 轮询手柄（限频，缓存按键/摇杆）
    updateSpeed();    // 编码器测速 + 里程 + 堵转检测
    pollVision();     // 解析 OpenMV 行数据
    readLine();       // 读取 5 路循迹
    update();         // 推进机械杆动作队列
  }

  // --- 2. 优先级调度 ---
  handleEstop();                 // 最高优先级：急停可从任意状态触发
  if (g_state == ESTOP) {
    updateIndicators();
    return;
  }

  handleSupervisorKeys();        // 接管 / 复位键

  // 运行时故障检测（低压、堵转、串口丢失）
  checkRuntimeFaults();

  runStateMachine();
  updateIndicators();
}

// ==================== 状态迁移与故障入口 ====================
void enterState(State s) {
  g_state        = s;
  g_stateEnterMs = millis();
  Serial.print(F("[STATE] -> "));
  Serial.println(stateName(s));

  // 各状态进入时的一次性初始化
  switch (s) {
    case SELF_CHECK:
      g_qrMismatchCount = 0;
      g_crossCount      = 0;
      g_lostMs          = 0;
      g_allBlackMs      = 0;
      g_actionStarted   = false;
      g_doneBeeped      = false;
      g_fault           = FAULT_NONE;
      resetVision();
      resetDistance();
      resetStall();
      goSafePose();
      failSafeStop();
      break;
    case ZONE_ALIGN:
      resetVision();
      break;
    case QR_VERIFY:
      failSafeStop();
      break;
    case HOOK_PICK:
      failSafeStop();
      g_actionStarted = false;
      g_actionStartMs = millis();
      break;
    case LINE_FOLLOW:
      g_crossCount = 0;
      g_lostMs     = 0;
      g_allBlackMs = 0;
      break;
    case END_DETECT:
      stopBrake();
      break;
    case UNHOOK_PLACE:
      failSafeStop();
      g_actionStarted = false;
      g_actionStartMs = millis();
      break;
    case DONE:
      failSafeStop();
      g_doneBeeped = false;
      break;
    case FAULT_PAUSE:
      failSafeStop();
      holdPosition();      // 机械杆保持当前角度
      break;
    case MANUAL_TAKEOVER:
      failSafeStop();
      holdPosition();
      break;
    case RECOVER_RESET:
      failSafeStop();
      goSafePose();        // 机械杆回安全位
      resetVision();
      resetDistance();
      resetStall();
      g_qrMismatchCount = 0;
      g_crossCount      = 0;
      g_lostMs          = 0;
      g_allBlackMs      = 0;
      break;
    case ESTOP:
      failSafeStop();
      holdPosition();
      break;
  }
}

void enterFault(FaultCode code) {
  // 已在故障暂停/急停时不再重复进入
  if (g_state == FAULT_PAUSE || g_state == ESTOP) return;
  g_fault = code;
  Serial.print(F("[FAULT] 故障码="));
  Serial.println((int)code);
  enterState(FAULT_PAUSE);
}

// ==================== 急停处理（最高优先级） ====================
void handleEstop() {
  if (isEstopPressed()) {
    if (g_state != ESTOP) {
      Serial.println(F("[ESTOP] 急停触发！"));
      enterState(ESTOP);
    }
    return;
  }

  // 松开急停后按复位 → 重新自检
  if (g_state == ESTOP && wasResetPressed()) {
    Serial.println(F("[ESTOP] 松开急停并按复位，恢复自检"));
    enterState(RECOVER_RESET);
  }
}

// ==================== 手柄监管键（接管/复位） ====================
void handleSupervisorKeys() {
  // 自动状态下摇杆无效，只响应接管；FAULT_PAUSE/MANUAL_TAKEOVER 响应接管与复位
  bool autoState = (g_state >= SELF_CHECK && g_state <= DONE);

  if (wasTakeoverPressed()) {
    if (autoState || g_state == FAULT_PAUSE || g_state == DONE) {
      Serial.println(F("[PS2] 接管 -> MANUAL_TAKEOVER"));
      enterState(MANUAL_TAKEOVER);
      return;
    }
  }

  if (wasResetPressed()) {
    if (g_state == FAULT_PAUSE || g_state == MANUAL_TAKEOVER || g_state == DONE) {
      Serial.println(F("[PS2] 复位确认 -> RECOVER_RESET"));
      enterState(RECOVER_RESET);
      return;
    }
  }
}

// ==================== 运行时故障检测 ====================
void checkRuntimeFaults() {
  bool autoState = (g_state >= SELF_CHECK && g_state <= DONE);

  // 电池低压：自动态与手动态均需检测
  if (autoState || g_state == MANUAL_TAKEOVER) {
    if (readBatteryVoltage() < BATT_LOW_VOLTAGE) {
      enterFault(FAULT_BATTERY_LOW);
      return;
    }
  }

  // 电机堵转：仅自动态（手动态允许操作者脱困，不强制打断）
  if (autoState && isStalled()) {
    enterFault(FAULT_MOTOR_STALL);
    return;
  }

  // OpenMV 串口丢失：依赖视觉的阶段检测
  if (g_state == ZONE_ALIGN || g_state == QR_VERIFY || g_state == SELF_CHECK) {
    if (visionTimeout()) {
      enterFault(FAULT_SERIAL_LOST);
      return;
    }
  }
}

// ==================== 自动状态机分派 ====================
void runStateMachine() {
  switch (g_state) {
    case SELF_CHECK:    doSelfCheck();    break;
    case ZONE_ALIGN:    doZoneAlign();    break;
    case QR_VERIFY:     doQrVerify();     break;
    case HOOK_PICK:     doHookPick();     break;
    case LINE_FOLLOW:   doLineFollow();   break;
    case END_DETECT:    doEndDetect();    break;
    case UNHOOK_PLACE:  doUnhookPlace();  break;
    case DONE:          doDone();         break;
    case FAULT_PAUSE:   failSafeStop(); holdPosition(); break;   // 不自动继续
    case MANUAL_TAKEOVER: doManualTakeover(); break;
    case RECOVER_RESET: enterState(SELF_CHECK); break;           // 复位动作完成，重新自检
    case ESTOP:         failSafeStop(); holdPosition(); break;
  }
}

// ---------------- 1. 自检 ----------------
void doSelfCheck() {
  unsigned long elapsed = millis() - g_stateEnterMs;

  // 电池电压
  if (readBatteryVoltage() < BATT_LOW_VOLTAGE) {
    enterFault(FAULT_BATTERY_LOW);
    return;
  }
  // PS2 接收器
  if (!ps2Connected()) {
    enterFault(FAULT_SELF_CHECK);
    return;
  }
  // 机械杆中位/限位：安全位角度应在合法范围内
  int lift = getLiftAngle(), ext = getExtendAngle();
  if (lift < SERVO_ANGLE_MIN || lift > SERVO_ANGLE_MAX ||
      ext  < SERVO_ANGLE_MIN || ext  > SERVO_ANGLE_MAX) {
    enterFault(FAULT_LIMIT_ERROR);
    return;
  }
  // OpenMV 串口：等待首帧数据（NONE 或 QR 均可，证明串口通畅）
  if (visionTimeout() && elapsed >= SELF_CHECK_TIMEOUT_MS) {
    enterFault(FAULT_SERIAL_LOST);
    return;
  }

  // 全部通过且稳定观察窗口到达 → 进入识别区对准
  if (elapsed >= SELF_CHECK_TIMEOUT_MS) {
    enterState(ZONE_ALIGN);
  }
}

// ---------------- 2. 识别区对准 ----------------
void doZoneAlign() {
  unsigned long elapsed = millis() - g_stateEnterMs;
  if (elapsed >= QR_ALIGN_TIMEOUT_MS) {
    enterFault(FAULT_VISION_TIMEOUT);
    return;
  }

  // 二维码稳定且居中 → 进入校验
  if (qrReady()) {
    int errX = getAlignErrorX();
    if (abs(errX) <= QR_CENTER_TOLERANCE) {
      enterState(QR_VERIFY);
      return;
    }
    // 依据 x 偏差低速小步转向微调（errX>0 表示二维码偏右，需右转）
    float turnRpm = constrain(errX * 0.5f, -ALIGN_TARGET_RPM, ALIGN_TARGET_RPM);
    int leftRpm  = (int)(ALIGN_TARGET_RPM + turnRpm);
    int rightRpm = (int)(ALIGN_TARGET_RPM - turnRpm);
    setWheelPWM(speedPID(0, leftRpm), speedPID(1, rightRpm));
  } else {
    // 未识别到二维码：低速小步前后搜索
    static bool s_forward = true;
    static unsigned long s_stepMs = 0;
    if (millis() - s_stepMs >= 400) {
      s_forward = !s_forward;
      s_stepMs = millis();
    }
    int rpm = s_forward ? (int)ALIGN_TARGET_RPM : -(int)ALIGN_TARGET_RPM;
    setWheelPWM(speedPID(0, rpm), speedPID(1, rpm));
  }
}

// ---------------- 3. 二维码校验 ----------------
void doQrVerify() {
  unsigned long elapsed = millis() - g_stateEnterMs;
  if (elapsed >= QR_VERIFY_TIMEOUT_MS) {
    enterFault(FAULT_QR_MISMATCH);
    return;
  }

  if (qrMatched()) {
    g_qrMismatchCount = 0;
    enterState(HOOK_PICK);
    return;
  }

  // 稳定识别到二维码但不匹配目标 ID
  if (qrReady()) {
    g_qrMismatchCount++;
    if (g_qrMismatchCount >= QR_MISMATCH_MAX) {
      enterFault(FAULT_QR_MISMATCH);
    } else {
      enterState(ZONE_ALIGN);   // 重新对准
    }
  }
  // 若失去稳定二维码，保持在 QR_VERIFY 等待至超时
}

// ---------------- 4. 钩取 ----------------
void doHookPick() {
  if (!g_actionStarted) {
    hookPickSequence();
    g_actionStarted = true;
  }
  if (hasFault()) {
    enterFault(FAULT_HOOK_TIMEOUT);
    return;
  }
  if (sequenceDone()) {
    enterState(LINE_FOLLOW);
    return;
  }
  // 总动作超时保护（5 步 × 单步超时 + 余量）
  if (millis() - g_actionStartMs > PICK_TOTAL_TIMEOUT_MS) {
    enterFault(FAULT_HOOK_TIMEOUT);
  }
}

// ---------------- 5. 循线跑图 ----------------
void doLineFollow() {
  // 丢线判定：全白累计超时直接上报故障，不长时间自行搜索
  if (isLost()) {
    g_lostMs += CONTROL_INTERVAL_MS;
    if (g_lostMs >= LINE_LOST_TIMEOUT_MS) {
      enterFault(FAULT_LINE_LOST);
      return;
    }
  } else {
    g_lostMs = 0;
  }

  // 持续全黑判定异常（穿越横线为短暂全黑，由上升沿计数区分）
  if (isAllBlack()) {
    g_allBlackMs += CONTROL_INTERVAL_MS;
    if (g_allBlackMs >= LINE_ALLBLACK_TIMEOUT_MS) {
      enterFault(FAULT_LINE_ABNORMAL);
      return;
    }
  } else {
    g_allBlackMs = 0;
  }

  // 横线/路口计数，达到终点阈值 → 终点检测
  if (detectCross()) {
    g_crossCount++;
    if (g_crossCount >= FINISH_CROSS_COUNT) {
      enterState(END_DETECT);
      return;
    }
  }

  // 5 路 PID 转向 + 编码器速度闭环（差速左右轮目标转速）
  float turn = linePID();
  int leftRpm  = (int)constrain(LINE_TARGET_RPM + turn * TURN_RPM_SCALE,
                                -LINE_TARGET_RPM, LINE_TARGET_RPM * 2);
  int rightRpm = (int)constrain(LINE_TARGET_RPM - turn * TURN_RPM_SCALE,
                                -LINE_TARGET_RPM, LINE_TARGET_RPM * 2);
  setWheelPWM(speedPID(0, leftRpm), speedPID(1, rightRpm));
}

// ---------------- 6. 终点检测与确认 ----------------
void doEndDetect() {
  unsigned long elapsed = millis() - g_stateEnterMs;
  if (elapsed >= END_DETECT_TIMEOUT_MS) {
    enterFault(FAULT_END_TIMEOUT);
    return;
  }
  // 减速停车并确认稳定到达（无丢线/堵转）→ 脱钩放置
  stopBrake();
  if (!isLost() && elapsed >= END_CONFIRM_MS) {
    enterState(UNHOOK_PLACE);
  }
}

// ---------------- 7. 脱钩放置 ----------------
void doUnhookPlace() {
  if (!g_actionStarted) {
    unhookPlaceSequence();
    g_actionStarted = true;
  }
  if (hasFault()) {
    enterFault(FAULT_HOOK_TIMEOUT);
    return;
  }
  if (sequenceDone()) {
    enterState(DONE);
    return;
  }
  if (millis() - g_actionStartMs > PLACE_TOTAL_TIMEOUT_MS) {
    enterFault(FAULT_HOOK_TIMEOUT);
  }
}

// ---------------- 8. 完成 ----------------
void doDone() {
  failSafeStop();
  // 完成提示：蜂鸣器短响一次，LED 常亮（由 updateIndicators 处理）
  if (!g_doneBeeped) {
    digitalWrite(PIN_BUZZER, HIGH);
    delay(150);
    digitalWrite(PIN_BUZZER, LOW);
    g_doneBeeped = true;
  }
}

// ---------------- 手动接管 ----------------
void doManualTakeover() {
  int leftRpm = 0, rightRpm = 0;
  manualDrive(leftRpm, rightRpm);
  setWheelPWM(speedPID(0, leftRpm), speedPID(1, rightRpm));
  manualHook();
}

// ==================== 指示与工具函数 ====================
void updateIndicators() {
  unsigned long t = millis();
  if (g_state == ESTOP || g_state == FAULT_PAUSE) {
    // 故障/急停：蜂鸣间歇鸣叫 + LED 快闪
    bool on = (t / 250) % 2 == 0;
    digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
    digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
  } else if (g_state == DONE) {
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_STATUS_LED, HIGH);
  } else if (g_state == MANUAL_TAKEOVER) {
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_STATUS_LED, (t / 500) % 2 == 0 ? HIGH : LOW);
  } else {
    digitalWrite(PIN_BUZZER, LOW);
    digitalWrite(PIN_STATUS_LED, HIGH);
  }
}

float readBatteryVoltage() {
  int adc = analogRead(PIN_BATT_ADC);
  return (adc * BATT_ADC_VREF / 1023.0f) * BATT_DIVIDER_RATIO;
}

const char* stateName(State s) {
  switch (s) {
    case SELF_CHECK:      return "SELF_CHECK";
    case ZONE_ALIGN:      return "ZONE_ALIGN";
    case QR_VERIFY:       return "QR_VERIFY";
    case HOOK_PICK:       return "HOOK_PICK";
    case LINE_FOLLOW:     return "LINE_FOLLOW";
    case END_DETECT:      return "END_DETECT";
    case UNHOOK_PLACE:    return "UNHOOK_PLACE";
    case DONE:            return "DONE";
    case FAULT_PAUSE:     return "FAULT_PAUSE";
    case MANUAL_TAKEOVER: return "MANUAL_TAKEOVER";
    case RECOVER_RESET:   return "RECOVER_RESET";
    case ESTOP:           return "ESTOP";
    default:              return "UNKNOWN";
  }
}
