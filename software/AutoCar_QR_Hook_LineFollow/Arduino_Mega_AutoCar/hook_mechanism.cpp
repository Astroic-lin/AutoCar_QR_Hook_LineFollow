/**
 * @file hook_mechanism.cpp
 * @brief 机械杆动作队列实现（millis() 非阻塞推进，每步设到位稳定时间与超时）
 *
 * 动作队列用“姿态表”描述：每一步是一组 (升降角度, 伸缩角度)。
 * 故障或急停时调用 holdPosition()，仅停止队列推进、不再写舵机，保持当前角度。
 */

#include "hook_mechanism.h"
#include <Servo.h>

namespace {

  Servo g_liftServo;        ///< 升降舵机
  Servo g_extendServo;      ///< 伸缩舵机

  int g_liftAngle   = LIFT_SAFE_ANGLE;      ///< 当前升降角度
  int g_extendAngle = EXTEND_SAFE_ANGLE;    ///< 当前伸缩角度

  struct Pose {
    int lift;
    int extend;
  };

  // 钩取序列：伸出 → 下降对准 → 钩住 → 抬升 → 缩回安全位
  const Pose PICK_STEPS[] = {
    { LIFT_HIGH_ANGLE, EXTEND_OUT_ANGLE },
    { LIFT_DOWN_ANGLE, EXTEND_OUT_ANGLE },
    { LIFT_HOOK_ANGLE, EXTEND_OUT_ANGLE },
    { LIFT_HIGH_ANGLE, EXTEND_OUT_ANGLE },
    { LIFT_SAFE_ANGLE, EXTEND_SAFE_ANGLE }
  };
  const int PICK_STEP_COUNT = (int)(sizeof(PICK_STEPS) / sizeof(PICK_STEPS[0]));

  // 脱钩序列：下降/伸出到脱钩位 → 脱钩 → 缩回 → 抬升回安全位
  const Pose PLACE_STEPS[] = {
    { LIFT_DOWN_ANGLE,   EXTEND_OUT_ANGLE },
    { LIFT_UNHOOK_ANGLE, EXTEND_UNHOOK_ANGLE },
    { LIFT_UNHOOK_ANGLE, EXTEND_SAFE_ANGLE },
    { LIFT_SAFE_ANGLE,   EXTEND_SAFE_ANGLE }
  };
  const int PLACE_STEP_COUNT = (int)(sizeof(PLACE_STEPS) / sizeof(PLACE_STEPS[0]));

  bool g_running        = false;
  bool g_done           = false;
  bool g_fault          = false;
  const Pose *g_steps   = nullptr;
  int  g_stepCount      = 0;
  int  g_stepIndex      = 0;
  unsigned long g_stepStartMs = 0;   ///< 当前步开始时刻；0 表示该步尚未写入

  /** @brief 校验角度是否在限位内并写入舵机；越界置故障标志 */
  void applyPose(int lift, int extend) {
    if (lift < SERVO_ANGLE_MIN || lift > SERVO_ANGLE_MAX ||
        extend < SERVO_ANGLE_MIN || extend > SERVO_ANGLE_MAX) {
      g_fault = true;   // 限位异常
      return;
    }
    g_liftAngle   = lift;
    g_extendAngle = extend;
    g_liftServo.write(g_liftAngle);
    g_extendServo.write(g_extendAngle);
  }

  void startSequence(const Pose *steps, int count) {
    g_steps      = steps;
    g_stepCount  = count;
    g_stepIndex  = 0;
    g_stepStartMs = 0;
    g_running    = true;
    g_done       = false;
    g_fault      = false;
  }
}

void hookInit() {
  g_liftServo.attach(PIN_SERVO_LIFT);
  g_extendServo.attach(PIN_SERVO_EXTEND);
  g_running = false;
  g_done    = false;
  g_fault   = false;
  g_liftAngle   = LIFT_SAFE_ANGLE;
  g_extendAngle = EXTEND_SAFE_ANGLE;
  applyPose(g_liftAngle, g_extendAngle);   // 上电回安全位
}

void extendRod() { if (!g_running) applyPose(g_liftAngle, EXTEND_OUT_ANGLE); }
void retractRod(){ if (!g_running) applyPose(g_liftAngle, EXTEND_SAFE_ANGLE); }
void liftRod()   { if (!g_running) applyPose(LIFT_SAFE_ANGLE, g_extendAngle); }
void lowerRod()  { if (!g_running) applyPose(LIFT_DOWN_ANGLE, g_extendAngle); }

void hookPickSequence()    { startSequence(PICK_STEPS,  PICK_STEP_COUNT); }
void unhookPlaceSequence() { startSequence(PLACE_STEPS, PLACE_STEP_COUNT); }

void holdPosition() {
  // 仅停止队列推进，不再写舵机，保持当前角度
  g_running = false;
  g_done    = false;
}

void goSafePose() {
  g_running = false;
  g_done    = false;
  applyPose(LIFT_SAFE_ANGLE, EXTEND_SAFE_ANGLE);
}

void update() {
  if (!g_running || g_steps == nullptr) return;

  unsigned long now = millis();

  // 进入新步：写入姿态并记录起始时间
  if (g_stepStartMs == 0) {
    applyPose(g_steps[g_stepIndex].lift, g_steps[g_stepIndex].extend);
    if (g_fault) { g_running = false; return; }
    g_stepStartMs = now;
    return;
  }

  unsigned long elapsed = now - g_stepStartMs;

  // 超时判定
  if (elapsed >= HOOK_STEP_TIMEOUT_MS) {
    g_fault   = true;
    g_running = false;
    return;
  }

  // 到位稳定时间到达，进入下一步
  if (elapsed >= HOOK_STEP_SETTLE_MS) {
    g_stepIndex++;
    g_stepStartMs = 0;
    if (g_stepIndex >= g_stepCount) {
      g_running = false;
      g_done    = true;
    }
  }
}

bool isBusy()        { return g_running; }
bool sequenceDone()  { return g_done; }
bool hasFault()      { return g_fault; }
void clearFault()    { g_fault = false; }

void manualAdjust(int liftDelta, int extendDelta) {
  if (g_running) return;   // 自动动作执行中禁止手动写入
  applyPose(g_liftAngle + liftDelta, g_extendAngle + extendDelta);
}

void manualHookPose()   { if (!g_running) applyPose(LIFT_HOOK_ANGLE, EXTEND_OUT_ANGLE); }
void manualUnhookPose() { if (!g_running) applyPose(LIFT_UNHOOK_ANGLE, EXTEND_UNHOOK_ANGLE); }

int getLiftAngle()   { return g_liftAngle; }
int getExtendAngle() { return g_extendAngle; }
