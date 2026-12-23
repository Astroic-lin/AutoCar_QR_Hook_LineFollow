/**
 * @file ps2_control.cpp
 * @brief PS2 手柄轮询与按键映射实现
 *
 * 按键定义（详见 README.txt）：
 *   PSB_RED（○红）     急停，任意状态生效，最高优先级
 *   PSB_PINK（□粉）    接管 → MANUAL_TAKEOVER
 *   PSB_START          复位确认 → RECOVER_RESET
 *   左摇杆 LY / LX     手动底盘前进后退 / 左右差速
 *   PAD_UP / PAD_DOWN  机械杆升降（连续调节）
 *   PAD_LEFT / PAD_RIGHT 机械杆伸缩（连续调节）
 *   PSB_L1 / PSB_R1    手动钩住 / 脱钩
 *
 * 自动态下摇杆输入完全忽略，仅急停/接管键生效（由主状态机保证）。
 */

#include "ps2_control.h"
#include "hook_mechanism.h"
#include "PS2X_lib.h"

namespace {
  PS2X ps2x;                     ///< PS2 手柄对象
  bool  g_connected = false;
  int   g_error = 0;

  bool  g_estop    = false;      ///< 急停键状态（按住为 true）
  bool  g_takeover = false;      ///< 本周期接管键上升沿
  bool  g_reset    = false;      ///< 本周期复位键上升沿

  int   g_ly = 128, g_lx = 128;  ///< 左摇杆（中位 128）
  bool  g_up = false, g_down = false, g_left = false, g_right = false;
  bool  g_l1 = false, g_r1 = false;

  unsigned long g_lastPollMs = 0;
  const unsigned long POLL_INTERVAL_MS = 50;   ///< PS2 轮询间隔
  const int STICK_DEADZONE = 12;               ///< 摇杆死区
  const int HOOK_MANUAL_STEP = 3;              ///< 手动机械杆每次调节角度（度/周期）

  int applyDeadzone(int raw) {
    int d = raw - 128;
    if (abs(d) < STICK_DEADZONE) return 0;
    return d;
  }
}

void ps2Init() {
  // 参数：CLK, CMD, SEL, DAT, 压力模式, 震动模式
  g_error = ps2x.config_gamepad(PS2_CLK, PS2_CMD, PS2_SEL, PS2_DAT, false, false);
  g_connected = (g_error == 0);
  g_lastPollMs = 0;
}

void ps2Poll() {
  if (!g_connected) return;

  unsigned long now = millis();
  if (now - g_lastPollMs < POLL_INTERVAL_MS) return;   // 限频轮询，保留边沿标志供主循环消费
  g_lastPollMs = now;

  g_takeover = false;
  g_reset    = false;

  // 读取全部按键/摇杆状态
  ps2x.read_gamepad();

  g_estop    = ps2x.Button(PSB_RED);
  g_takeover = ps2x.ButtonPressed(PSB_PINK);
  g_reset    = ps2x.ButtonPressed(PSB_START);

  g_ly = ps2x.Analog(PSS_LY);
  g_lx = ps2x.Analog(PSS_LX);
  g_up    = ps2x.Button(PSB_PAD_UP);
  g_down  = ps2x.Button(PSB_PAD_DOWN);
  g_left  = ps2x.Button(PSB_PAD_LEFT);
  g_right = ps2x.Button(PSB_PAD_RIGHT);
  g_l1    = ps2x.ButtonPressed(PSB_L1);
  g_r1    = ps2x.ButtonPressed(PSB_R1);
}

bool ps2Connected()       { return g_connected; }
bool isEstopPressed()     { return g_estop; }
bool wasTakeoverPressed() { return g_takeover; }
bool wasResetPressed()    { return g_reset; }

void manualDrive(int &leftRpm, int &rightRpm) {
  // 摇杆推上（LY 减小）为前进，推下（LY 增大）为后退
  int ly = applyDeadzone(g_ly);
  int lx = applyDeadzone(g_lx);

  float linearRpm = -((float)ly / 127.0f) * MANUAL_MAX_RPM;     // LY<128 → 前进（正）
  float turnRpm   =  ((float)lx / 127.0f) * (MANUAL_MAX_RPM * 0.6f);  // LX>128 → 右转

  leftRpm  = (int)constrain(linearRpm + turnRpm, -MANUAL_MAX_RPM, MANUAL_MAX_RPM);
  rightRpm = (int)constrain(linearRpm - turnRpm, -MANUAL_MAX_RPM, MANUAL_MAX_RPM);
}

void manualHook() {
  int liftDelta = 0, extendDelta = 0;
  if (g_up)    liftDelta -= HOOK_MANUAL_STEP;    // 抬升
  if (g_down)  liftDelta += HOOK_MANUAL_STEP;    // 下降
  if (g_left)  extendDelta -= HOOK_MANUAL_STEP;  // 缩回
  if (g_right) extendDelta += HOOK_MANUAL_STEP;  // 伸出
  if (liftDelta != 0 || extendDelta != 0) {
    manualAdjust(liftDelta, extendDelta);
  }
  if (g_l1) manualHookPose();
  if (g_r1) manualUnhookPose();
}
