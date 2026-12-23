/**
 * @file line_follow.cpp
 * @brief 5 路红外循迹与 PID 转向实现
 *
 * 黑线电平约定：LM393 模块常见为“检测到黑线输出 HIGH”，
 *               若你的模块相反，将 LINE_BLACK_LEVEL 改为 LOW 即可。
 * 偏差约定：LINE_WEIGHTS 左负右正，偏差 > 0 表示黑线偏右，需右转（turn > 0）。
 */

#include "line_follow.h"

#define LINE_BLACK_LEVEL HIGH     ///< 黑线对应的数字电平（按实际模块可改）

namespace {
  const uint8_t s_pins[LINE_SENSOR_COUNT] = {
    PIN_LINE_0, PIN_LINE_1, PIN_LINE_2, PIN_LINE_3, PIN_LINE_4
  };

  bool  g_black[LINE_SENSOR_COUNT] = { false };
  float g_deviation = 0.0f;
  bool  g_lost      = false;   ///< 全白：无一路检测到黑线
  bool  g_allBlack  = false;   ///< 全黑：全部检测到黑线

  // 位置式 PID 状态（借鉴指导老师 DirectionPID.h 思路）
  float g_integral    = 0.0f;
  float g_lastError   = 0.0f;
  unsigned long g_lastPidMs = 0;

  // 横线/路口检测状态
  unsigned long g_lastCrossMs = 0;
  bool  g_prevAllBlack = false;                   ///< 上一周期是否全黑（用于上升沿判定）
  const unsigned long CROSS_COOLDOWN_MS = 400;   ///< 防止同一条横线重复计数（需实车标定）
}

void lineInit() {
  for (int i = 0; i < LINE_SENSOR_COUNT; ++i) {
    pinMode(s_pins[i], INPUT);
  }
  g_integral = 0.0f;
  g_lastError = 0.0f;
  g_lastPidMs = millis();
  g_lastCrossMs = 0;
  g_prevAllBlack = false;
}

void readLine() {
  int count = 0;
  float sum = 0.0f;
  for (int i = 0; i < LINE_SENSOR_COUNT; ++i) {
    g_black[i] = (digitalRead(s_pins[i]) == LINE_BLACK_LEVEL);
    if (g_black[i]) {
      sum += LINE_WEIGHTS[i];
      ++count;
    }
  }

  g_deviation = (count > 0) ? (sum / count) : 0.0f;
  g_lost      = (count == 0);                          // 全白 → 丢线
  g_allBlack  = (count == LINE_SENSOR_COUNT);          // 全黑 → 异常/横线
}

float linePID() {
  unsigned long now = millis();
  float dt = ((float)(now - g_lastPidMs)) / 1000.0f;
  g_lastPidMs = now;
  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.05f)  dt = 0.05f;

  float error = g_deviation;
  g_integral += error * dt;
  g_integral = constrain(g_integral, -10.0f, 10.0f);   // 积分限幅防饱和
  float p = LINE_KP * error;
  float i = LINE_KI * g_integral;
  float d = LINE_KD * (error - g_lastError) / dt;
  g_lastError = error;

  float turn = p + i + d;
  return constrain(turn, -TURN_LIMIT, TURN_LIMIT);
}

bool detectCross() {
  unsigned long now = millis();
  // 采用“全黑上升沿”判定横线/路口：由非全黑进入全黑时计一次，
  // 避免沿黑线行驶时中间传感器常黑造成重复误计数；配合冷却时间防抖。
  bool rising = g_allBlack && !g_prevAllBlack;
  g_prevAllBlack = g_allBlack;
  if (rising && (now - g_lastCrossMs >= CROSS_COOLDOWN_MS)) {
    g_lastCrossMs = now;
    return true;
  }
  return false;
}

bool isLost()     { return g_lost; }
bool isAllBlack() { return g_allBlack; }
float getDeviation() { return g_deviation; }

void getRaw(bool out[LINE_SENSOR_COUNT]) {
  for (int i = 0; i < LINE_SENSOR_COUNT; ++i) out[i] = g_black[i];
}
