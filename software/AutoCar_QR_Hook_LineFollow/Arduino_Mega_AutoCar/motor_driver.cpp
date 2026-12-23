/**
 * @file motor_driver.cpp
 * @brief TB6612FNG 双电机驱动实现
 *
 * TB6612 每路真值表：
 *   IN1=1 IN2=0 → 正转；IN1=0 IN2=1 → 反转；
 *   IN1=1 IN2=1 → 短路制动（刹车）；IN1=0 IN2=0 → 滑行停止。
 *   STBY=1 使能芯片，STBY=0 待机。
 */

#include "motor_driver.h"

namespace {
  int g_leftPWM  = 0;   ///< 当前左轮输出 PWM（带符号，正为前进）
  int g_rightPWM = 0;   ///< 当前右轮输出 PWM（带符号，正为前进）

  /** @brief 写单路方向与 PWM；pwm==0 时滑行 */
  void writeWheel(uint8_t in1, uint8_t in2, uint8_t pwmPin, int pwm) {
    if (pwm > 0) {
      digitalWrite(in1, HIGH);
      digitalWrite(in2, LOW);
      analogWrite(pwmPin, pwm);
    } else if (pwm < 0) {
      digitalWrite(in1, LOW);
      digitalWrite(in2, HIGH);
      analogWrite(pwmPin, -pwm);
    } else {
      digitalWrite(in1, LOW);
      digitalWrite(in2, LOW);
      analogWrite(pwmPin, 0);
    }
  }

  /** @brief 制动单路（IN1=IN2=HIGH，PWM=0） */
  void brakeWheel(uint8_t in1, uint8_t in2, uint8_t pwmPin) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, 0);
  }
}

void motorInit() {
  pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);

  digitalWrite(PIN_STBY, HIGH);   // 使能驱动芯片
  failSafeStop();                 // 上电默认停止，避免电机误动作
}

void setWheelPWM(int left, int right) {
  // 限幅，防止越界写入
  left  = constrain(left,  -PWM_MAX, PWM_MAX);
  right = constrain(right, -PWM_MAX, PWM_MAX);

  // 低于启动阈值的小 PWM 归零，避免电机发热抖动（需实车标定）
  if (left  > 0 && left  < PWM_MIN_START) left  = 0;
  if (left  < 0 && left  > -PWM_MIN_START) left = 0;
  if (right > 0 && right < PWM_MIN_START) right = 0;
  if (right < 0 && right > -PWM_MIN_START) right = 0;

  g_leftPWM  = left;
  g_rightPWM = right;
  writeWheel(PIN_AIN1, PIN_AIN2, PIN_PWMA, left);
  writeWheel(PIN_BIN1, PIN_BIN2, PIN_PWMB, right);
}

void drive(int v, int turn) {
  // 差速混控：turn > 0 右转 → 左轮加速、右轮减速
  int left  = v + turn;
  int right = v - turn;
  setWheelPWM(left, right);
}

void stopBrake() {
  g_leftPWM  = 0;
  g_rightPWM = 0;
  brakeWheel(PIN_AIN1, PIN_AIN2, PIN_PWMA);
  brakeWheel(PIN_BIN1, PIN_BIN2, PIN_PWMB);
}

void failSafeStop() {
  g_leftPWM  = 0;
  g_rightPWM = 0;
  brakeWheel(PIN_AIN1, PIN_AIN2, PIN_PWMA);
  brakeWheel(PIN_BIN1, PIN_BIN2, PIN_PWMB);
}

int getLeftPWM()  { return g_leftPWM; }
int getRightPWM() { return g_rightPWM; }

bool isDriving() {
  return (g_leftPWM != 0) || (g_rightPWM != 0);
}
