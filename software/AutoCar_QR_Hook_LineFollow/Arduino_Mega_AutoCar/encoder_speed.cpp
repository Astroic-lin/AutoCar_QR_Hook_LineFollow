/**
 * @file encoder_speed.cpp
 * @brief 编码器测速与速度闭环实现
 *
 * 里程与转速换算：
 *   编码器装在电机轴，减速比 1:20，故输出轴（车轮）每转脉冲数 = ENCODER_PPR * GEAR_RATIO。
 *   车轮转速 rpm = 采样周期脉冲数 / 每转脉冲数 * (1000 / 周期ms) * 60。
 *   里程 = 累计脉冲数 / 每转脉冲数 * π * 轮径。
 */

#include "encoder_speed.h"
#include "motor_driver.h"

namespace {

  volatile long g_leftCount  = 0;   ///< 左编码器累计脉冲（中断中修改）
  volatile long g_rightCount = 0;   ///< 右编码器累计脉冲（中断中修改）

  float g_leftRpm  = 0.0f;
  float g_rightRpm = 0.0f;
  float g_distance = 0.0f;          ///< 累计里程（米）
  bool  g_stalled  = false;
  unsigned long g_stallTimer = 0;   ///< 堵转持续时间累计（ms）

  unsigned long g_lastSampleMs = 0; ///< 上次采样时刻，用于计算真实 dt

  /**
   * @brief 增量式速度 PID（借鉴指导老师 pid.h 思路）
   * 输出限幅 [-1, 1]，由调用方换算为 PWM。
   */
  class IncrementPID {
   public:
    IncrementPID(float kp, float ki, float kd, float outMin, float outMax)
      : kp_(kp), ki_(ki), kd_(kd), outMin_(outMin), outMax_(outMax) { reset(); }

    void reset() {
      u_ = 0.0f; err0_ = 0.0f; err1_ = 0.0f; err2_ = 0.0f;
      lastMs_ = millis();
    }

    float run(float err) {
      unsigned long now = millis();
      float dt = ((float)(now - lastMs_)) / 1000.0f + 0.0001f;
      lastMs_ = now;
      if (dt > 0.05f) dt = 0.05f;   // 限幅防积分爆炸

      err2_ = err1_; err1_ = err0_; err0_ = err;
      float du = kp_ * (err0_ - err1_)
               + ki_ * dt * err0_
               + (kd_ / dt) * (err0_ - 2.0f * err1_ + err2_);
      u_ += du;
      if (u_ > outMax_) u_ = outMax_;
      else if (u_ < outMin_) u_ = outMin_;
      return u_;
    }

   private:
    float kp_, ki_, kd_, outMin_, outMax_;
    float u_, err0_, err1_, err2_;
    unsigned long lastMs_;
  };

  IncrementPID g_pidLeft(SPEED_KP, SPEED_KI, SPEED_KD, -1.0f, 1.0f);
  IncrementPID g_pidRight(SPEED_KP, SPEED_KI, SPEED_KD, -1.0f, 1.0f);

  /** @brief AB 相解码：A 相上升沿触发，B 相电平决定转向 */
  void isrLeft() {
    if (digitalRead(PIN_ENC_LEFT_B) == LOW) g_leftCount++;
    else                                    g_leftCount--;
  }

  void isrRight() {
    if (digitalRead(PIN_ENC_RIGHT_B) == LOW) g_rightCount++;
    else                                     g_rightCount--;
  }

  /** @brief 读取并清零中断计数（临界区短暂关中断，保证原子性） */
  void takeCounts(long &left, long &right) {
    noInterrupts();
    left  = g_leftCount;
    right = g_rightCount;
    g_leftCount  = 0;
    g_rightCount = 0;
    interrupts();
  }
}

void encoderInit() {
  pinMode(PIN_ENC_LEFT_A,  INPUT_PULLUP);
  pinMode(PIN_ENC_LEFT_B,  INPUT_PULLUP);
  pinMode(PIN_ENC_RIGHT_A, INPUT_PULLUP);
  pinMode(PIN_ENC_RIGHT_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT_A),  isrLeft,  RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT_A), isrRight, RISING);

  g_lastSampleMs = millis();
  g_pidLeft.reset();
  g_pidRight.reset();
}

void updateSpeed() {
  long dl = 0, dr = 0;
  takeCounts(dl, dr);

  unsigned long now = millis();
  unsigned long dtMs = now - g_lastSampleMs;
  g_lastSampleMs = now;
  if (dtMs == 0) dtMs = CONTROL_INTERVAL_MS;   // 防止除零

  // 计算输出轴转速（rpm）
  float pulsesPerRev = (float)PULSES_PER_WHEEL_REV;
  g_leftRpm  = ((float)dl / pulsesPerRev) * (1000.0f / dtMs) * 60.0f;
  g_rightRpm = ((float)dr / pulsesPerRev) * (1000.0f / dtMs) * 60.0f;

  // 累计里程：取左右轮平均，抑制单侧打滑误差
  float dlMeters = ((float)dl / pulsesPerRev) * 3.1415926f * WHEEL_DIAMETER_M;
  float drMeters = ((float)dr / pulsesPerRev) * 3.1415926f * WHEEL_DIAMETER_M;
  g_distance += (dlMeters + drMeters) * 0.5f;

  // 堵转检测：有输出但几乎没有脉冲
  bool leftStall  = (abs(getLeftPWM())  >= PWM_MIN_START) && (abs(dl) < STALL_PULSE_THRESHOLD);
  bool rightStall = (abs(getRightPWM()) >= PWM_MIN_START) && (abs(dr) < STALL_PULSE_THRESHOLD);
  if (isDriving() && (leftStall || rightStall)) {
    g_stallTimer += dtMs;
    if (g_stallTimer >= STALL_TIME_MS) g_stalled = true;
  } else {
    g_stallTimer = 0;
    g_stalled = false;
  }
}

int speedPID(uint8_t wheel, float targetRpm) {
  float current = (wheel == 0) ? g_leftRpm : g_rightRpm;
  IncrementPID &pid = (wheel == 0) ? g_pidLeft : g_pidRight;
  float out = pid.run(targetRpm - current);   // [-1, 1]
  int pwm = (int)(out * SPEED_PID_TO_PWM);
  return constrain(pwm, -PWM_MAX, PWM_MAX);
}

float getLeftRpm()  { return g_leftRpm; }
float getRightRpm() { return g_rightRpm; }
float getDistance() { return g_distance; }

void resetDistance() {
  g_distance = 0.0f;
}

bool isStalled() {
  return g_stalled;
}

void resetStall() {
  g_stalled = false;
  g_stallTimer = 0;
}
