#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

/**
 * @file motor_driver.h
 * @brief TB6612FNG 双路电机驱动：正反转、PWM 调速、差速混控、刹车与 fail-safe 停转
 */

#include "config.h"

void motorInit();                          ///< 初始化 TB6612 方向/PWM/待机引脚
void drive(int v, int turn);               ///< 差速混控：v 线速度 PWM，turn 转向量（>0 右转）
void setWheelPWM(int left, int right);     ///< 直接设置左右轮 PWM（供速度闭环/手动使用）
void stopBrake();                          ///< 正常停车（短路制动）
void failSafeStop();                       ///< 故障/急停立即置零 PWM 并刹车，保证底盘不再输出
int  getLeftPWM();                         ///< 读取当前左轮 PWM（供堵转检测）
int  getRightPWM();                        ///< 读取当前右轮 PWM（供堵转检测）
bool isDriving();                          ///< 左右轮任一有非零输出返回 true

#endif // MOTOR_DRIVER_H
