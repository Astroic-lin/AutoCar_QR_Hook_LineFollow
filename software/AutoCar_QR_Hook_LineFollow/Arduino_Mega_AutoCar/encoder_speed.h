#ifndef ENCODER_SPEED_H
#define ENCODER_SPEED_H

/**
 * @file encoder_speed.h
 * @brief 编码器中断计数、测速、速度闭环 PID、里程累计与堵转检测
 */

#include "config.h"

void  encoderInit();                              ///< 初始化编码器引脚与外部中断
void  updateSpeed();                              ///< 每个控制周期调用：采样计数、算转速、累计里程、判堵转
float getLeftRpm();                               ///< 左轮当前转速（rpm，输出轴）
float getRightRpm();                              ///< 右轮当前转速（rpm，输出轴）
int   speedPID(uint8_t wheel, float targetRpm);   ///< 速度闭环：返回该轮应输出 PWM（0=左轮，1=右轮）
float getDistance();                              ///< 累计里程（米，左右轮平均）
void  resetDistance();                            ///< 里程清零
bool  isStalled();                                ///< 是否检测到持续堵转
void  resetStall();                               ///< 清除堵转计时与标志

#endif // ENCODER_SPEED_H
