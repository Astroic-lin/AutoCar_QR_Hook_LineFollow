#ifndef PS2_CONTROL_H
#define PS2_CONTROL_H

/**
 * @file ps2_control.h
 * @brief PS2 手柄：自动态仅检测急停/接管键；故障暂停下开放摇杆与机械杆手动控制；复位确认
 */

#include "config.h"

void ps2Init();                                  ///< 初始化 PS2 接收器
void ps2Poll();                                  ///< 每控制周期调用，限频轮询手柄并缓存状态
bool ps2Connected();                             ///< PS2 接收器是否连接成功
bool isEstopPressed();                           ///< 急停键当前是否按住（任意状态最高优先级）
bool wasTakeoverPressed();                       ///< 本周期是否出现“接管”按键上升沿
bool wasResetPressed();                          ///< 本周期是否出现“复位”按键上升沿
void manualDrive(int &leftRpm, int &rightRpm);   ///< 手动接管：摇杆映射为左右轮目标转速（rpm）
void manualHook();                               ///< 手动接管：按键控制机械杆升降/伸缩/钩住/脱钩

#endif // PS2_CONTROL_H
