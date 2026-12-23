#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

/**
 * @file line_follow.h
 * @brief 5 路 LM393 红外循迹：偏差计算、PID 转向、丢线/横线/路口识别与故障上报辅助
 */

#include "config.h"

void  lineInit();                 ///< 初始化 5 路循迹引脚
void  readLine();                 ///< 读取 5 路数字量并计算偏差、更新丢线/全黑状态
float linePID();                  ///< 根据当前偏差计算转向量（供差速混控）
bool  detectCross();              ///< 检测到一条新的横线/路口返回 true（带防重复计数冷却）
bool  isLost();                   ///< 当前是否丢线（全白，无传感器看到黑线）
bool  isAllBlack();               ///< 当前是否全黑（异常/横线模式）
float getDeviation();             ///< 获取当前加权偏差（左负右正）
void  getRaw(bool out[LINE_SENSOR_COUNT]);  ///< 读取各路黑线布尔值（true=黑线）

#endif // LINE_FOLLOW_H
