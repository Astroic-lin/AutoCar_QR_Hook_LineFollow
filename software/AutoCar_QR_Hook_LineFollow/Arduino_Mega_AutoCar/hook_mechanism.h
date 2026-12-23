#ifndef HOOK_MECHANISM_H
#define HOOK_MECHANISM_H

/**
 * @file hook_mechanism.h
 * @brief 3D 打印机械杆控制：升降/伸缩舵机、钩取与脱钩动作序列、动作超时与保持
 *
 * 注意：本机械杆无夹爪开合逻辑，靠钩头穿过物件顶部挂钩实现吊起。
 */

#include "config.h"

void  hookInit();                       ///< 初始化升降/伸缩两路舵机并回安全位
void  extendRod();                      ///< 单独伸出（手动/调试）
void  retractRod();                     ///< 单独缩回（手动/调试）
void  liftRod();                        ///< 单独抬升（手动/调试）
void  lowerRod();                       ///< 单独下降（手动/调试）
void  hookPickSequence();               ///< 启动钩取序列：伸出→下降→钩住→抬升→缩回安全位
void  unhookPlaceSequence();            ///< 启动脱钩序列：下降伸出→脱钩→缩回→抬升安全位
void  holdPosition();                   ///< 保持当前角度，停止正在进行的动作（故障/急停调用）
void  goSafePose();                     ///< 回到安全位（复位时调用）
void  update();                         ///< 每个控制周期推进非阻塞动作队列
bool  isBusy();                         ///< 动作序列是否执行中
bool  sequenceDone();                   ///< 最近一次序列是否成功完成
bool  hasFault();                       ///< 动作是否发生超时或限位异常
void  clearFault();                     ///< 清除动作故障标志
void  manualAdjust(int liftDelta, int extendDelta);  ///< 手动微调升降/伸缩角度
void  manualHookPose();                 ///< 手动到钩挂位
void  manualUnhookPose();               ///< 手动到脱钩位
int   getLiftAngle();                   ///< 当前升降舵机角度
int   getExtendAngle();                 ///< 当前伸缩舵机角度

#endif // HOOK_MECHANISM_H
