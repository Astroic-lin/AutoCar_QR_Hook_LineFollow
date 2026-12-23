#ifndef VISION_COMM_H
#define VISION_COMM_H

/**
 * @file vision_comm.h
 * @brief 与 OpenMV 的 UART 通信：行缓冲解析、稳定帧确认、目标 ID 比对、超时重试
 */

#include "config.h"

void  visionInit();                          ///< 初始化 Serial1 与解析状态
void  pollVision();                          ///< 每周期轮询并解析串口行数据
bool  parseQR(char *line);                   ///< 解析一行 QR,... 数据，成功返回 true
bool  qrReady();                             ///< 是否已获得连续稳定帧确认的二维码
bool  qrMatched();                           ///< 稳定二维码 payload 是否匹配目标 ID
bool  visionTimeout();                       ///< 视觉识别超时或串口丢失
int   getAlignErrorX();                      ///< 二维码中心相对画面中心的 x 偏差（用于 ZONE_ALIGN）
void  getQR(int &x, int &y, int &w, int &h); ///< 读取稳定二维码的中心坐标与尺寸
const char* getPayload();                    ///< 读取稳定二维码 payload
void  resetVision();                         ///< 清零视觉状态（进入新阶段/复位时调用）

#endif // VISION_COMM_H
