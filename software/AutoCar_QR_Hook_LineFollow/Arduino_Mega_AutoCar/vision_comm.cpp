/**
 * @file vision_comm.cpp
 * @brief OpenMV 串口协议解析实现
 *
 * 协议（与 OpenMV/vision_qr.py 严格一致）：
 *   QR,<payload>,<x>,<y>,<w>,<h>\n   识别到二维码（x/y 为中心坐标，w/h 为尺寸）
 *   NONE\n                           当前帧未识别到二维码
 *   TIMEOUT\n                         OpenMV 连续多帧识别超时
 *
 * 稳定确认：同一 payload 连续 QR_STABLE_FRAMES 帧后才置 qrReady，避免误触发。
 */

#include "vision_comm.h"
#include <string.h>
#include <stdlib.h>

namespace {
  const int LINE_BUF_SIZE = 128;
  char  g_lineBuf[LINE_BUF_SIZE];
  int   g_lineLen = 0;

  char  g_payload[48] = { 0 };      ///< 当前稳定 payload
  int   g_x = 0, g_y = 0, g_w = 0, g_h = 0;
  int   g_stableCount = 0;          ///< 当前 payload 连续稳定帧计数
  char  g_lastPayload[48] = { 0 };  ///< 上一帧 payload（用于判断是否同一码）
  bool  g_ready = false;

  unsigned long g_lastFrameMs = 0;  ///< 最近一次收到任意有效帧的时刻
  bool  g_serialLost = false;

  /** @brief 清零稳定状态，但保留串口连接计时 */
  void clearStable() {
    g_stableCount = 0;
    g_ready = false;
    g_payload[0] = '\0';
    g_lastPayload[0] = '\0';
  }

  /** @brief 处理一行完整协议数据 */
  void handleLine(char *line) {
    g_lastFrameMs = millis();
    g_serialLost  = false;

    // 去掉可能的 \r
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n')) {
      line[--len] = '\0';
    }
    if (len == 0) return;

    if (strncmp(line, "QR,", 3) == 0) {
      parseQR(line);
    } else if (strcmp(line, "NONE") == 0 || strcmp(line, "TIMEOUT") == 0) {
      clearStable();   // 未识别到或识别超时，打断稳定计数
    }
  }
}

void visionInit() {
  Serial1.begin(VISION_BAUD);
  g_lineLen = 0;
  g_lineBuf[0] = '\0';
  clearStable();
  g_lastFrameMs = millis();
  g_serialLost  = false;
}

bool parseQR(char *line) {
  // 格式：QR,<payload>,<x>,<y>,<w>,<h>
  char payloadBuf[48];
  int x = 0, y = 0, w = 0, h = 0;
  int n = sscanf(line, "QR,%47[^,],%d,%d,%d,%d",
                 payloadBuf, &x, &y, &w, &h);
  // 格式串含 5 个转换项：payload、x、y、w、h（"QR," 为字面量不计入）
  if (n != 5) return false;   // 字段不全，忽略该行

  // 同一 payload 连续帧累加，否则重新开始计数
  if (strcmp(payloadBuf, g_lastPayload) == 0) {
    g_stableCount++;
  } else {
    strncpy(g_lastPayload, payloadBuf, sizeof(g_lastPayload) - 1);
    g_lastPayload[sizeof(g_lastPayload) - 1] = '\0';
    g_stableCount = 1;
  }

  if (g_stableCount >= QR_STABLE_FRAMES) {
    strncpy(g_payload, payloadBuf, sizeof(g_payload) - 1);
    g_payload[sizeof(g_payload) - 1] = '\0';
    g_x = x; g_y = y; g_w = w; g_h = h;
    g_ready = true;
  }
  return true;
}

void pollVision() {
  // 逐字节读 Serial1，按换行组帧（非阻塞）
  while (Serial1.available() > 0) {
    char c = (char)Serial1.read();
    if (c == '\n' || c == '\r') {
      if (g_lineLen > 0) {
        g_lineBuf[g_lineLen] = '\0';
        handleLine(g_lineBuf);
        g_lineLen = 0;
      }
    } else {
      if (g_lineLen < LINE_BUF_SIZE - 1) {
        g_lineBuf[g_lineLen++] = c;
      } else {
        g_lineLen = 0;   // 超长异常行丢弃
      }
    }
  }

  // 串口长时间无任何帧 → 判定串口丢失
  if (millis() - g_lastFrameMs > SERIAL_TIMEOUT_MS) {
    g_serialLost = true;
  }
}

bool qrReady() {
  return g_ready;
}

bool qrMatched() {
  return g_ready && (strcmp(g_payload, TARGET_QR_ID) == 0);
}

bool visionTimeout() {
  return g_serialLost;
}

int getAlignErrorX() {
  return g_ready ? (g_x - QR_IMAGE_CENTER_X) : 0;
}

void getQR(int &x, int &y, int &w, int &h) {
  x = g_x; y = g_y; w = g_w; h = g_h;
}

const char* getPayload() {
  return g_payload;
}

void resetVision() {
  g_lineLen = 0;
  g_lineBuf[0] = '\0';
  clearStable();
  g_lastFrameMs = millis();
  g_serialLost  = false;
}
