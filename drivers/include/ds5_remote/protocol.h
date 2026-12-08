#ifndef DS5_REMOTE_PROTOCOL_H_
#define DS5_REMOTE_PROTOCOL_H_

// Pico W / Pico 2 W (C11) 与 DM-MC02 (C++20) 共用的 UART 线缆协议。
// 默认串口配置：921600 bps, 8N1, 上行 100 Hz (10 ms/帧)。

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
  DS5_REMOTE_SOF0 = 0xA5,
  DS5_REMOTE_SOF1 = 0x5A,
  DS5_REMOTE_BAUDRATE = 921600,
  DS5_REMOTE_TIMEOUT_MS = 80,
};

enum {
  DS5_MSG_CMD_UP = 0x01,       // Pico -> MC02 控制帧
  DS5_MSG_FEEDBACK_DOWN = 0x81 // MC02 -> Pico 灯条/震动回传帧
};

// flags 位定义
enum {
  DS5_FLAG_BT_CONNECTED = (1u << 0), // DS5 蓝牙在线
  DS5_FLAG_DEADMAN_EN   = (1u << 1), // 使能键 (L1) 按下
};

// buttons 位定义（统一按 PS5 DualSense 物理键位命名）
enum {
  DS5_BTN_CROSS    = (1u << 0),  // × (South)
  DS5_BTN_CIRCLE   = (1u << 1),  // ○ (East)
  DS5_BTN_SQUARE   = (1u << 2),  // □ (West)
  DS5_BTN_TRIANGLE = (1u << 3),  // △ (North)
  DS5_BTN_L1       = (1u << 4),
  DS5_BTN_R1       = (1u << 5),
  DS5_BTN_L2_DIG   = (1u << 6),
  DS5_BTN_R2_DIG   = (1u << 7),
  DS5_BTN_L3       = (1u << 8),
  DS5_BTN_R3       = (1u << 9),
  DS5_BTN_UP       = (1u << 10),
  DS5_BTN_DOWN     = (1u << 11),
  DS5_BTN_LEFT     = (1u << 12),
  DS5_BTN_RIGHT    = (1u << 13),
  DS5_BTN_CREATE   = (1u << 14),
  DS5_BTN_OPTIONS  = (1u << 15),
};

#pragma pack(push, 1)

// Pico -> MC02 上行帧（总长 20 字节，小端）
typedef struct {
  uint8_t sof0;       // 0xA5
  uint8_t sof1;       // 0x5A
  uint8_t msg_type;   // DS5_MSG_CMD_UP (0x01)
  uint8_t seq;        // 递增序号
  int16_t lx;         // 左摇杆 X [-512, 512]
  int16_t ly;         // 左摇杆 Y [-512, 512]（推前为正）
  int16_t rx;         // 右摇杆 X [-512, 512]
  int16_t ry;         // 右摇杆 Y [-512, 512]（推前为正）
  uint16_t l2;        // 左扳机   [0, 1023]
  uint16_t r2;        // 右扳机   [0, 1023]
  uint16_t buttons;   // DS5_BTN_* 位掩码
  uint8_t flags;      // DS5_FLAG_* 位掩码
  uint8_t battery;    // 0..255
  uint16_t crc16;     // CRC-16/CCITT-FALSE (覆盖前 18 字节)
} ds5_cmd_frame_t;

// MC02 -> Pico 下行回传帧（总长 12 字节，小端）
typedef struct {
  uint8_t sof0;          // 0xA5
  uint8_t sof1;          // 0x5A
  uint8_t msg_type;      // DS5_MSG_FEEDBACK_DOWN (0x81)
  uint8_t seq;
  uint8_t led_r;         // DS5 灯条 R
  uint8_t led_g;         // DS5 灯条 G
  uint8_t led_b;         // DS5 灯条 B
  uint8_t rumble_weak;   // 弱震动 0..255
  uint8_t rumble_strong; // 强震动 0..255
  uint8_t fault_code;    // 机器人状态/故障码
  uint16_t crc16;        // CRC-16/CCITT-FALSE (覆盖前 10 字节)
} ds5_feedback_frame_t;

#pragma pack(pop)

// CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF)
static inline uint16_t ds5_crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (int b = 0; b < 8; ++b) {
      if (crc & 0x8000u) {
        crc = (uint16_t)((crc << 1) ^ 0x1021u);
      } else {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

#ifdef __cplusplus
}
#endif

#endif  // DS5_REMOTE_PROTOCOL_H_
