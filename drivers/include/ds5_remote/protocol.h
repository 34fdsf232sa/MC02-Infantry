#ifndef DS5_REMOTE_PROTOCOL_H_
#define DS5_REMOTE_PROTOCOL_H_

// Pico W / Pico 2 W (C11)、DM-MC02 (C++20) 与 Android 配套调试/校准应用共用的二进制线缆与无线协议。
// 默认串口配置：921600 bps, 8N1, 上行控制 100 Hz (10 ms/帧), 下行遥测 50 Hz (20 ms/帧)。
// 默认 Wi-Fi UDP 端口：14550；默认 BLE GATT 服务：Nordic UART Service (6E400001-...)。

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
  DS5_BRIDGE_UDP_PORT = 14550,
  DS5_MAX_FRAME_SIZE = 84,
};

// 消息类型定义
enum {
  DS5_MSG_CMD_UP = 0x01,             // Pico -> MC02 手柄控制帧 (22 B, 100 Hz)
  DS5_MSG_APP_CMD_UP = 0x02,         // Android -> Pico -> MC02 校准/参数/控制指令帧 (28 B, 按需)
  DS5_MSG_APP_HELLO = 0x03,          // Android -> Pico UDP 发现与订阅心跳帧 (8 B, 2 Hz)
  DS5_MSG_FEEDBACK_DOWN = 0x81,      // MC02 -> Pico 手柄灯条/震动回传帧 (12 B, 50 Hz)
  DS5_MSG_TELEMETRY_DOWN = 0x82,     // MC02 -> Pico -> Android 实时姿态与 RL 状态遥测帧 (84 B, 50 Hz)
  DS5_MSG_ACK_DOWN = 0x83,           // MC02/Pico -> Android 指令执行应答与校准结果帧 (24 B)
  DS5_MSG_BRIDGE_STATUS_DOWN = 0x84, // Pico -> Android 桥接器与手柄链路心跳帧 (36 B, 5 Hz)
  DS5_MSG_CLI_RX_DOWN = 0x85,        // MC02 -> Pico/Host CLI 串口透传输出帧 (64 B, 按需)
  DS5_CLI_RX_CHUNK_BYTES = 57
};

// 0x01 flags 位定义
enum {
  DS5_FLAG_BT_CONNECTED = (1u << 0),  // DS5 蓝牙在线
  DS5_FLAG_DEADMAN_EN = (1u << 1),    // 使能键 (L1) 按下
};

// DS5 buttons 位定义（统一按 PS5 DualSense 物理键位命名）
enum {
  DS5_BTN_CROSS = (1u << 0),     // × (South)
  DS5_BTN_CIRCLE = (1u << 1),    // ○ (East)
  DS5_BTN_SQUARE = (1u << 2),    // □ (West)
  DS5_BTN_TRIANGLE = (1u << 3),  // △ (North)
  DS5_BTN_L1 = (1u << 4),
  DS5_BTN_R1 = (1u << 5),
  DS5_BTN_L2_DIG = (1u << 6),
  DS5_BTN_R2_DIG = (1u << 7),
  DS5_BTN_L3 = (1u << 8),
  DS5_BTN_R3 = (1u << 9),
  DS5_BTN_UP = (1u << 10),
  DS5_BTN_DOWN = (1u << 11),
  DS5_BTN_LEFT = (1u << 12),
  DS5_BTN_RIGHT = (1u << 13),
  DS5_BTN_CREATE = (1u << 14),
  DS5_BTN_OPTIONS = (1u << 15),
};

// 0x02 App 校准与控制命令 ID
enum {
  DS5_ACT_EMERGENCY_STOP = 0x01,       // 紧急停机并解锁归零（任意状态下立即生效）
  DS5_ACT_PING_SENSORS = 0x02,         // 兼容旧客户端：读取已有电机反馈，不发 CAN 指令
  DS5_ACT_CALIBRATE_IMU = 0x03,        // 静止采样校准 BMI088 陀螺零偏并初始化重力水平面
  DS5_ACT_SET_IMU_AXIS_MAP = 0x04,     // arg_u8 = imu_axis_code (0..47)，更新轴映射并重校准水平
  DS5_ACT_ZERO_HIPS_NOMINAL = 0x05,    // 按当前物理站姿捕获四髋名义零点偏移
  DS5_ACT_ZERO_HIPS_PRESET = 0x06,     // arg_u8: 0=恢复实车标定预设零点, 1=清零为原始编码器角
  DS5_ACT_SET_HIP_ZERO_CUSTOM = 0x07,  // arg_i16[0..3] = 四髋零点偏移 (mrad)
  DS5_ACT_SET_WHEEL_MAP = 0x08,        // arg_i16 = [左ESC(1..4), 右ESC(1..4), 左符号(±1), 右符号(±1)]
  DS5_ACT_SET_MODEL_AND_MIT = 0x09,    // arg_u8: bit0=model(0:headless,1:full), bit1=mit(0:imp,1:tau), bit2=route(0:RL_UNIFIED,1:LQR_TO_RL), bit3=legacy_direct
  DS5_ACT_SET_TORQUE_SCALE = 0x0A,     // arg_f32[0] = 安全力矩总增益 [0.0, 1.0]
  DS5_ACT_SET_TELEOP_LIMITS = 0x0B,    // arg_f32[0..2] = [max_vx(m/s), max_wz(rad/s), max_dz(m)]
  DS5_ACT_ARM_TELEOP = 0x0C,           // arg_u8: 1=解锁交由 DS5 L1 死区控制, 0=上锁停机
  DS5_ACT_TIMED_RUN = 0x0D,            // arg_i16[0]=时长ms(500..15000), arg_f32=[vx, wz, dz]
  DS5_ACT_RUN_BENCHMARK = 0x0E,        // arg_i16[0]=迭代次数(10..500)，返回 [min_us, avg_us, max_us, 0]
  DS5_ACT_SET_STANDUP_MODE = 0x0F,     // arg_u8 = 0..4 (control::StandupMode)
  DS5_ACT_ZERO_HIPS_FLOOR = 0x12,     // arg_u8 0 check, 1 validate/persist, 2 read HZC1. Other arguments zero.
  DS5_ACT_READ_HIP_DIAG = 0x13,       // 0..3 hips, 4..7 raw, 8..34 CAN, 35..38 heartbeat, 39..56 clear-TX/errors/queues, 57..60 SETUP count/time/raw-count.
  DS5_ACT_ZERO_HIPS_MEASURED = 0x14,  // 0/1 measured preview/apply [Lx,Lz,Rx,Rz]mm; 2/3 vertical-shin preview/apply, integerargs0. RAM offsets.
  DS5_ACT_CLEAR_HIP_ERROR = 0x15,     // arg_u8 LF/LR/RF/RR index0..3, disabled only; queue standard MIT0xFB.
  DS5_ACT_SET_IDLE_HIP_POLL = 0x16,   // Disabled diagnostic lease: mask0..15, arg_i16 duration1..30000ms, interval8..1000ms. Restores default on expiry/stop.
  DS5_ACT_STAND_PREFLIGHT = 0x17,   // V1 read-only P2 snapshot, see stand_preflight.hpp. No arm or lease.

  // Pico 2 W 本地处理的桥接管理命令 (0x20..0x2F)
  DS5_ACT_PICO_RUMBLE_LED_TEST = 0x20, // arg_i16 = [r, g, b, rumble]，测试当前配对手柄灯条与震动
  DS5_ACT_PICO_LOCK_DS5_MAC = 0x21,    // arg_u8: 1=绑定当前已连接 DS5 MAC 白名单, 0=解除白名单绑定
  DS5_ACT_PICO_FORGET_BT_KEYS = 0x22,  // 清除 Pico 保存的蓝牙配对密钥并重新扫描
  DS5_ACT_PICO_ENTER_BOOTSEL = 0x23    // arg_u8 == 0xB0: 远程触发 Pico 2 W 复位进入 BOOTSEL
};

// 0x83 ACK 状态码
enum {
  DS5_ACK_OK = 0x00,
  DS5_ACK_ERR_ARMED = 0x01,           // 底盘处于解锁运行态，拒绝执行校准或拓扑修改
  DS5_ACK_ERR_SENSOR_OFFLINE = 0x02,  // 关键传感器或电机离线，拒绝执行
  DS5_ACK_ERR_INVALID_ARG = 0x03,     // 参数越界或非法
  DS5_ACK_ERR_NOT_STATIONARY = 0x04,  // 校准期间检测到机体晃动
  DS5_ACK_ERR_UNSUPPORTED = 0x05      // 未知命令或执行失败
};

// 0x12 ACK detail_u32. The first four groups use i = LF, LR, RF, RR (0..3).
#define DS5_FLOOR_MISSING(i)       (1u << (i))
#define DS5_FLOOR_INVALID(i)       (1u << (4u + (i)))
#define DS5_FLOOR_TURN(i)          (1u << (8u + (i)))
#define DS5_FLOOR_UNSTABLE(i)      (1u << (12u + (i)))
#define DS5_FLOOR_IMU              (1u << 16)
#define DS5_FLOOR_MOTION           (1u << 17)
#define DS5_FLOOR_SUPPORT          (1u << 18)
#define DS5_FLOOR_REFERENCE        (1u << 19)
#define DS5_FLOOR_CLOSURE          (1u << 20)
#define DS5_FLOOR_SIGN             (1u << 21)
#define DS5_FLOOR_IDENTITY         (1u << 22)
#define DS5_FLOOR_MAP              (1u << 23)
#define DS5_FLOOR_BUSY             (1u << 24)
#define DS5_FLOOR_CHANGED          (1u << 25)
#define DS5_FLOOR_ARGUMENT         (1u << 26)
#define DS5_FLOOR_DEADLINE         (1u << 27)
#define DS5_FLOOR_NO_RECORD        (1u << 28)
#define DS5_FLOOR_READBACK         (1u << 29)
#define DS5_FLOOR_UNCERTAIN        (1u << 30)
#define DS5_FLOOR_INTERNAL         (1u << 31)

// 0x82 status_flags 位定义
enum {
  DS5_TLM_STATUS_ARMED = (1u << 0),
  DS5_TLM_STATUS_HW_ENABLED = (1u << 1),
  DS5_TLM_STATUS_IMU_ONLINE = (1u << 2),
  DS5_TLM_STATUS_HIPS_ONLINE = (1u << 3),
  DS5_TLM_STATUS_WHEELS_ONLINE = (1u << 4),
  DS5_TLM_STATUS_DS5_ONLINE = (1u << 5),
  DS5_TLM_STATUS_DS5_DEADMAN = (1u << 6),
  DS5_TLM_STATUS_FULL_MODEL = (1u << 7)  // 0: chassis_actor(125D), 1: full_actor(145D)
};

// 0x82 config_flags 位定义
enum {
  DS5_TLM_CFG_PURE_TORQUE = (1u << 0),      // 0: Impedance(20kHz), 1: Pure Torque
  DS5_TLM_CFG_WL_ESC_SHIFT = 1,             // bits 1..2: 左轮 ESC ID - 1 (0..3 -> 1..4)
  DS5_TLM_CFG_WR_ESC_SHIFT = 3,             // bits 3..4: 右轮 ESC ID - 1 (0..3 -> 1..4)
  DS5_TLM_CFG_WL_SIGN_NEG = (1u << 5),      // 1 表示左轮极性为 -1
  DS5_TLM_CFG_WR_SIGN_NEG = (1u << 6),      // 1 表示右轮极性为 -1
  DS5_TLM_CFG_PICO_BT_ONLINE = (1u << 7)    // Pico 侧补充：DS5 经典蓝牙在线
};

// 0x82 motor_online_mask 位定义
enum {
  DS5_MOTOR_MASK_HIP_LF = (1u << 0),
  DS5_MOTOR_MASK_HIP_LR = (1u << 1),
  DS5_MOTOR_MASK_HIP_RF = (1u << 2),
  DS5_MOTOR_MASK_HIP_RR = (1u << 3),
  DS5_MOTOR_MASK_WHEEL_L = (1u << 4),
  DS5_MOTOR_MASK_WHEEL_R = (1u << 5),
};

// 0x84 bridge_flags 位定义
enum {
  DS5_BRIDGE_FLAG_BT_CONNECTED = (1u << 0),
  DS5_BRIDGE_FLAG_DEADMAN_L1 = (1u << 1),
  DS5_BRIDGE_FLAG_MC02_ALIVE = (1u << 2),
  DS5_BRIDGE_FLAG_MAC_LOCKED = (1u << 3),
  DS5_BRIDGE_FLAG_BLE_CONNECTED = (1u << 4),
  DS5_BRIDGE_FLAG_WIFI_AP_UP = (1u << 5),
};

#pragma pack(push, 1)

// 0x01: Pico -> MC02 上行手柄控制帧（总长 22 字节，小端）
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
  uint16_t crc16;     // CRC-16/CCITT-FALSE (覆盖前 20 字节)
} ds5_cmd_frame_t;

// 0x02: Android -> Pico -> MC02 校准/参数/控制指令帧（总长 28 字节，小端）
typedef struct {
  uint8_t sof0;       // 0xA5
  uint8_t sof1;       // 0x5A
  uint8_t msg_type;   // DS5_MSG_APP_CMD_UP (0x02)
  uint8_t seq;        // 请求序号（ACK 原样回显）
  uint8_t cmd_id;     // DS5_ACT_*
  uint8_t arg_u8;     // 8 位参数
  int16_t arg_i16[4]; // 4 路 16 位整型参数
  float arg_f32[3];   // 3 路 IEEE-754 单精度浮点参数
  uint16_t crc16;     // CRC-16/CCITT-FALSE (覆盖前 26 字节)
} ds5_app_cmd_frame_t;

// 0x03: Android -> Pico UDP 发现与订阅心跳帧（总长 8 字节，小端）
typedef struct {
  uint8_t sof0;        // 0xA5
  uint8_t sof1;        // 0x5A
  uint8_t msg_type;    // DS5_MSG_APP_HELLO (0x03)
  uint8_t seq;
  uint8_t client_caps; // bit0: 请求订阅 50 Hz 遥测流
  uint8_t reserved;
  uint16_t crc16;      // CRC-16/CCITT-FALSE (覆盖前 6 字节)
} ds5_app_hello_frame_t;

// 0x81: MC02 -> Pico 下行手柄状态回传帧（总长 12 字节，小端）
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

// 0x82: MC02 -> Pico -> Android 50 Hz 全状态实时遥测帧（总长 84 字节，小端）
typedef struct {
  uint8_t sof0;               // 0xA5
  uint8_t sof1;               // 0x5A
  uint8_t msg_type;           // DS5_MSG_TELEMETRY_DOWN (0x82)
  uint8_t seq;
  uint32_t uptime_ms;         // MC02 运行毫秒时间戳
  uint8_t rl_mode;            // RlMode (0=Disabled, 1=SoftStart, 2=Active, 3=Fault)
  uint8_t rl_fault;           // RlFault (0=None, 1=ImuTimeout, ...)
  uint8_t status_flags;       // DS5_TLM_STATUS_*
  uint8_t config_flags;       // DS5_TLM_CFG_*
  int16_t q_body[4];          // 姿态四元数 [w, x, y, z] * 32767
  int16_t gyro_mrad_s[3];     // 机体系角速度 [x, y, z] (0.001 rad/s)
  int16_t acc_cm_s2[3];       // 机体系加速度 [x, y, z] (0.01 m/s²)
  int16_t q_hip_mrad[4];      // 校准后四髋模型角 [LF, LR, RF, RR] (0.001 rad)
  int16_t p_hip_raw_mrad[4];  // 电机编码器原始角 [LF, LR, RF, RR] (0.001 rad)
  int16_t tau_hip_cNm[4];     // 四髋指令力矩 [LF, LR, RF, RR] (0.01 N·m)
  int16_t dq_wheel_cs[2];     // 双轮输出轴角速度 [L, R] (0.01 rad/s)
  int16_t tau_wheel_mNm[2];   // 双轮输出轴指令力矩 [L, R] (0.001 N·m)
  int16_t cmd_vx_mmps;        // 目标前进速度 (0.001 m/s)
  int16_t cmd_wz_mrad_s;      // 目标转向角速度 (0.001 rad/s)
  int16_t cmd_dz_tenth_mm;    // 目标高度偏移 (0.0001 m)
  uint8_t torque_scale_pct;   // 力矩安全缩放百分比 (0..100)
  uint8_t imu_axis_code;      // 正交轴映射编码 (0..47)
  uint16_t loop_hz;           // 控制内环实测频率 (~500 Hz)
  uint16_t infer_last_us;     // 最近一次 X-CUBE-AI 推理耗时 (us)
  uint16_t infer_max_us;      // 峰值推理耗时 (us)
  uint8_t motor_online_mask;  // DS5_MOTOR_MASK_* 各电机独立在线掩码
  uint8_t max_motor_temp_c;   // 6 电机最高温度 (°C)
  uint8_t ds5_battery;        // 手柄电量 (0..255)
  uint8_t link_meta;          // Pico 无线客户端数与绑定标志
  uint16_t crc16;             // CRC-16/CCITT-FALSE (覆盖前 82 字节)
} ds5_telemetry_frame_t;

// 0x83: MC02/Pico -> Android 指令执行应答帧（总长 24 字节，小端）
typedef struct {
  uint8_t sof0;           // 0xA5
  uint8_t sof1;           // 0x5A
  uint8_t msg_type;       // DS5_MSG_ACK_DOWN (0x83)
  uint8_t seq;            // 对应请求的 seq
  uint8_t cmd_id;         // 对应请求的 cmd_id
  uint8_t status;         // DS5_ACK_*
  int16_t result_i16[4];  // 返回数据（如捕获的四髋零点 mrad 或推理基准 min/avg/max us）
  uint32_t detail_u32;    // 附加状态码
  uint32_t reserved_u32;
  uint16_t crc16;         // CRC-16/CCITT-FALSE (覆盖前 22 字节)
} ds5_ack_frame_t;

// 0x84: Pico -> Android 桥接器与手柄实时状态帧（总长 36 字节，小端）
typedef struct {
  uint8_t sof0;                  // 0xA5
  uint8_t sof1;                  // 0x5A
  uint8_t msg_type;              // DS5_MSG_BRIDGE_STATUS_DOWN (0x84)
  uint8_t seq;
  uint32_t pico_uptime_ms;       // Pico 运行时间 (ms)
  uint8_t bridge_flags;          // DS5_BRIDGE_FLAG_*
  uint8_t ds5_battery;           // 0..255
  uint8_t ds5_mac[6];            // 当前已连接或已锁定的 DS5 蓝牙 MAC
  int16_t lx;                    // [-512, 512]
  int16_t ly;                    // [-512, 512]
  int16_t rx;                    // [-512, 512]
  int16_t ry;                    // [-512, 512]
  uint16_t l2;                   // [0, 1023]
  uint16_t r2;                   // [0, 1023]
  uint16_t buttons;              // DS5_BTN_*
  uint16_t mc02_rx_frames_lo;    // 从 MC02 收到的有效帧计数低 16 位
  uint16_t uart_tx_frames_lo;    // 发往 MC02 的帧计数低 16 位
  uint16_t crc16;                // CRC-16/CCITT-FALSE (覆盖前 34 字节)
} ds5_bridge_status_frame_t;

// 0x85: MC02 -> Pico/Host CLI 串口透传输出帧（总长 64 字节，小端）
typedef struct {
  uint8_t sof0;
  uint8_t sof1;
  uint8_t msg_type;                       // DS5_MSG_CLI_RX_DOWN (0x85)
  uint8_t seq;
  uint8_t len;                            // 0..DS5_CLI_RX_CHUNK_BYTES (57)
  uint8_t data[DS5_CLI_RX_CHUNK_BYTES];
  uint16_t crc16;                         // CRC-16/CCITT-FALSE (覆盖前 62 字节)
} ds5_cli_rx_frame_t;

#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(ds5_cmd_frame_t) == 22, "ds5_cmd_frame_t size mismatch");
static_assert(sizeof(ds5_app_cmd_frame_t) == 28, "ds5_app_cmd_frame_t size mismatch");
static_assert(sizeof(ds5_app_hello_frame_t) == 8, "ds5_app_hello_frame_t size mismatch");
static_assert(sizeof(ds5_feedback_frame_t) == 12, "ds5_feedback_frame_t size mismatch");
static_assert(sizeof(ds5_telemetry_frame_t) == 84, "ds5_telemetry_frame_t size mismatch");
static_assert(sizeof(ds5_ack_frame_t) == 24, "ds5_ack_frame_t size mismatch");
static_assert(sizeof(ds5_bridge_status_frame_t) == 36, "ds5_bridge_status_frame_t size mismatch");
static_assert(sizeof(ds5_cli_rx_frame_t) == 64, "ds5_cli_rx_frame_t size mismatch");
#else
_Static_assert(sizeof(ds5_cmd_frame_t) == 22, "ds5_cmd_frame_t size mismatch");
_Static_assert(sizeof(ds5_app_cmd_frame_t) == 28, "ds5_app_cmd_frame_t size mismatch");
_Static_assert(sizeof(ds5_app_hello_frame_t) == 8, "ds5_app_hello_frame_t size mismatch");
_Static_assert(sizeof(ds5_feedback_frame_t) == 12, "ds5_feedback_frame_t size mismatch");
_Static_assert(sizeof(ds5_telemetry_frame_t) == 84, "ds5_telemetry_frame_t size mismatch");
_Static_assert(sizeof(ds5_ack_frame_t) == 24, "ds5_ack_frame_t size mismatch");
_Static_assert(sizeof(ds5_bridge_status_frame_t) == 36, "ds5_bridge_status_frame_t size mismatch");
_Static_assert(sizeof(ds5_cli_rx_frame_t) == 64, "ds5_cli_rx_frame_t size mismatch");
#endif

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

// 按 msg_type 查询固定帧总字节数；未知类型返回 0（供流式解析器立即失步重同步）。
static inline size_t ds5_expected_frame_size(uint8_t msg_type) {
  switch (msg_type) {
    case DS5_MSG_CMD_UP:
      return sizeof(ds5_cmd_frame_t);
    case DS5_MSG_APP_CMD_UP:
      return sizeof(ds5_app_cmd_frame_t);
    case DS5_MSG_APP_HELLO:
      return sizeof(ds5_app_hello_frame_t);
    case DS5_MSG_FEEDBACK_DOWN:
      return sizeof(ds5_feedback_frame_t);
    case DS5_MSG_TELEMETRY_DOWN:
      return sizeof(ds5_telemetry_frame_t);
    case DS5_MSG_ACK_DOWN:
      return sizeof(ds5_ack_frame_t);
    case DS5_MSG_BRIDGE_STATUS_DOWN:
      return sizeof(ds5_bridge_status_frame_t);
    case DS5_MSG_CLI_RX_DOWN:
      return sizeof(ds5_cli_rx_frame_t);
    default:
      return 0u;
  }
}

// 正交轴映射 48 态紧凑编码 (code = perm_idx * 8 + sign_mask, 0 为默认恒等映射 XYZ +1 +1 +1)
static inline bool ds5_pack_imu_axis_code(const uint8_t axis[3], const int8_t sign[3],
                                          uint8_t* out_code) {
  static const uint8_t kPerms[6][3] = {
      {0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0},
  };
  int perm = -1;
  for (int p = 0; p < 6; ++p) {
    if (axis[0] == kPerms[p][0] && axis[1] == kPerms[p][1] && axis[2] == kPerms[p][2]) {
      perm = p;
      break;
    }
  }
  if (perm < 0 || out_code == NULL) return false;
  uint8_t smask = 0u;
  for (int i = 0; i < 3; ++i) {
    if (sign[i] != 1 && sign[i] != -1) return false;
    if (sign[i] < 0) smask |= (uint8_t)(1u << i);
  }
  *out_code = (uint8_t)((perm << 3) | smask);
  return true;
}

static inline bool ds5_unpack_imu_axis_code(uint8_t code, uint8_t axis_out[3],
                                            int8_t sign_out[3]) {
  static const uint8_t kPerms[6][3] = {
      {0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0},
  };
  const uint8_t perm = (uint8_t)(code >> 3);
  if (perm >= 6u || axis_out == NULL || sign_out == NULL) return false;
  for (int i = 0; i < 3; ++i) {
    axis_out[i] = kPerms[perm][i];
    sign_out[i] = ((code & (1u << i)) != 0u) ? (int8_t)-1 : (int8_t)1;
  }
  return true;
}

#ifdef __cplusplus
}
#endif

#endif  // DS5_REMOTE_PROTOCOL_H_
