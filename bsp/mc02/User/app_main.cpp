#include "app_main.h"

#include "cdc_uart.hpp"
#include "libxr.hpp"
#include "main.h"
#include "stm32_adc.hpp"
#include "stm32_can.hpp"
#include "stm32_canfd.hpp"
#include "stm32_dac.hpp"
#include "stm32_flash.hpp"
#include "stm32_gpio.hpp"
#include "stm32_i2c.hpp"
#include "stm32_power.hpp"
#include "stm32_pwm.hpp"
#include "stm32_spi.hpp"
#include "stm32_timebase.hpp"
#include "stm32_uart.hpp"
#include "stm32_usb_dev.hpp"
#include "stm32_watchdog.hpp"
#include "flash_map.hpp"

using namespace LibXR;

/* User Code Begin 1 */
#include <cstdio>
#include <cstdlib>

#include <string_view>

#include "FreeRTOS.h"
#include "chassis_balance_app.hpp"
#include "drivers/can_monitor.hpp"
#include "drivers/mit_motor.hpp"
#include "ds5_remote/mc02_receiver.hpp"

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;
extern SPI_HandleTypeDef hspi2;

// 三路 FDCAN 的被动监视。只收不发：整个命令里没有任何发送路径。
namespace {
constexpr std::size_t kCanBuses = 3;
drivers::CanMonitor<kCanBuses, 16> g_can_monitor;
volatile std::uint32_t g_mi_seen_mask[kCanBuses] = {0, 0, 0};
mc02_rl::ChassisBalanceApp g_chassis_balance;

// 每条总线一个长期有效的上下文（回调里拿到的指针必须一直有效）
struct CanBusCtx {
  std::size_t bus;
};
CanBusCtx g_can_ctx[kCanBuses] = {{0}, {1}, {2}};

void OnCanFrame(bool /*in_isr*/, CanBusCtx* ctx, const LibXR::CAN::ClassicPack& p) {
  if (p.type != LibXR::CAN::Type::STANDARD && p.type != LibXR::CAN::Type::EXTENDED) {
    return;
  }
  const bool ext = (p.type == LibXR::CAN::Type::EXTENDED);
  const std::uint8_t dlc = p.dlc <= 8 ? p.dlc : 8;
  const std::uint32_t now_ms =
      static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  if (!ext && p.id == 0x006 && dlc >= 1) {
    g_mi_seen_mask[ctx->bus] |= (1u << (p.data[0] & 0x0Fu));
  }
  g_can_monitor.OnFrame(ctx->bus, p.id, ext, p.data, dlc, now_ms);
  g_chassis_balance.OnCanIsr(ctx->bus, p.id, ext, p.data, dlc, now_ms);
}

// DJI C620/C610 反馈帧（标准帧 0x201..0x208）：
//   [0:1] 转子角度 0..8191 | [2:3] 转速 rpm (int16) | [4:5] 转矩电流 (int16) | [6] 温度 °C
bool LooksLikeDjiFeedback(std::uint32_t id, bool ext) { return !ext && id >= 0x201 && id <= 0x208; }

// 按目标反馈帧 ID 选择在线的 FDCAN 总线（0..2），若都没见到则选有流量的总线，缺省 0（FDCAN1）。
std::size_t PickCanBus(std::uint32_t rx_id) {
  for (std::size_t bus = 0; bus < kCanBuses; ++bus) {
    for (std::size_t i = 0; i < g_can_monitor.Used(bus); ++i) {
      drivers::CanFrameRecord r;
      if (g_can_monitor.Snapshot(bus, i, r) && !r.extended && r.id == rx_id) return bus;
    }
  }
  for (std::size_t bus = 0; bus < kCanBuses; ++bus) {
    if (g_can_monitor.Total(bus) > 0) return bus;
  }
  return 0;
}

int CanCommand(int* /*ctx*/, int argc, char** argv) {
  using LibXR::STDIO;
  FDCAN_HandleTypeDef* const handles[kCanBuses] = {&hfdcan1, &hfdcan2, &hfdcan3};
  if (argc >= 2 && std::strcmp(argv[1], "clear") == 0) {
    for (std::size_t bus = 0; bus < kCanBuses; ++bus) {
      // Statistics reset must never cancel pending stop frames.
      g_mi_seen_mask[bus] = 0;
    }
    g_can_monitor.Reset();
    STDIO::Printf<"CAN 统计已清零，保留挂起发送\r\n">();
    return 0;
  }
  if (argc >= 2 && std::strcmp(argv[1], "stat") != 0) {
    STDIO::Printf<"用法: can [stat|clear]   (只收不发)\r\n">();
    return 1;
  }

  const std::uint32_t now = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  for (std::size_t bus = 0; bus < kCanBuses; ++bus) {
    FDCAN_ErrorCountersTypeDef ec{};
    FDCAN_ProtocolStatusTypeDef ps{};
    HAL_FDCAN_GetErrorCounters(handles[bus], &ec);
    HAL_FDCAN_GetProtocolStatus(handles[bus], &ps);
    const unsigned tx_free = static_cast<unsigned>(HAL_FDCAN_GetTxFifoFreeLevel(handles[bus]));
    STDIO::Printf<"FDCAN%u: 共 %u 帧, %u 个 ID, 溢出 %u | TEC=%u REC=%u LEC=%u BO=%u EP=%u EW=%u TxFree=%u\r\n">(
        static_cast<unsigned>(bus + 1), static_cast<unsigned>(g_can_monitor.Total(bus)),
        static_cast<unsigned>(g_can_monitor.Used(bus)),
        static_cast<unsigned>(g_can_monitor.Overflow(bus)), static_cast<unsigned>(ec.TxErrorCnt),
        static_cast<unsigned>(ec.RxErrorCnt), static_cast<unsigned>(ps.LastErrorCode),
        static_cast<unsigned>(ps.BusOff), static_cast<unsigned>(ps.ErrorPassive),
        static_cast<unsigned>(ps.Warning), tx_free);
    LibXR::Thread::Sleep(2);
    const std::uint32_t mask = g_mi_seen_mask[bus];
    if (mask != 0) {
      STDIO::Printf<"  0x006 已见电机ID掩码=0x%X (IDs:">(static_cast<unsigned>(mask));
      for (unsigned id = 0; id < 16; ++id) {
        if ((mask & (1u << id)) != 0) STDIO::Printf<" %u">(id);
      }
      STDIO::Printf<")\r\n">();
      LibXR::Thread::Sleep(2);
    }
    for (std::size_t i = 0; i < g_can_monitor.Used(bus); ++i) {
      drivers::CanFrameRecord r;
      if (!g_can_monitor.Snapshot(bus, i, r)) {
        continue;
      }
      const std::uint32_t span = r.last_ms - r.first_ms;
      const unsigned hz = span > 0 ? static_cast<unsigned>((r.count - 1) * 1000ull / span) : 0;
      const std::uint32_t age = now - r.last_ms;
      STDIO::Printf<"  %s0x%03X  n=%-7u ~%4uHz  距今%ums  %02X %02X %02X %02X %02X %02X %02X %02X\r\n">(
          r.extended ? "E:" : "  ", static_cast<unsigned>(r.id), static_cast<unsigned>(r.count), hz,
          static_cast<unsigned>(age), r.data[0], r.data[1], r.data[2], r.data[3], r.data[4],
          r.data[5], r.data[6], r.data[7]);
      LibXR::Thread::Sleep(2);
      if (LooksLikeDjiFeedback(r.id, r.extended)) {
        const auto ang = static_cast<unsigned>((r.data[0] << 8) | r.data[1]);
        const auto rpm = static_cast<int16_t>((r.data[2] << 8) | r.data[3]);
        const auto cur = static_cast<int16_t>((r.data[4] << 8) | r.data[5]);
        STDIO::Printf<"        -> 电调ID %u: 角度 %u/8191 (%u.%u°)  转速 %d rpm  转矩电流 %d  温度 %u°C\r\n">(
            static_cast<unsigned>(r.id - 0x200), ang, ang * 360u / 8192u, (ang * 3600u / 8192u) % 10u,
            static_cast<int>(rpm), static_cast<int>(cur), static_cast<unsigned>(r.data[6]));
        LibXR::Thread::Sleep(2);
      }
    }
  }
  return 0;
}

struct Send0Context {
  LibXR::CAN* can[3];
};

template <int (*Command)(Send0Context*, int, char**)>
int RunCanCommand(Send0Context* ctx, int argc, char** argv) {
  // Bench routines have no per-tick chassis guards. Permit only non-driving
  // operations in deployment firmware, even when the chassis is disarmed.
  if (argc < 1 || !mc02_rl::NonDrivingDiagnostic(argv[0], argc > 1 ? argv[1] : "",
                                                argc > 2 ? argv[2] : "")) {
    LibXR::STDIO::Printf<"部署固件禁止直接驱动电机，请使用受保护的底盘控制入口\r\n">();
    return 1;
  }
  if (!g_chassis_balance.ClaimExternalCan()) {
    LibXR::STDIO::Printf<"底盘正在运行或停机中，请松开 L1 后重试\r\n">();
    return 1;
  }
  const int result = Command(ctx, argc, argv);
  g_chassis_balance.ReleaseExternalCan();
  return result;
}

// send0 [1|2|3]：往指定 FDCAN 发一帧 0x200 全零（零电流），缺省为 1
int Send0Command(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  int bus = 1;
  if (argc >= 2) {
    bus = argv[1][0] - '0';
  }
  if (bus < 1 || bus > 3) {
    STDIO::Printf<"用法: send0 [1|2|3]\r\n">();
    return 1;
  }
  LibXR::CAN::ClassicPack pack{};
  pack.id = 0x200;
  pack.type = LibXR::CAN::Type::STANDARD;
  pack.dlc = 8;
  for (auto& byte : pack.data) {
    byte = 0;
  }
  const auto ret = ctx->can[bus - 1]->AddMessage(pack);
  if (ret == LibXR::ErrorCode::OK) {
    STDIO::Printf<"已发送 0x200 [00 00 00 00 00 00 00 00] 到 FDCAN%d\r\n">(bus);
  } else {
    STDIO::Printf<"AddMessage 失败，错误码 %d\r\n">(static_cast<int>(ret));
  }
  return (ret == LibXR::ErrorCode::OK) ? 0 : 1;
}

bool SendDji200(LibXR::CAN* can, int16_t cur, int esc_id = 2) {
  LibXR::CAN::ClassicPack pack{};
  const std::uint32_t tx_id = drivers::DjiTxIdForEsc(static_cast<std::uint8_t>(esc_id));
  if (tx_id == 0u || can == nullptr) {
    return false;
  }
  pack.id = tx_id;
  pack.type = LibXR::CAN::Type::STANDARD;
  pack.dlc = 8;
  const drivers::CanPayload payload =
      drivers::EncodeDjiSingleCurrentFrame(static_cast<std::uint8_t>(esc_id), cur);
  std::memcpy(pack.data, payload.data(), payload.size());
  return can->AddMessage(pack) == LibXR::ErrorCode::OK;
}

// 按电调 ID 在 FDCAN1 上以 1kHz 重复发送 0x200 电流帧，结束后回零并连发 20 帧零电流，
// 期间读取 0x200+ID 的反馈统计转速。m3508 与 m2006 各自有独立命令和固定参数。
int DjiRun(Send0Context* ctx, int cur, int ms, int esc_id) {
  using LibXR::STDIO;
  const std::size_t bus = PickCanBus(static_cast<std::uint32_t>(0x200 + esc_id));
  FDCAN_HandleTypeDef* const handles[kCanBuses] = {&hfdcan1, &hfdcan2, &hfdcan3};
  int16_t rpm_max = 0;
  int16_t rpm_last = 0;
  int16_t tq_min = 32767;
  int16_t tq_max = -32768;
  int tx_fail = 0;
  int temp_last = 0;
  std::uint32_t cnt_prev = 0;
  int stale_ms = 0;
  const char* abort_reason = nullptr;
  for (int t = 0; t < ms; ++t) {
    if (!SendDji200(ctx->can[bus], static_cast<int16_t>(cur), esc_id)) ++tx_fail;
    LibXR::Thread::Sleep(1);
    if (t % 20 == 0) {
      bool updated = false;
      for (std::size_t i = 0; i < g_can_monitor.Used(bus); ++i) {
        drivers::CanFrameRecord r;
        if (g_can_monitor.Snapshot(bus, i, r) && !r.extended &&
            r.id == static_cast<uint32_t>(0x200 + esc_id)) {
          if (r.count != cnt_prev) {
            cnt_prev = r.count;
            updated = true;
          }
          rpm_last = static_cast<int16_t>((r.data[2] << 8) | r.data[3]);
          const auto tq = static_cast<int16_t>((r.data[4] << 8) | r.data[5]);
          temp_last = r.data[6];
          if (rpm_last > rpm_max) rpm_max = rpm_last;
          if (-rpm_last > rpm_max) rpm_max = static_cast<int16_t>(-rpm_last);
          if (tq < tq_min) tq_min = tq;
          if (tq > tq_max) tq_max = tq;
        }
      }
      if (ms > 2000) {
        stale_ms = updated ? 0 : stale_ms + 20;
        if (stale_ms > 200) { abort_reason = "反馈丢失"; break; }
        if (temp_last > 75) { abort_reason = "温度过高"; break; }
        if (rpm_last > 9000 || rpm_last < -9000) { abort_reason = "转速超限"; break; }
        if (t % 1000 == 0) {
          STDIO::Printf<"  t=%2ds 转速 %5d rpm 转矩 %5d %2dC\r\n">(
              t / 1000, static_cast<int>(rpm_last), static_cast<int>(tq_max), temp_last);
        }
      }
    }
  }
  HAL_FDCAN_AbortTxRequest(handles[bus], 0xFFFFFFFFu);
  LibXR::Thread::Sleep(1);
  for (int t = 0; t < 20; ++t) {
    SendDji200(ctx->can[bus], 0, esc_id);
    LibXR::Thread::Sleep(1);
  }
  STDIO::Printf<"完成(FDCAN%u): %s, 电调ID %d 电流 %d 持续 %d ms, 最大|转速| %d rpm, 末次 %d rpm, 回报转矩 [%d..%d], tx失败 %d, 已回零\r\n">(
      static_cast<unsigned>(bus + 1), abort_reason ? abort_reason : "正常", esc_id, cur, ms,
      static_cast<int>(rpm_max), static_cast<int>(rpm_last), static_cast<int>(tq_min),
      static_cast<int>(tq_max), tx_fail);
  return abort_reason ? 1 : 0;
}

// m3508 <电流> <毫秒> [电调ID]：M3508 配 C620 或大疆协议兼容电调（如 P630），
// 电调 ID 缺省为 2，限幅 |电流|<=1000、时间<=20000ms。
int M3508Command(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    STDIO::Printf<"用法: m3508 <电流 -1000..1000> <时间ms 1..20000> [电调ID 1..4, 缺省2]\r\n">();
    return 1;
  }
  int cur = std::atoi(argv[1]);
  int ms = std::atoi(argv[2]);
  int esc_id = argc >= 4 ? std::atoi(argv[3]) : 2;
  if (cur < -1000 || cur > 1000 || ms < 1 || ms > 20000 || esc_id < 1 || esc_id > 4) {
    STDIO::Printf<"参数越界\r\n">();
    return 1;
  }
  return DjiRun(ctx, cur, ms, esc_id);
}

// m2006 <电调ID 1..8> <电流> <毫秒>：C610 + M2006，推荐使用 ID 5 (0x205/0x1FF)，
// 限幅 |电流|<=600、时间<=2000ms。
int M2006Command(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 4) {
    STDIO::Printf<"用法: m2006 <电调ID 1..8> <电流 -600..600> <时间ms 1..2000>\r\n">();
    return 1;
  }
  int esc_id = std::atoi(argv[1]);
  int cur = std::atoi(argv[2]);
  int ms = std::atoi(argv[3]);
  if (esc_id < 1 || esc_id > 8 || cur < -600 || cur > 600 || ms < 1 || ms > 2000) {
    STDIO::Printf<"参数越界\r\n">();
    return 1;
  }
  return DjiRun(ctx, cur, ms, esc_id);
}

// fric <转速1> <转速2> <秒>：摩擦轮，电调 ID 1 和 2（FDCAN1，0x200 帧槽 1、2），用反馈转速做 PI 闭环。
// 转速为电机转子 rpm，限 |转速|<=6000，电流指令限 ±4000（约 4.9 A），总时间 1..60 秒（含 1.5 秒线性升速、0.8 秒降速）。
// 保护：任一电调反馈 100ms 不更新、升速 0.8 秒后转向与目标相反且 >300rpm、
// 转速超过目标的 1.3 倍加 300rpm、反馈温度 >75°C，都立即回零。结束后连发 20 帧零电流。
// 电流指令/转矩电流原始值（16384 对应 20 A）转成带符号的安培字符串，如 "-4.88"。
void FmtAmp(char* buf, std::size_t n, int raw) {
  const int centi = static_cast<int>(static_cast<std::int64_t>(raw) * 2000 / 16384);
  const int a = centi < 0 ? -centi : centi;
  std::snprintf(buf, n, "%s%d.%02d", centi < 0 ? "-" : "", a / 100, a % 100);
}

bool SendDji200Two(LibXR::CAN* can, int16_t c1, int16_t c2) {
  LibXR::CAN::ClassicPack pack{};
  pack.id = 0x200;
  pack.type = LibXR::CAN::Type::STANDARD;
  pack.dlc = 8;
  for (auto& byte : pack.data) byte = 0;
  pack.data[0] = static_cast<uint8_t>(static_cast<uint16_t>(c1) >> 8);
  pack.data[1] = static_cast<uint8_t>(static_cast<uint16_t>(c1) & 0xFF);
  pack.data[2] = static_cast<uint8_t>(static_cast<uint16_t>(c2) >> 8);
  pack.data[3] = static_cast<uint8_t>(static_cast<uint16_t>(c2) & 0xFF);
  return can->AddMessage(pack) == LibXR::ErrorCode::OK;
}

bool ReadDjiRpm(int esc_id, int& rpm, std::uint32_t& count, int* temp = nullptr, int* tq = nullptr) {
  for (std::size_t i = 0; i < g_can_monitor.Used(0); ++i) {
    drivers::CanFrameRecord r;
    if (g_can_monitor.Snapshot(0, i, r) && !r.extended && r.id == static_cast<uint32_t>(0x200 + esc_id)) {
      rpm = static_cast<int16_t>((r.data[2] << 8) | r.data[3]);
      count = r.count;
      if (temp != nullptr) *temp = r.data[6];
      if (tq != nullptr) *tq = static_cast<int16_t>((r.data[4] << 8) | r.data[5]);
      return true;
    }
  }
  return false;
}

int FricCommand(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc != 4) {
    STDIO::Printf<"用法: fric <转速1 -6000..6000> <转速2 -6000..6000> <秒 1..60>   (电调ID 1、2)\r\n">();
    return 1;
  }
  const int tgt[2] = {std::atoi(argv[1]), std::atoi(argv[2])};
  const int secs = std::atoi(argv[3]);
  if (tgt[0] < -6000 || tgt[0] > 6000 || tgt[1] < -6000 || tgt[1] > 6000 || secs < 1 || secs > 60) {
    STDIO::Printf<"参数越界\r\n">();
    return 1;
  }
  // 按 fricramp 开环斜坡实测整定：起转电流约 3300(电调1)/4900(电调2)，需要大电流越过静摩擦。
  // 速度 PI：Kp 6 电流指令/rpm，Ki 0.01/ms，积分限 10000，输出满量程 16384；目标转速 1.0 秒线性升速。
  constexpr float kKp = 6.0f;
  constexpr float kKi = 0.01f;
  constexpr float kIntMax = 10000.0f;
  constexpr int kOutMax = 16384;
  constexpr int kRampUp = 1000, kRampDown = 800;
  LibXR::CAN* can = ctx->can[0];
  g_can_monitor.Reset();
  int rpm[2] = {0, 0};
  int temp[2] = {0, 0};
  std::uint32_t cnt[2] = {0, 0}, cnt_prev[2] = {0, 0}, last_new[2] = {0, 0};
  LibXR::Thread::Sleep(200);
  for (int k = 0; k < 2; ++k) {
    if (!ReadDjiRpm(k + 1, rpm[k], cnt[k])) {
      STDIO::Printf<"电调ID %d 无反馈，不执行\r\n">(k + 1);
      return 1;
    }
    if (rpm[k] > 50 || rpm[k] < -50) {
      STDIO::Printf<"电调ID %d 起始转速 %d rpm 不为零，不执行\r\n">(k + 1, rpm[k]);
      return 1;
    }
    cnt_prev[k] = cnt[k];
  }
  float integ[2] = {0.0f, 0.0f};
  int cmd[2] = {0, 0};
  int max_abs[2] = {0, 0};
  const char* reason = "正常结束";
  bool aborted = false;
  const std::uint32_t t0 = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  last_new[0] = last_new[1] = t0;
  const int total = secs * 1000 + kRampDown;
  for (int t = 0; t < total; ++t) {
    const std::uint32_t now = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
    float scale;
    if (t < secs * 1000) {
      scale = t < kRampUp ? static_cast<float>(t) / kRampUp : 1.0f;
    } else {
      scale = 1.0f - static_cast<float>(t - secs * 1000) / kRampDown;
    }
    for (int k = 0; k < 2; ++k) {
      ReadDjiRpm(k + 1, rpm[k], cnt[k], &temp[k]);
      if (cnt[k] != cnt_prev[k]) {
        cnt_prev[k] = cnt[k];
        last_new[k] = now;
      }
      const int a = rpm[k] < 0 ? -rpm[k] : rpm[k];
      if (a > max_abs[k]) max_abs[k] = a;
      const float target = static_cast<float>(tgt[k]) * scale;
      const float err = target - static_cast<float>(rpm[k]);
      integ[k] += kKi * err;
      if (integ[k] > kIntMax) integ[k] = kIntMax;
      if (integ[k] < -kIntMax) integ[k] = -kIntMax;
      int out = static_cast<int>(kKp * err + integ[k]);
      if (out > kOutMax) out = kOutMax;
      if (out < -kOutMax) out = -kOutMax;
      cmd[k] = out;
      const int at = tgt[k] < 0 ? -tgt[k] : tgt[k];
      if (now - last_new[k] > 100) { reason = "反馈丢失"; aborted = true; }
      else if (temp[k] > 75) { reason = "电调温度过高"; aborted = true; }
      else if (t > 800 && t < secs * 1000 && tgt[k] != 0 && (rpm[k] * tgt[k] < 0) && a > 300) { reason = "转向与目标相反"; aborted = true; }
      else if (a > at * 13 / 10 + 300) { reason = "转速超限"; aborted = true; }
      else if (t > 2500 && t < secs * 1000 && at > 500 && a < 150 && (cmd[k] >= kOutMax || cmd[k] <= -kOutMax)) { reason = "堵转"; aborted = true; }
    }
    if (aborted) break;
    SendDji200Two(can, static_cast<int16_t>(cmd[0]), static_cast<int16_t>(cmd[1]));
    if (t % 50 == 0) {
      char a0[12], a1[12];
      FmtAmp(a0, sizeof(a0), cmd[0]);
      FmtAmp(a1, sizeof(a1), cmd[1]);
      STDIO::Printf<"  t=%4dms 电调1 目标 %5d 转速 %5d 电流 %6s A %2d°C | 电调2 目标 %5d 转速 %5d 电流 %6s A %2d°C\r\n">(
          t, static_cast<int>(tgt[0] * scale), rpm[0], a0, temp[0], static_cast<int>(tgt[1] * scale), rpm[1], a1, temp[1]);
    }
    LibXR::Thread::Sleep(1);
  }
  for (int t = 0; t < 20; ++t) {
    SendDji200Two(can, 0, 0);
    LibXR::Thread::Sleep(1);
  }
  STDIO::Printf<"结束: %s, 期间最大|转速| 电调1 %d  电调2 %d rpm, 已回零\r\n">(reason, max_abs[0], max_abs[1]);
  return 0;
}

// fricramp <电调ID 1|2> <电流上限 -16384..16384> <升流秒 2..20> <停止转速 rpm 200..6000>
// 开环电流斜坡：单个电调，电流指令从 0 线性升到上限，每 100 ms 打印转速、电调回报的转矩电流和温度。
// 找出起转电流和 转速/电流 增益，用来整定速度环。停止条件：转速达到停止转速、温度 >=65°C、
// 反馈 100 ms 不更新、到达上限后保持 1 秒。结束后连发 20 帧零电流。
int FricRampCommand(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc != 5) {
    STDIO::Printf<"用法: fricramp <电调ID 1|2> <电流上限 -16384..16384> <升流秒 2..20> <停止转速 200..6000>\r\n">();
    return 1;
  }
  const int id = std::atoi(argv[1]);
  const int ceil_cmd = std::atoi(argv[2]);
  const int ramp_s = std::atoi(argv[3]);
  const int stop_rpm = std::atoi(argv[4]);
  if ((id != 1 && id != 2) || ceil_cmd < -16384 || ceil_cmd > 16384 || ceil_cmd == 0 || ramp_s < 2 || ramp_s > 20 ||
      stop_rpm < 200 || stop_rpm > 6000) {
    STDIO::Printf<"参数越界\r\n">();
    return 1;
  }
  LibXR::CAN* can = ctx->can[0];
  g_can_monitor.Reset();
  LibXR::Thread::Sleep(200);
  int rpm = 0, temp = 0, tq = 0;
  std::uint32_t cnt = 0, cnt_prev = 0;
  if (!ReadDjiRpm(id, rpm, cnt, &temp, &tq)) {
    STDIO::Printf<"电调ID %d 无反馈，不执行\r\n">(id);
    return 1;
  }
  if (rpm > 50 || rpm < -50) {
    STDIO::Printf<"电调ID %d 起始转速 %d rpm 不为零，不执行\r\n">(id, rpm);
    return 1;
  }
  cnt_prev = cnt;
  const int sgn = ceil_cmd < 0 ? -1 : 1;
  const int mag = ceil_cmd < 0 ? -ceil_cmd : ceil_cmd;
  const int ramp_ms = ramp_s * 1000;
  int max_abs = 0, cmd = 0, hold_ms = 0, breakaway = 0;
  const char* reason = "到达上限并保持 1 秒";
  const std::uint32_t t0 = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  std::uint32_t last_new = t0;
  for (int t = 0;; ++t) {
    const std::uint32_t now = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
    ReadDjiRpm(id, rpm, cnt, &temp, &tq);
    if (cnt != cnt_prev) {
      cnt_prev = cnt;
      last_new = now;
    }
    const int a = rpm < 0 ? -rpm : rpm;
    if (a > max_abs) max_abs = a;
    if (breakaway == 0 && a > 100) breakaway = cmd;
    if (now - last_new > 100) { reason = "反馈丢失"; break; }
    if (temp >= 65) { reason = "电调温度达到 65°C"; break; }
    if (a >= stop_rpm) { reason = "转速达到停止转速"; break; }
    if (t >= ramp_ms) {
      if (++hold_ms > 1000) break;
      cmd = mag * sgn;
    } else {
      cmd = static_cast<int>(static_cast<std::int64_t>(mag) * t / ramp_ms) * sgn;
    }
    int16_t c1 = id == 1 ? static_cast<int16_t>(cmd) : 0;
    int16_t c2 = id == 2 ? static_cast<int16_t>(cmd) : 0;
    SendDji200Two(can, c1, c2);
    if (t % 100 == 0) {
      char ac[12], aq[12];
      FmtAmp(ac, sizeof(ac), cmd);
      FmtAmp(aq, sizeof(aq), tq);
      STDIO::Printf<"  t=%5dms 电流指令 %6s A 转速 %6d 回报转矩电流 %6s A %2d°C\r\n">(t, ac, rpm, aq, temp);
    }
    LibXR::Thread::Sleep(1);
  }
  for (int t = 0; t < 20; ++t) {
    SendDji200Two(can, 0, 0);
    LibXR::Thread::Sleep(1);
  }
  char ab[12];
  FmtAmp(ab, sizeof(ab), breakaway);
  STDIO::Printf<"结束: %s, 最大|转速| %d rpm, 转速首次超过 100 rpm 时电流指令 %s A, 已回零\r\n">(reason, max_abs, ab);
  return 0;
}

// loader <电调ID 1..4> <目标转速 -6000..6000> <秒 1..300>：C610 + M2006 拨弹盘速度闭环测试。
// C610 满量程 ±10000 对应 ±10 A；输出限幅 ±6000（±6 A），含反馈丢失/超速/反向保护与卡弹退弹。
int LoaderCommand(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc != 4) {
    STDIO::Printf<"用法: loader <电调ID 1..4> <目标转速 -6000..6000> <秒 1..300>\r\n">();
    return 1;
  }
  const int id = std::atoi(argv[1]);
  const int tgt = std::atoi(argv[2]);
  const int secs = std::atoi(argv[3]);
  if (id < 1 || id > 4 || tgt < -6000 || tgt > 6000 || secs < 1 || secs > 300) {
    STDIO::Printf<"参数越界\r\n">();
    return 1;
  }
  constexpr float kKp = 3.0f;
  constexpr float kKi = 0.015f;
  constexpr float kIntMax = 4000.0f;
  constexpr int kOutMax = 6000;
  constexpr int kRampUp = 300, kRampDown = 300;
  LibXR::CAN* can = ctx->can[0];
  g_can_monitor.Reset();
  LibXR::Thread::Sleep(200);
  int rpm = 0, tq = 0;
  std::uint32_t cnt = 0, cnt_prev = 0;
  if (!ReadDjiRpm(id, rpm, cnt, nullptr, &tq)) {
    STDIO::Printf<"电调ID %d 无反馈，不执行\r\n">(id);
    return 1;
  }
  if (rpm > 100 || rpm < -100) {
    STDIO::Printf<"电调ID %d 起始转速 %d rpm 不为零，不执行\r\n">(id, rpm);
    return 1;
  }
  cnt_prev = cnt;
  float integ = 0.0f;
  int cmd = 0, max_abs = 0, stall_ms = 0, unjam_cnt = 0, unjam_timer = 0;
  const int sgn = tgt >= 0 ? 1 : -1;
  const int at = tgt < 0 ? -tgt : tgt;
  const char* reason = "正常结束";
  bool aborted = false;
  const std::uint32_t t0 = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  std::uint32_t last_new = t0;
  const int total = secs * 1000 + kRampDown;
  const int print_iv = secs > 10 ? 2000 : 250;
  for (int t = 0; t < total; ++t) {
    const std::uint32_t now = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
    ReadDjiRpm(id, rpm, cnt, nullptr, &tq);
    if (cnt != cnt_prev) {
      cnt_prev = cnt;
      last_new = now;
    }
    const int a = rpm < 0 ? -rpm : rpm;
    if (a > max_abs) max_abs = a;
    if (now - last_new > 100) { reason = "反馈丢失"; aborted = true; break; }
    if (a > at * 14 / 10 + 400) { reason = "转速超限"; aborted = true; break; }

    float scale = 1.0f;
    if (t < secs * 1000) {
      scale = t < kRampUp ? static_cast<float>(t) / kRampUp : 1.0f;
    } else {
      scale = 1.0f - static_cast<float>(t - secs * 1000) / kRampDown;
    }

    if (unjam_timer > 0) {
      cmd = unjam_timer > 100 ? -sgn * 3000 : 0;
      --unjam_timer;
      integ = 0.0f;
    } else {
      const float target = static_cast<float>(tgt) * scale;
      const float err = target - static_cast<float>(rpm);
      integ += kKi * err;
      if (integ > kIntMax) integ = kIntMax;
      if (integ < -kIntMax) integ = -kIntMax;
      int out = static_cast<int>(kKp * err + integ);
      if (out > kOutMax) out = kOutMax;
      if (out < -kOutMax) out = -kOutMax;
      cmd = out;
      if (t > 500 && t < secs * 1000 && tgt != 0 && (rpm * tgt < 0) && a > 300) {
        reason = "转向与目标相反";
        aborted = true;
        break;
      }
      if (t > 500 && t < secs * 1000 && at > 300 && a < 100 && (cmd >= kOutMax - 200 || cmd <= -kOutMax + 200)) {
        if (++stall_ms >= 400) {
          stall_ms = 0;
          if (++unjam_cnt > 10) {
            reason = "连续堵转超限";
            aborted = true;
            break;
          }
          unjam_timer = 350;  // 250ms 反转退弹 + 100ms 停顿
        }
      } else {
        stall_ms = 0;
      }
    }
    SendDji200(can, static_cast<int16_t>(cmd), id);
    if (t % print_iv == 0) {
      char ac[12], aq[12];
      const int c_centi = cmd / 10;
      const int ca = c_centi < 0 ? -c_centi : c_centi;
      std::snprintf(ac, sizeof(ac), "%s%d.%02d", c_centi < 0 ? "-" : "", ca / 100, ca % 100);
      const int q_centi = tq / 10;
      const int qa = q_centi < 0 ? -q_centi : q_centi;
      std::snprintf(aq, sizeof(aq), "%s%d.%02d", q_centi < 0 ? "-" : "", qa / 100, qa % 100);
      STDIO::Printf<"  t=%6dms tgt %5d rpm %5d cmd %6sA fb %6sA unjam %d\r\n">(
          t, static_cast<int>(tgt * scale), rpm, ac, aq, unjam_cnt);
    }
    LibXR::Thread::Sleep(1);
  }
  for (int t = 0; t < 20; ++t) {
    SendDji200(can, 0, id);
    LibXR::Thread::Sleep(1);
  }
  STDIO::Printf<"结束: %s, 期间最大|转速| %d rpm, 退弹 %d 次, 已回零\r\n">(reason, max_abs, unjam_cnt);
  return aborted ? 1 : 0;
}

// ---- DM4310（MIT 模式），FDCAN1，假定出厂量程 PMAX 12.5 / VMAX 30 / TMAX 10，反馈 ID（Master ID）= 0 ----
constexpr drivers::MitRange kDmRange{12.5f, 30.0f, 10.0f};

bool SendStd(LibXR::CAN* can, uint32_t id, const drivers::CanPayload& d) {
  LibXR::CAN::ClassicPack pack{};
  pack.id = id;
  pack.type = LibXR::CAN::Type::STANDARD;
  pack.dlc = 8;
  for (int i = 0; i < 8; ++i) {
    pack.data[i] = d[i];
  }
  return can->AddMessage(pack) == LibXR::ErrorCode::OK;
}

bool SendExt(LibXR::CAN* can, uint32_t id, const uint8_t* d, uint8_t dlc) {
  LibXR::CAN::ClassicPack pack{};
  pack.id = id;
  pack.type = LibXR::CAN::Type::EXTENDED;
  pack.dlc = dlc;
  for (int i = 0; i < 8; ++i) {
    pack.data[i] = (i < dlc) ? d[i] : 0;
  }
  return can->AddMessage(pack) == LibXR::ErrorCode::OK;
}

void PrintDmFeedback() {
  using LibXR::STDIO;
  for (std::size_t i = 0; i < g_can_monitor.Used(0); ++i) {
    drivers::CanFrameRecord r;
    if (!g_can_monitor.Snapshot(0, i, r) || r.extended || r.id != 0x000) {
      continue;
    }
    drivers::CanPayload d;
    for (int k = 0; k < 8; ++k) d[k] = r.data[k];
    drivers::MitFeedback fb;
    if (drivers::DecodeFeedback(d, kDmRange, fb)) {
      STDIO::Printf<"  反馈 0x000: 电机ID %u 状态 0x%X 位置 %d mrad 速度 %d mrad/s 力矩 %d mNm MOS %d°C 转子 %d°C\r\n">(
          static_cast<unsigned>(fb.motor_id), static_cast<unsigned>(fb.state),
          static_cast<int>(fb.position * 1000), static_cast<int>(fb.velocity * 1000),
          static_cast<int>(fb.torque * 1000), static_cast<int>(fb.mos_temp),
          static_cast<int>(fb.rotor_temp));
      return;
    }
  }
  STDIO::Printf<"  未收到 ID 0x000 的反馈\r\n">();
}

// 运行时改 FDCAN1 位速率（内核 120MHz，15 tq/bit，采样点 80%）。仅支持 125/250/500/1000 kbps。
bool SetCan1Kbps(int kbps) {
  uint32_t presc = 0, seg1 = 11, seg2 = 3, sjw = 3;
  if (kbps == 125 || kbps == 250 || kbps == 500 || kbps == 1000) {
    presc = 8u * (1000u / static_cast<uint32_t>(kbps));
  } else if (kbps == 2000) {
    presc = 4;
  } else if (kbps == 4000) {  // 30 tq/bit，采样点 80%
    presc = 1; seg1 = 23; seg2 = 6;
  } else if (kbps == 5000) {  // 24 tq/bit，采样点 83%
    presc = 1; seg1 = 19; seg2 = 4;
  } else {
    return false;
  }
  FDCAN_GlobalTypeDef* c = hfdcan1.Instance;
  SET_BIT(c->CCCR, FDCAN_CCCR_INIT);
  while ((c->CCCR & FDCAN_CCCR_INIT) == 0U) {
  }
  SET_BIT(c->CCCR, FDCAN_CCCR_CCE);
  c->NBTP = ((sjw - 1u) << FDCAN_NBTP_NSJW_Pos) | ((presc - 1u) << FDCAN_NBTP_NBRP_Pos) |
            ((seg1 - 1u) << FDCAN_NBTP_NTSEG1_Pos) | ((seg2 - 1u) << FDCAN_NBTP_NTSEG2_Pos);
  CLEAR_BIT(c->CCCR, FDCAN_CCCR_INIT);
  while ((c->CCCR & FDCAN_CCCR_INIT) != 0U) {
  }
  return true;
}

// dmscan：依次用 125/250/500/1000 kbps 向 ID 1..3 发失能帧，看 TEC 变化和回传帧数
int DmScanCommand(Send0Context* ctx, int /*argc*/, char** /*argv*/) {
  using LibXR::STDIO;
  const int rates[] = {2000, 4000, 5000};
  for (int kbps : rates) {
    SetCan1Kbps(kbps);
    LibXR::Thread::Sleep(20);
    g_can_monitor.Reset();
    const uint32_t tec0 = hfdcan1.Instance->ECR & 0xFFu;
    for (int id = 1; id <= 3; ++id) {
      SendStd(ctx->can[0], static_cast<uint32_t>(id), drivers::kDisableFrame);
      LibXR::Thread::Sleep(20);
    }
    const uint32_t tec1 = hfdcan1.Instance->ECR & 0xFFu;
    STDIO::Printf<"%4d kbps: TEC %u -> %u, 收到 %u 帧, PSR=0x%03X\r\n">(
        kbps, static_cast<unsigned>(tec0), static_cast<unsigned>(tec1),
        static_cast<unsigned>(g_can_monitor.Total(0)),
        static_cast<unsigned>(hfdcan1.Instance->PSR & 0x7FFu));
  }
  SetCan1Kbps(1000);
  STDIO::Printf<"已恢复 1000 kbps\r\n">();
  return 0;
}

// dm <id> dis|en|zero|clear|status
// dm <id> pos <mrad> <kp> <kd> <ms>   限幅 |位置|<=1000mrad kp<=20 kd<=2 ms<=2000，结束自动零增益
int DmCommand(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    STDIO::Printf<"用法: dm <id> dis|en|zero|clear|status | dm <id> pos <mrad> <kp> <kd> <ms>\r\n">();
    return 1;
  }
  const int id = std::atoi(argv[1]);
  if (id < 1 || id > 15) {
    STDIO::Printf<"id 越界\r\n">();
    return 1;
  }
  LibXR::CAN* can = ctx->can[0];
  const std::string_view sub = argv[2];
  g_can_monitor.Reset();
  if (sub == "dis" || sub == "en" || sub == "zero" || sub == "clear" || sub == "status") {
    const drivers::CanPayload& f = sub == "en"     ? drivers::kEnableFrame
                                   : sub == "zero" ? drivers::kSetZeroFrame
                                   : sub == "clear" ? drivers::kClearErrorFrame
                                                    : drivers::kDisableFrame;
    SendStd(can, static_cast<uint32_t>(id), f);
    LibXR::Thread::Sleep(50);
    PrintDmFeedback();
    return 0;
  }
  if (sub == "pos" && argc >= 7) {
    const int mrad = std::atoi(argv[3]);
    const float kp = static_cast<float>(std::atoi(argv[4]));
    const float kd = static_cast<float>(std::atoi(argv[5]));
    const int ms = std::atoi(argv[6]);
    if (mrad < -1000 || mrad > 1000 || kp < 0 || kp > 20 || kd < 0 || kd > 2 || ms < 1 || ms > 2000) {
      STDIO::Printf<"参数越界\r\n">();
      return 1;
    }
    drivers::MitCommand c;
    c.position = static_cast<float>(mrad) / 1000.0f;
    c.kp = kp;
    c.kd = kd;
    SendStd(can, static_cast<uint32_t>(id), drivers::kEnableFrame);
    LibXR::Thread::Sleep(20);
    for (int t = 0; t < ms; t += 5) {
      SendStd(can, static_cast<uint32_t>(id), drivers::EncodeCommand(c, kDmRange));
      LibXR::Thread::Sleep(5);
    }
    PrintDmFeedback();
    drivers::MitCommand z;
    for (int t = 0; t < 10; ++t) {
      SendStd(can, static_cast<uint32_t>(id), drivers::EncodeCommand(z, kDmRange));
      LibXR::Thread::Sleep(5);
    }
    SendStd(can, static_cast<uint32_t>(id), drivers::kDisableFrame);
    STDIO::Printf<"完成, 已零增益并失能\r\n">();
    return 0;
  }
  STDIO::Printf<"未知子命令\r\n">();
  return 1;
}

// ---- 小米铁蛋关节电机（传统 MIT 标准帧），FDCAN1，反馈共用 ID 0x006，数据区[0]低 4 位为电机 ID ----
// mi <id> ping：只发一帧零增益零力矩指令（不使能），取回该电机的反馈，位置同时按 ±12.5 与 ±95.5 两种量程解码。
int MiHome(Send0Context* ctx, int argc, char** argv);

int MiCommand(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc >= 2 && std::string_view(argv[1]) == "home") return MiHome(ctx, argc, argv);
  if (argc < 3 || std::string_view(argv[2]) != "ping") {
    STDIO::Printf<"用法: mi <id 1..15> ping | mi home <kp> <kd> <爬升秒> <保持秒> <id1> <目标1> [<id2> <目标2>]\r\n">();
    return 1;
  }
  const int id = std::atoi(argv[1]);
  if (id < 1 || id > 15) {
    STDIO::Printf<"id 越界\r\n">();
    return 1;
  }
  constexpr drivers::MitRange kRangeA{12.5f, 45.0f, 18.0f};
  constexpr drivers::MitRange kRangeB{95.5f, 45.0f, 18.0f};
  const std::size_t bus = PickCanBus(0x006);
  g_can_monitor.Reset();
  const drivers::MitCommand zero;  // 位置 0、速度 0、kp 0、kd 0、力矩 0
  SendStd(ctx->can[bus], static_cast<uint32_t>(id), drivers::EncodeCommand(zero, kRangeA));
  for (int t = 0; t < 100; ++t) {
    LibXR::Thread::Sleep(2);
    for (std::size_t i = 0; i < g_can_monitor.Used(bus); ++i) {
      drivers::CanFrameRecord r;
      if (!g_can_monitor.Snapshot(bus, i, r) || r.extended || r.id != 0x006 ||
          (r.data[0] & 0x0F) != id) {
        continue;
      }
      drivers::CanPayload d;
      for (int k = 0; k < 8; ++k) d[k] = r.data[k];
      if (drivers::IsXiaomiHeartbeatFrame(d)) {
        continue;
      }
      drivers::MitFeedback a, b;
      drivers::DecodeFeedback(d, kRangeA, a);
      drivers::DecodeFeedback(d, kRangeB, b);
      STDIO::Printf<"电机%d (FDCAN%u) 原始 %02X %02X %02X %02X %02X %02X %02X %02X\r\n">(
          id, static_cast<unsigned>(bus + 1), d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
      STDIO::Printf<"  状态 0x%X 位置原始 %u  按±12.5: %d mrad  按±95.5: %d mrad\r\n">(
          static_cast<unsigned>(a.state), static_cast<unsigned>((d[1] << 8) | d[2]),
          static_cast<int>(a.position * 1000), static_cast<int>(b.position * 1000));
      STDIO::Printf<"  速度 %d mrad/s  力矩 %d mNm  温度字节 %d / %d\r\n">(
          static_cast<int>(a.velocity * 1000), static_cast<int>(a.torque * 1000),
          static_cast<int>(a.mos_temp), static_cast<int>(a.rotor_temp));
      return 0;
    }
  }
  STDIO::Printf<"电机%d 200ms 内无反馈\r\n">(id);
  return 1;
}

// mi home <kp 0..45> <kd 0..2.5> <爬升秒 3..30> <保持秒 0..30> <id1> <目标1> [<id2> <目标2>]
// 目标为 16 位原始位置计数（中点 32767 即位置 0），与 PMAX 无关；原车复位姿态见 H7 Chassis_Position_Control。
// 先零增益取当前位置，使能后用 smoothstep 从当前位置走向目标。
// 保护：目标偏离中点 > 9000、起点距目标 > 9000、反馈 300ms 丢失、跟踪误差 > 1000 计数、
// |反馈力矩| > 8 N·m（按 TMAX 18 解码）都会中止。结束（含中止）先纯阻尼 1.5s 放下，再零增益并失能。
int MiHome(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc != 8 && argc != 10) {
    STDIO::Printf<"用法: mi home <kp 0..45> <kd 0..2.5> <爬升秒 3..30> <保持秒 0..30> <id1> <目标1> [<id2> <目标2>]\r\n">();
    return 1;
  }
  const float kp = std::atof(argv[2]);
  const float kd = std::atof(argv[3]);
  const int ramp_s = std::atoi(argv[4]);
  const int hold_s = std::atoi(argv[5]);
  int ids[2] = {std::atoi(argv[6]), argc > 8 ? std::atoi(argv[8]) : 0};
  int tgts[2] = {std::atoi(argv[7]), argc > 8 ? std::atoi(argv[9]) : 0};
  const int n = argc > 8 ? 2 : 1;
  if (!(kp >= 0.0f && kp <= 45.0f) || !(kd >= 0.0f && kd <= 2.5f) || ramp_s < 3 || ramp_s > 30 ||
      hold_s < 0 || hold_s > 30) {
    STDIO::Printf<"参数越界\r\n">();
    return 1;
  }
  for (int k = 0; k < n; ++k) {
    if (ids[k] < 1 || ids[k] > 15 || (k == 1 && ids[1] == ids[0])) {
      STDIO::Printf<"id 无效\r\n">();
      return 1;
    }
  }
  constexpr drivers::MitRange kRange{12.5f, 45.0f, 18.0f};
  constexpr int kMaxStart = 18000;
  constexpr int kMaxTrack = 1800;
  constexpr int kMaxTorqueMnm = 8000;
  const drivers::MitCommand zero;
  const drivers::CanPayload zp = drivers::EncodeCommand(zero, kRange);
  const int center = (zp[0] << 8) | zp[1];
  const std::size_t bus = PickCanBus(0x006);
  LibXR::CAN* can = ctx->can[bus];

  struct M {
    int id;
    int start = 0;
    int fb = 0;
    uint32_t seen_ms = 0;
    uint32_t last_count = 0;
    int tq_raw = 2047;
    int target = 0;
  } m[2];
  for (int k = 0; k < n; ++k) {
    m[k].id = ids[k];
    m[k].target = tgts[k];
    const int off = tgts[k] > center ? tgts[k] - center : center - tgts[k];
    if (off > kMaxStart) {
      STDIO::Printf<"电机%d 目标 %d 偏离中点过大，拒绝执行\r\n">(ids[k], tgts[k]);
      return 1;
    }
  }
  auto tq_mnm = [](int raw) { return static_cast<int>((raw / 4095.0f * 2.0f - 1.0f) * 18000.0f); };

  // 发一帧并取该电机的新反馈；返回是否收到
  auto exchange = [&](M& mo, int pos_raw, float kp_, float kd_) {
    drivers::MitCommand c;
    c.kp = kp_;
    c.kd = kd_;
    drivers::CanPayload d = drivers::EncodeCommand(c, kRange);
    d[0] = static_cast<std::uint8_t>(pos_raw >> 8);
    d[1] = static_cast<std::uint8_t>(pos_raw & 0xFF);
    SendStd(can, static_cast<uint32_t>(mo.id), d);
    LibXR::Thread::Sleep(2);
    for (std::size_t i = 0; i < g_can_monitor.Used(bus); ++i) {
      drivers::CanFrameRecord r;
      if (!g_can_monitor.Snapshot(bus, i, r) || r.extended || r.id != 0x006) continue;
      if ((r.data[0] & 0x0F) != mo.id || r.count == mo.last_count) continue;
      drivers::CanPayload raw_d{};
      for (int b = 0; b < 8; ++b) raw_d[b] = r.data[b];
      if (drivers::IsXiaomiHeartbeatFrame(raw_d)) continue;
      mo.last_count = r.count;
      mo.fb = (r.data[1] << 8) | r.data[2];
      mo.tq_raw = ((r.data[4] & 0x0F) << 8) | r.data[5];
      mo.seen_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
      return true;
    }
    return false;
  };
  auto release = [&]() {
    // 纯阻尼（kp=0）放下，防止松开瞬间腿在重力下甩落
    const float kd_rel = kd > 1.0f ? kd : 1.0f;
    for (int t = 0; t < 1500; t += 2 * n) {
      for (int k = 0; k < n; ++k) exchange(m[k], m[k].fb, 0.0f, kd_rel);
    }
    for (int k = 0; k < n; ++k) {
      for (int t = 0; t < 5; ++t) {
        SendStd(can, static_cast<uint32_t>(m[k].id), zp);
        LibXR::Thread::Sleep(2);
      }
      SendStd(can, static_cast<uint32_t>(m[k].id), drivers::kDisableFrame);
      LibXR::Thread::Sleep(2);
    }
  };

  g_can_monitor.Reset();
  // 1) 零增益取起点，不使能
  for (int k = 0; k < n; ++k) {
    bool got = false;
    for (int t = 0; t < 20 && !got; ++t) got = exchange(m[k], center, 0.0f, 0.0f);
    if (!got) {
      STDIO::Printf<"电机%d 无反馈，未使能\r\n">(m[k].id);
      return 1;
    }
    m[k].start = m[k].fb;
    const int dist = m[k].start > m[k].target ? m[k].start - m[k].target : m[k].target - m[k].start;
    STDIO::Printf<"电机%d 起点原始 %d, 目标 %d, 距离 %d 计数\r\n">(m[k].id, m[k].start, m[k].target, dist);
    if (dist > kMaxStart) {
      STDIO::Printf<"起点距目标过大，拒绝执行\r\n">();
      return 1;
    }
  }
  // 2) 使能后先在当前位置保持，避免使能瞬间跳变
  for (int k = 0; k < n; ++k) {
    SendStd(can, static_cast<uint32_t>(m[k].id), drivers::kEnableFrame);
    LibXR::Thread::Sleep(20);
  }
  const uint32_t t0 = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
  for (int k = 0; k < n; ++k) m[k].seen_ms = t0;
  const uint32_t total_ms = static_cast<uint32_t>((ramp_s + hold_s) * 1000);
  uint32_t next_print = 0;
  bool aborted = false;
  while (!aborted) {
    const uint32_t el = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()) - t0;
    if (el >= total_ms) break;
    float u = static_cast<float>(el) / static_cast<float>(ramp_s * 1000);
    if (u > 1.0f) u = 1.0f;
    const float sm = u * u * (3.0f - 2.0f * u);
    for (int k = 0; k < n; ++k) {
      const int cmd = m[k].start + static_cast<int>((m[k].target - m[k].start) * sm);
      exchange(m[k], cmd, kp, kd);
      const uint32_t now = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
      const int err = m[k].fb > cmd ? m[k].fb - cmd : cmd - m[k].fb;
      if (now - m[k].seen_ms > 300) {
        STDIO::Printf<"中止: 电机%d 反馈丢失\r\n">(m[k].id);
        aborted = true;
      } else if (err > kMaxTrack) {
        STDIO::Printf<"中止: 电机%d 跟踪误差 %d 计数\r\n">(m[k].id, err);
        aborted = true;
      } else if (tq_mnm(m[k].tq_raw) > kMaxTorqueMnm || tq_mnm(m[k].tq_raw) < -kMaxTorqueMnm) {
        STDIO::Printf<"中止: 电机%d 力矩 %d mNm 超限\r\n">(m[k].id, tq_mnm(m[k].tq_raw));
        aborted = true;
      }
      if (el >= next_print) {
        STDIO::Printf<"  t=%ums 电机%d 指令 %d 反馈 %d 误差 %d 力矩 %d mNm\r\n">(
            static_cast<unsigned>(el), m[k].id, cmd, m[k].fb, err, tq_mnm(m[k].tq_raw));
      }
    }
    if (el >= next_print) next_print += 500;
    LibXR::Thread::Sleep(1);
  }
  release();
  for (int k = 0; k < n; ++k) {
    STDIO::Printf<"电机%d 终点原始 %d (目标 %d), 已阻尼放下并失能\r\n">(m[k].id, m[k].fb, m[k].target);
  }
  return aborted ? 1 : 0;
}

// chassistest <转速2 -6000..6000> <转速4 -6000..6000> <秒 1..30>：
// 4 路小米关节（4->33440, 2->37386, 5->32093, 3->28147，10s 升起并保持）与 2 路轮电机 C620（ID 2、4 速度闭环）同步运行测试。
int ChassisTestCommand(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc != 4) {
    STDIO::Printf<"用法: chassistest <转速2 -6000..6000> <转速4 -6000..6000> <秒 1..30>\r\n">();
    return 1;
  }
  const int tgt2 = std::atoi(argv[1]);
  const int tgt4 = std::atoi(argv[2]);
  const int secs = std::atoi(argv[3]);
  if (tgt2 < -6000 || tgt2 > 6000 || tgt4 < -6000 || tgt4 > 6000 || secs < 1 || secs > 30) {
    STDIO::Printf<"参数越界\r\n">();
    return 1;
  }

  constexpr int kIds[4] = {4, 2, 5, 3};
  constexpr int kTgts[4] = {33440, 37386, 32093, 28147};
  constexpr float kKp = 30.0f;
  constexpr float kKd = 1.0f;
  constexpr int kRampS = 10;
  constexpr drivers::MitRange kRange{12.5f, 45.0f, 18.0f};
  constexpr int kMaxStart = 18000;
  constexpr int kMaxTrack = 1800;
  constexpr int kMaxTorqueMnm = 8000;

  const drivers::MitCommand zero;
  const drivers::CanPayload zp = drivers::EncodeCommand(zero, kRange);
  const int center = (zp[0] << 8) | zp[1];
  const std::size_t hip_bus = PickCanBus(0x006);
  LibXR::CAN* hip_can = ctx->can[hip_bus];
  const std::size_t wheel_bus = PickCanBus(0x202);
  LibXR::CAN* wheel_can = ctx->can[wheel_bus];

  struct J {
    int id;
    int start = 0;
    int fb = 0;
    uint32_t seen_ms = 0;
    uint32_t last_count = 0;
    int tq_raw = 2047;
    int target = 0;
  } j[4];
  for (int k = 0; k < 4; ++k) {
    j[k].id = kIds[k];
    j[k].target = kTgts[k];
  }
  struct W {
    int id;
    int target = 0;
    int rpm = 0;
    int max_abs = 0;
    int tq = 0;
    int temp = 0;
    float integ = 0.0f;
    int cmd = 0;
    uint32_t seen_ms = 0;
    uint32_t last_count = 0;
    bool ok = false;
  } w[2] = {{2, tgt2}, {4, tgt4}};

  auto tq_mnm = [](int raw) { return static_cast<int>((raw / 4095.0f * 2.0f - 1.0f) * 18000.0f); };
  auto send_wheels = [&](int16_t c2, int16_t c4) {
    LibXR::CAN::ClassicPack pack{};
    pack.id = 0x200;
    pack.type = LibXR::CAN::Type::STANDARD;
    pack.dlc = 8;
    for (auto& b : pack.data) b = 0;
    pack.data[2] = static_cast<uint8_t>(static_cast<uint16_t>(c2) >> 8);
    pack.data[3] = static_cast<uint8_t>(static_cast<uint16_t>(c2) & 0xFF);
    pack.data[6] = static_cast<uint8_t>(static_cast<uint16_t>(c4) >> 8);
    pack.data[7] = static_cast<uint8_t>(static_cast<uint16_t>(c4) & 0xFF);
    wheel_can->AddMessage(pack);
  };
  auto read_wheels = [&](uint32_t now) {
    for (std::size_t i = 0; i < g_can_monitor.Used(wheel_bus); ++i) {
      drivers::CanFrameRecord r;
      if (!g_can_monitor.Snapshot(wheel_bus, i, r) || r.extended) continue;
      for (int idx = 0; idx < 2; ++idx) {
        if (r.id != static_cast<uint32_t>(0x200 + w[idx].id)) continue;
        if (r.count != w[idx].last_count) {
          w[idx].last_count = r.count;
          w[idx].seen_ms = now;
          w[idx].ok = true;
        }
        w[idx].rpm = static_cast<int16_t>((r.data[2] << 8) | r.data[3]);
        w[idx].tq = static_cast<int16_t>((r.data[4] << 8) | r.data[5]);
        w[idx].temp = r.data[6];
        const int a = w[idx].rpm < 0 ? -w[idx].rpm : w[idx].rpm;
        if (a > w[idx].max_abs) w[idx].max_abs = a;
      }
    }
  };
  auto exchange_j = [&](J& mo, int pos_raw, float kp_, float kd_) {
    drivers::MitCommand c;
    c.kp = kp_;
    c.kd = kd_;
    drivers::CanPayload d = drivers::EncodeCommand(c, kRange);
    d[0] = static_cast<std::uint8_t>(pos_raw >> 8);
    d[1] = static_cast<std::uint8_t>(pos_raw & 0xFF);
    SendStd(hip_can, static_cast<uint32_t>(mo.id), d);
    LibXR::Thread::Sleep(2);
    for (std::size_t i = 0; i < g_can_monitor.Used(hip_bus); ++i) {
      drivers::CanFrameRecord r;
      if (!g_can_monitor.Snapshot(hip_bus, i, r) || r.extended || r.id != 0x006) continue;
      if ((r.data[0] & 0x0F) != mo.id || r.count == mo.last_count) continue;
      drivers::CanPayload raw_d{};
      for (int b = 0; b < 8; ++b) raw_d[b] = r.data[b];
      if (drivers::IsXiaomiHeartbeatFrame(raw_d)) continue;
      mo.last_count = r.count;
      mo.fb = (r.data[1] << 8) | r.data[2];
      mo.tq_raw = ((r.data[4] & 0x0F) << 8) | r.data[5];
      mo.seen_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
      return true;
    }
    return false;
  };

  g_can_monitor.Reset();
  LibXR::Thread::Sleep(150);
  read_wheels(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()));
  for (int idx = 0; idx < 2; ++idx) {
    if (!w[idx].ok) {
      STDIO::Printf<"轮电机电调ID %d 无反馈，未启动\r\n">(w[idx].id);
      return 1;
    }
  }
  for (int k = 0; k < 4; ++k) {
    bool got = false;
    for (int t = 0; t < 20 && !got; ++t) got = exchange_j(j[k], center, 0.0f, 0.0f);
    if (!got) {
      STDIO::Printf<"关节电机%d 无反馈，未使能\r\n">(j[k].id);
      return 1;
    }
    j[k].start = j[k].fb;
    const int dist = j[k].start > j[k].target ? j[k].start - j[k].target : j[k].target - j[k].start;
    STDIO::Printf<"关节%d 起点 %d -> 目标 %d (距离 %d)\r\n">(j[k].id, j[k].start, j[k].target, dist);
    if (dist > kMaxStart) {
      STDIO::Printf<"关节%d 起点距目标过大，拒绝执行\r\n">(j[k].id);
      return 1;
    }
  }

  for (int k = 0; k < 4; ++k) {
    SendStd(hip_can, static_cast<uint32_t>(j[k].id), drivers::kEnableFrame);
    LibXR::Thread::Sleep(10);
  }
  const uint32_t t0 = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
  for (int k = 0; k < 4; ++k) j[k].seen_ms = t0;
  w[0].seen_ms = w[1].seen_ms = t0;
  const uint32_t total_ms = static_cast<uint32_t>(secs * 1000);
  uint32_t next_print = 0;
  bool aborted = false;

  while (!aborted) {
    const uint32_t now = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    const uint32_t el = now - t0;
    if (el >= total_ms) break;
    float u = static_cast<float>(el) / static_cast<float>(kRampS * 1000);
    if (u > 1.0f) u = 1.0f;
    const float sm = u * u * (3.0f - 2.0f * u);

    for (int k = 0; k < 4; ++k) {
      if ((k & 1) == 0) {
        read_wheels(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()));
        for (int idx = 0; idx < 2; ++idx) {
          const float err_w = static_cast<float>(w[idx].target - w[idx].rpm);
          w[idx].integ += 0.03f * err_w;
          if (w[idx].integ > 4000.0f) w[idx].integ = 4000.0f;
          if (w[idx].integ < -4000.0f) w[idx].integ = -4000.0f;
          int out = static_cast<int>(1.5f * err_w + w[idx].integ);
          if (out > 4000) out = 4000;
          if (out < -4000) out = -4000;
          w[idx].cmd = out;
        }
        send_wheels(static_cast<int16_t>(w[0].cmd), static_cast<int16_t>(w[1].cmd));
      }
      const int cmd = j[k].start + static_cast<int>((j[k].target - j[k].start) * sm);
      exchange_j(j[k], cmd, kKp, kKd);
      const uint32_t t_now = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
      const int err = j[k].fb > cmd ? j[k].fb - cmd : cmd - j[k].fb;
      if (t_now - j[k].seen_ms > 300) {
        STDIO::Printf<"中止: 关节%d 反馈丢失\r\n">(j[k].id);
        aborted = true;
        break;
      }
      if (err > kMaxTrack) {
        STDIO::Printf<"中止: 关节%d 跟踪误差 %d\r\n">(j[k].id, err);
        aborted = true;
        break;
      }
      if (tq_mnm(j[k].tq_raw) > kMaxTorqueMnm || tq_mnm(j[k].tq_raw) < -kMaxTorqueMnm) {
        STDIO::Printf<"中止: 关节%d 力矩 %d mNm 超限\r\n">(j[k].id, tq_mnm(j[k].tq_raw));
        aborted = true;
        break;
      }
    }
    if (aborted) break;

    const uint32_t w_now = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    read_wheels(w_now);
    for (int idx = 0; idx < 2; ++idx) {
      if (w_now - w[idx].seen_ms > 300) {
        STDIO::Printf<"中止: 轮电机ID %d 反馈丢失\r\n">(w[idx].id);
        aborted = true;
      } else if (w[idx].temp > 75) {
        STDIO::Printf<"中止: 轮电机ID %d 温度 %dC 过高\r\n">(w[idx].id, w[idx].temp);
        aborted = true;
      } else if (w[idx].rpm > 9000 || w[idx].rpm < -9000) {
        STDIO::Printf<"中止: 轮电机ID %d 转速 %d 超限\r\n">(w[idx].id, w[idx].rpm);
        aborted = true;
      }
    }
    if (aborted) break;

    if (el >= next_print) {
      STDIO::Printf<"  t=%2us | J4:%d J2:%d J5:%d J3:%d | W2:%5d(%2dC) W4:%5d(%2dC)\r\n">(
          static_cast<unsigned>(el / 1000), j[0].fb, j[1].fb, j[2].fb, j[3].fb,
          w[0].rpm, w[0].temp, w[1].rpm, w[1].temp);
      next_print += 1000;
    }
  }

  for (int t = 0; t < 20; ++t) {
    send_wheels(0, 0);
    LibXR::Thread::Sleep(1);
  }
  for (int t = 0; t < 1500; t += 8) {
    for (int k = 0; k < 4; ++k) exchange_j(j[k], j[k].fb, 0.0f, kKd);
  }
  for (int k = 0; k < 4; ++k) {
    for (int t = 0; t < 5; ++t) {
      SendStd(hip_can, static_cast<uint32_t>(j[k].id), zp);
      LibXR::Thread::Sleep(2);
    }
    SendStd(hip_can, static_cast<uint32_t>(j[k].id), drivers::kDisableFrame);
    LibXR::Thread::Sleep(2);
  }
  STDIO::Printf<"结束: %s, W2最大|转速|=%d rpm, W4最大|转速|=%d rpm, 关节与轮电机已回零失能\r\n">(
      aborted ? "中止" : "正常完成", w[0].max_abs, w[1].max_abs);
  return aborted ? 1 : 0;
}

// wheels <转速2 -6000..6000> <转速4 -6000..6000> <秒 1..300> [kp 0.5..20] [ki 0..0.2]：
// 仅运行左右轮电机 C620（ID 2、4 1kHz 速度闭环，不动关节），每 200ms 输出转速、指令电流、反馈电流与温度，用于 PID 校准与效率对比。
int WheelsCommand(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc != 4 && argc != 6) {
    STDIO::Printf<"用法: wheels <转速2 -6000..6000> <转速4 -6000..6000> <秒 1..300> [kp] [ki]\r\n">();
    return 1;
  }
  const int tgt2 = std::atoi(argv[1]);
  const int tgt4 = std::atoi(argv[2]);
  const int secs = std::atoi(argv[3]);
  const float kp = argc == 6 ? static_cast<float>(std::atof(argv[4])) : 5.0f;
  const float ki = argc == 6 ? static_cast<float>(std::atof(argv[5])) : 0.02f;
  if (tgt2 < -6000 || tgt2 > 6000 || tgt4 < -6000 || tgt4 > 6000 || secs < 1 || secs > 300 ||
      !(kp >= 0.5f && kp <= 20.0f) || !(ki >= 0.0f && ki <= 0.2f)) {
    STDIO::Printf<"参数越界\r\n">();
    return 1;
  }

  const std::size_t bus = PickCanBus(0x202);
  LibXR::CAN* can = ctx->can[bus];

  struct W {
    int id;
    int target = 0;
    float ref = 0.0f;
    int rpm = 0;
    int max_abs = 0;
    int tq = 0;
    int temp = 0;
    float integ = 0.0f;
    int cmd = 0;
    uint32_t seen_ms = 0;
    uint32_t last_count = 0;
    bool ok = false;
  } w[2] = {{2, tgt2}, {4, tgt4}};

  auto send_wheels = [&](int16_t c2, int16_t c4) {
    LibXR::CAN::ClassicPack pack{};
    pack.id = 0x200;
    pack.type = LibXR::CAN::Type::STANDARD;
    pack.dlc = 8;
    for (auto& b : pack.data) b = 0;
    pack.data[2] = static_cast<uint8_t>(static_cast<uint16_t>(c2) >> 8);
    pack.data[3] = static_cast<uint8_t>(static_cast<uint16_t>(c2) & 0xFF);
    pack.data[6] = static_cast<uint8_t>(static_cast<uint16_t>(c4) >> 8);
    pack.data[7] = static_cast<uint8_t>(static_cast<uint16_t>(c4) & 0xFF);
    can->AddMessage(pack);
  };
  auto read_wheels = [&](uint32_t now) {
    for (std::size_t i = 0; i < g_can_monitor.Used(bus); ++i) {
      drivers::CanFrameRecord r;
      if (!g_can_monitor.Snapshot(bus, i, r) || r.extended) continue;
      for (int idx = 0; idx < 2; ++idx) {
        if (r.id != static_cast<uint32_t>(0x200 + w[idx].id)) continue;
        if (r.count != w[idx].last_count) {
          w[idx].last_count = r.count;
          w[idx].seen_ms = now;
          w[idx].ok = true;
        }
        w[idx].rpm = static_cast<int16_t>((r.data[2] << 8) | r.data[3]);
        w[idx].tq = static_cast<int16_t>((r.data[4] << 8) | r.data[5]);
        w[idx].temp = r.data[6];
        const int a = w[idx].rpm < 0 ? -w[idx].rpm : w[idx].rpm;
        if (a > w[idx].max_abs) w[idx].max_abs = a;
      }
    }
  };

  g_can_monitor.Reset();
  LibXR::Thread::Sleep(150);
  read_wheels(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()));
  for (int idx = 0; idx < 2; ++idx) {
    if (!w[idx].ok) {
      STDIO::Printf<"轮电机电调ID %d 无反馈，未启动\r\n">(w[idx].id);
      return 1;
    }
  }

  const uint32_t t0 = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
  w[0].seen_ms = w[1].seen_ms = t0;
  const uint32_t total_ms = static_cast<uint32_t>(secs * 1000);
  uint32_t next_print = 0;
  bool aborted = false;

  while (!aborted) {
    const uint32_t now = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    const uint32_t el = now - t0;
    if (el >= total_ms) break;

    read_wheels(now);
    for (int idx = 0; idx < 2; ++idx) {
      if (now - w[idx].seen_ms > 300) {
        STDIO::Printf<"中止: 轮电机ID %d 反馈丢失\r\n">(w[idx].id);
        aborted = true;
        break;
      }
      if (w[idx].temp > 75) {
        STDIO::Printf<"中止: 轮电机ID %d 温度 %dC 过高\r\n">(w[idx].id, w[idx].temp);
        aborted = true;
        break;
      }
      if (w[idx].rpm > 9000 || w[idx].rpm < -9000) {
        STDIO::Printf<"中止: 轮电机ID %d 转速 %d 超限\r\n">(w[idx].id, w[idx].rpm);
        aborted = true;
        break;
      }
      const float step = 2.0f;  // 2000 rpm/s @ 1ms
      if (w[idx].ref < static_cast<float>(w[idx].target)) {
        w[idx].ref += step;
        if (w[idx].ref > static_cast<float>(w[idx].target)) w[idx].ref = static_cast<float>(w[idx].target);
      } else if (w[idx].ref > static_cast<float>(w[idx].target)) {
        w[idx].ref -= step;
        if (w[idx].ref < static_cast<float>(w[idx].target)) w[idx].ref = static_cast<float>(w[idx].target);
      }
      const float err_w = w[idx].ref - static_cast<float>(w[idx].rpm);
      w[idx].integ += ki * err_w;
      if (w[idx].integ > 6000.0f) w[idx].integ = 6000.0f;
      if (w[idx].integ < -6000.0f) w[idx].integ = -6000.0f;
      int out = static_cast<int>(kp * err_w + w[idx].integ);
      if (out > 6000) out = 6000;
      if (out < -6000) out = -6000;
      w[idx].cmd = out;
    }
    if (aborted) break;

    send_wheels(static_cast<int16_t>(w[0].cmd), static_cast<int16_t>(w[1].cmd));

    if (el >= next_print) {
      char c2[16], f2[16], c4[16], f4[16];
      FmtAmp(c2, sizeof(c2), w[0].cmd);
      FmtAmp(f2, sizeof(f2), w[0].tq);
      FmtAmp(c4, sizeof(c4), w[1].cmd);
      FmtAmp(f4, sizeof(f4), w[1].tq);
      STDIO::Printf<"  t=%5ums | W2 rpm %5d cmd %sA fb %sA %2dC | W4 rpm %5d cmd %sA fb %sA %2dC\r\n">(
          static_cast<unsigned>(el), w[0].rpm, c2, f2, w[0].temp, w[1].rpm, c4, f4, w[1].temp);
      next_print += 200;
    }
    LibXR::Thread::Sleep(1);
  }

  for (int t = 0; t < 20; ++t) {
    send_wheels(0, 0);
    LibXR::Thread::Sleep(1);
  }
  STDIO::Printf<"结束: %s, W2最大|转速|=%d rpm, W4最大|转速|=%d rpm, 已回零\r\n">(
      aborted ? "中止" : "正常完成", w[0].max_abs, w[1].max_abs);
  return aborted ? 1 : 0;
}

struct SelfTestContext {
  LibXR::ADC* adc_ch4;
  LibXR::ADC* adc_ch19;
};

int SelfTestCommand(SelfTestContext* ctx, int /*argc*/, char** /*argv*/) {
  using LibXR::STDIO;
  // 1) 芯片与时钟信息
  const uint32_t dev_id = HAL_GetDEVID();
  const uint32_t rev_id = HAL_GetREVID();
  const uint32_t uid0 = HAL_GetUIDw0();
  const uint32_t uid1 = HAL_GetUIDw1();
  const uint32_t uid2 = HAL_GetUIDw2();
  const uint16_t flash_kb = *reinterpret_cast<const volatile uint16_t*>(0x1FF1E880UL);
  STDIO::Printf<"MCU: DEV=0x%03lX REV=0x%04lX Flash=%uKB\r\n">(
      static_cast<unsigned long>(dev_id), static_cast<unsigned long>(rev_id),
      static_cast<unsigned>(flash_kb));
  STDIO::Printf<"UID: %08lX-%08lX-%08lX\r\n">(
      static_cast<unsigned long>(uid0), static_cast<unsigned long>(uid1),
      static_cast<unsigned long>(uid2));
  STDIO::Printf<"CLK: SYS=%luMHz HCLK=%luMHz PCLK1=%luMHz FreeHeap=%uB\r\n">(
      static_cast<unsigned long>(HAL_RCC_GetSysClockFreq() / 1000000UL),
      static_cast<unsigned long>(HAL_RCC_GetHCLKFreq() / 1000000UL),
      static_cast<unsigned long>(HAL_RCC_GetPCLK1Freq() / 1000000UL),
      static_cast<unsigned>(xPortGetFreeHeapSize()));

  // 2) 板载 BMI088 (SPI2, ACC_CS=PC0, GYRO_CS=PC3)
  if (g_chassis_balance.IsArmed()) {
    STDIO::Printf<"BMI088 : 已跳过 (RL 处于解锁态，请先 rl stop)\r\n">();
  } else if (g_chassis_balance.AcquireSpi2(100)) {
    auto spi_xfer = [](GPIO_TypeDef* port, uint16_t pin, const uint8_t* tx, uint8_t* rx, uint16_t n) {
      HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
      const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi2, const_cast<uint8_t*>(tx), rx, n, 50);
      HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
      return st == HAL_OK;
    };
    HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_SET);
    LibXR::Thread::Sleep(2);

    // ACC 上电后需一次上升沿/dummy 读切换到 SPI 模式
    uint8_t tx3[3] = {0x80 | 0x00, 0x00, 0x00}, rx3[3] = {0, 0, 0};
    spi_xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, tx3, rx3, 3);
    LibXR::Thread::Sleep(2);
    bool acc_ok = spi_xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, tx3, rx3, 3);
    const uint8_t acc_id = rx3[2];

    // 打开 ACC 电源 (PWR_CONF=0x7C -> 0x00, PWR_CTRL=0x7D -> 0x04)
    uint8_t w_conf[2] = {0x7C, 0x00}, r2[2] = {0, 0};
    uint8_t w_ctrl[2] = {0x7D, 0x04};
    spi_xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, w_conf, r2, 2);
    LibXR::Thread::Sleep(5);
    spi_xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, w_ctrl, r2, 2);
    LibXR::Thread::Sleep(50);

    uint8_t acc_tx[8] = {0x80 | 0x12, 0, 0, 0, 0, 0, 0, 0}, acc_rx[8] = {0};
    spi_xfer(ACC_CS_GPIO_Port, ACC_CS_Pin, acc_tx, acc_rx, 8);
    const int16_t ax = static_cast<int16_t>((acc_rx[3] << 8) | acc_rx[2]);
    const int16_t ay = static_cast<int16_t>((acc_rx[5] << 8) | acc_rx[4]);
    const int16_t az = static_cast<int16_t>((acc_rx[7] << 8) | acc_rx[6]);

    uint8_t g_id_tx[2] = {0x80 | 0x00, 0x00}, g_id_rx[2] = {0, 0};
    bool gyro_ok = spi_xfer(GYRO_CS_GPIO_Port, GYRO_CS_Pin, g_id_tx, g_id_rx, 2);
    const uint8_t gyro_id = g_id_rx[1];
    uint8_t g_tx[7] = {0x80 | 0x02, 0, 0, 0, 0, 0, 0}, g_rx[7] = {0};
    spi_xfer(GYRO_CS_GPIO_Port, GYRO_CS_Pin, g_tx, g_rx, 7);
    const int16_t gx = static_cast<int16_t>((g_rx[2] << 8) | g_rx[1]);
    const int16_t gy = static_cast<int16_t>((g_rx[4] << 8) | g_rx[3]);
    const int16_t gz = static_cast<int16_t>((g_rx[6] << 8) | g_rx[5]);
    g_chassis_balance.ReleaseSpi2(true);

    STDIO::Printf<"BMI088 ACC : %s ID=0x%02X(预期0x1E) raw=(%d, %d, %d)\r\n">(
        (acc_ok && acc_id == 0x1E) ? "OK" : "FAIL", acc_id, ax, ay, az);
    STDIO::Printf<"BMI088 GYRO: %s ID=0x%02X(预期0x0F) raw=(%d, %d, %d)\r\n">(
        (gyro_ok && gyro_id == 0x0F) ? "OK" : "FAIL", gyro_id, gx, gy, gz);
  } else {
    STDIO::Printf<"BMI088 : SPI2 忙，跳过读取\r\n">();
  }

  // 3) ADC1 电压采样
  const int mv4 = static_cast<int>(ctx->adc_ch4->Read() * 1000.0f);
  const int mv19 = static_cast<int>(ctx->adc_ch19->Read() * 1000.0f);
  STDIO::Printf<"ADC1: CH4=%dmV CH19=%dmV\r\n">(mv4, mv19);

  // 4) GPIO 状态
  STDIO::Printf<"GPIO: KEY(PA15)=%d PWR_5V=%d PWR_24V_1=%d PWR_24V_2=%d\r\n">(
      static_cast<int>(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15)),
      static_cast<int>(HAL_GPIO_ReadPin(POWER_5V_GPIO_Port, POWER_5V_Pin)),
      static_cast<int>(HAL_GPIO_ReadPin(POWER_24V_1_GPIO_Port, POWER_24V_1_Pin)),
      static_cast<int>(HAL_GPIO_ReadPin(POWER_24V_2_GPIO_Port, POWER_24V_2_Pin)));

  // 5) FDCAN 状态（只读）
  FDCAN_HandleTypeDef* const hs[kCanBuses] = {&hfdcan1, &hfdcan2, &hfdcan3};
  for (std::size_t b = 0; b < kCanBuses; ++b) {
    FDCAN_ProtocolStatusTypeDef ps{};
    FDCAN_ErrorCountersTypeDef ec{};
    HAL_FDCAN_GetProtocolStatus(hs[b], &ps);
    HAL_FDCAN_GetErrorCounters(hs[b], &ec);
    STDIO::Printf<"FDCAN%u: TEC=%lu REC=%lu LEC=%lu TxFree=%lu\r\n">(
        static_cast<unsigned>(b + 1), static_cast<unsigned long>(ec.TxErrorCnt),
        static_cast<unsigned long>(ec.RxErrorCnt), static_cast<unsigned long>(ps.LastErrorCode),
        static_cast<unsigned long>(HAL_FDCAN_GetTxFifoFreeLevel(hs[b])));
  }
  return 0;
}

// ht <id 1..15> [ping | test]：高擎电机（如 4438）经典 CAN TINT16 扩展帧测试。
// ping：发 {0x00, 0x0E} 到 0x18000|id 查询状态；test：温和往返 ±9°（vel=0.4 rps, tqe=2.5 Nm）后停止。
int HtCommand(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    STDIO::Printf<"用法: ht <id 1..15> <ping|test>\r\n">();
    return 1;
  }
  const int id = std::atoi(argv[1]);
  const std::string_view sub(argv[2]);
  if (id < 1 || id > 15 || (sub != "ping" && sub != "test")) {
    STDIO::Printf<"参数错误，用法: ht <id 1..15> <ping|test>\r\n">();
    return 1;
  }

  const uint32_t tx_id = 0x18000u | static_cast<uint32_t>(id);
  const uint8_t query_frame[2] = {0x00, 0x0E};
  const uint8_t stop_frame[2] = {0x01, 0x0E};

  auto find_bus_and_read = [&](int& bus_out, int& fault_out, int& pos_x1e4, int& vel_x4k, int& tqe_x100) {
    for (std::size_t b = 0; b < kCanBuses; ++b) {
      for (std::size_t i = 0; i < g_can_monitor.Used(b); ++i) {
        drivers::CanFrameRecord r;
        if (!g_can_monitor.Snapshot(b, i, r) || !r.extended || r.data[0] != 0x0E) continue;
        const uint32_t uid = static_cast<uint32_t>(id);
        if ((r.id & 0xFFu) != uid && ((r.id >> 8) & 0xFFu) != uid) continue;
        bus_out = static_cast<int>(b);
        fault_out = r.data[1];
        pos_x1e4 = static_cast<int16_t>(r.data[2] | (r.data[3] << 8));
        vel_x4k = static_cast<int16_t>(r.data[4] | (r.data[5] << 8));
        tqe_x100 = static_cast<int16_t>(r.data[6] | (r.data[7] << 8));
        return true;
      }
    }
    return false;
  };

  g_can_monitor.Reset();
  for (std::size_t b = 0; b < kCanBuses; ++b) {
    SendExt(ctx->can[b], tx_id, query_frame, 2);
  }
  int bus = -1, fault = 0, pos_r = 0, vel_r = 0, tqe_r = 0;
  bool got = false;
  for (int t = 0; t < 100 && !got; ++t) {
    LibXR::Thread::Sleep(2);
    got = find_bus_and_read(bus, fault, pos_r, vel_r, tqe_r);
  }
  if (!got) {
    STDIO::Printf<"高擎电机 %d 在 FDCAN1/2/3 上 200ms 内无应答\r\n">(id);
    return 1;
  }
  STDIO::Printf<"高擎电机 %d 在线 (FDCAN%d): fault=%d pos=%d(0.0001rev, %d mdeg) vel=%d(x0.25mrps) tqe=%d(0.01Nm)\r\n">(
      id, bus + 1, fault, pos_r, pos_r * 36, vel_r, tqe_r);
  if (sub == "ping") return 0;

  LibXR::CAN* const can = ctx->can[static_cast<std::size_t>(bus)];
  auto send_pvt = [&](int16_t pos_1e4, int16_t vel_4k, int16_t tqe_100) {
    uint8_t d[8] = {
        0x1F, 0x0E,
        static_cast<uint8_t>(static_cast<uint16_t>(pos_1e4) & 0xFF),
        static_cast<uint8_t>(static_cast<uint16_t>(pos_1e4) >> 8),
        static_cast<uint8_t>(static_cast<uint16_t>(vel_4k) & 0xFF),
        static_cast<uint8_t>(static_cast<uint16_t>(vel_4k) >> 8),
        static_cast<uint8_t>(static_cast<uint16_t>(tqe_100) & 0xFF),
        static_cast<uint8_t>(static_cast<uint16_t>(tqe_100) >> 8),
    };
    SendExt(can, tx_id, d, 8);
  };

  // 温和往返：0.0 -> -9° (-250) -> +9° (+250) -> 0.0，限速 0.4 rev/s (1600)、限力矩 2.5 Nm (250)
  const int16_t targets[4] = {0, -250, 250, 0};
  const char* labels[4] = {"LEVEL(0d)", "UP(-9d)", "DN(+9d)", "LEVEL(0d)"};
  for (int s = 0; s < 4; ++s) {
    g_can_monitor.Reset();
    send_pvt(targets[s], 1600, 250);
    for (int t = 0; t < 12; ++t) {
      LibXR::Thread::Sleep(100);
      if (t == 11) {
        g_can_monitor.Reset();
        SendExt(can, tx_id, query_frame, 2);
        LibXR::Thread::Sleep(10);
      }
    }
    int fb_bus = bus;
    if (find_bus_and_read(fb_bus, fault, pos_r, vel_r, tqe_r)) {
      STDIO::Printf<"  %s: tgt=%d pos=%d (%d mdeg) tqe=%d cNm fault=%d\r\n">(
          labels[s], static_cast<int>(targets[s]), pos_r, pos_r * 36, tqe_r, fault);
      if (fault != 0) {
        STDIO::Printf<"中止: fault=%d\r\n">(fault);
        break;
      }
    } else {
      STDIO::Printf<"  %s: 无反馈\r\n">(labels[s]);
    }
  }
  SendExt(can, tx_id, stop_frame, 2);
  STDIO::Printf<"已停止高擎电机 %d\r\n">(id);
  return 0;
}

struct Ds5Context {
  STM32UART* uart = nullptr;
  STM32UART* uart_alt = nullptr;
  STM32UART* all_uarts[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
  const char* all_names[5] = {"uart7", "usart10", "usart1", "usart2", "usart3"};
  const char* active_name = "uart7";
  ds5_remote::Receiver rx{};
  ds5_remote::Receiver rx_alt{};
  std::uint32_t rx_bytes = 0;
  std::uint32_t tx_frames = 0;
  std::uint32_t tx_tlm_frames = 0;
  std::uint32_t tx_ack_frames = 0;
  std::uint32_t last_fb_ms = 0;
  std::uint32_t last_tlm_ms = 10;
  std::uint8_t fb_seq = 0;
  std::uint8_t tlm_seq = 0;
  bool has_pending_ack = false;
  std::array<std::uint8_t, sizeof(ds5_ack_frame_t)> pending_ack{};
  bool has_stop_ack = false;
  std::array<std::uint8_t, sizeof(ds5_ack_frame_t)> stop_ack{};
  bool led_override = false;
  std::uint8_t ov_r = 0;
  std::uint8_t ov_g = 180;
  std::uint8_t ov_b = 255;
  std::uint8_t ov_rw = 0;
  std::uint8_t ov_rs = 0;
  LibXR::ReadPort* usb_rx = nullptr;
  LibXR::WritePort* usb_tx = nullptr;
  LibXR::WritePort* cli_rx_in = nullptr;
  LibXR::ReadPort* cli_tx_out = nullptr;
  std::uint8_t cli_seq = 0;
  std::uint8_t cli_tx_buf[DS5_CLI_RX_CHUNK_BYTES]{};
  std::uint8_t cli_tx_len = 0;
};

void Ds5PollTask(Ds5Context* ctx) {
  if (!ctx || !ctx->uart) return;
  const std::uint32_t now = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());

  auto drain = [&](STM32UART* u, ds5_remote::Receiver& rcv, bool count_bytes) {
    if (!u) return;
    // Bound the batch so a continuous stream cannot postpone a validated stop.
    std::size_t avail = u->read_port_->Size();
    while (avail != 0) {
      std::uint8_t buf[64];
      const std::size_t n = avail < sizeof(buf) ? avail : sizeof(buf);
      static ReadOperation op_read_noblock;
      if (u->Read({buf, n}, op_read_noblock, false) != ErrorCode::OK) break;
      if (count_bytes) ctx->rx_bytes += static_cast<std::uint32_t>(n);
      rcv.FeedBytes(buf, n, now);
      avail -= n;
    }
  };

  drain(ctx->uart, ctx->rx, true);
  if (ctx->uart_alt && ctx->rx.ValidFrames() == 0) {
    drain(ctx->uart_alt, ctx->rx_alt, false);
    if (ctx->rx_alt.ValidFrames() > 0) {
      ctx->uart = ctx->uart_alt;
      ctx->uart_alt = nullptr;
      taskENTER_CRITICAL();
      ctx->rx = ctx->rx_alt;
      taskEXIT_CRITICAL();
      ctx->active_name = "usart10";
    }
  }

  // 急停先于 CLI、异步启动和普通 ACK。串口忙时只重试 ACK，不重复执行停机。
  ds5_app_cmd_frame_t stop{};
  if (ctx->rx.PopEmergencyStop(stop)) {
    ctx->has_stop_ack = g_chassis_balance.HandleAppCommand(stop, now, ctx->stop_ack);
  }

  // 0.5) CLI 输入仅接受 USB CDC；Terminal/STDIO 输出同时镜像到 USB CDC 与 Pico 2 W (0x85)
  if (ctx->cli_rx_in != nullptr) {
    static ReadOperation op_cli_read;
    static WriteOperation op_cli_write;
    if (ctx->usb_rx != nullptr) {
      while (ctx->usb_rx->Size() > 0) {
        std::uint8_t ch[32];
        const std::size_t n = ctx->usb_rx->Size() < sizeof(ch) ? ctx->usb_rx->Size() : sizeof(ch);
        if ((*ctx->usb_rx)({ch, n}, op_cli_read, false) != ErrorCode::OK) break;
        (*ctx->cli_rx_in)({ch, n}, op_cli_write, false);
      }
    }
  }
  if (ctx->cli_tx_out != nullptr && ctx->cli_tx_len == 0) {
    const std::size_t avail = ctx->cli_tx_out->Size();
    if (avail > 0) {
      static ReadOperation op_cli_tx_read;
      static WriteOperation op_usb_tx_write;
      const std::size_t n = avail < sizeof(ctx->cli_tx_buf) ? avail : sizeof(ctx->cli_tx_buf);
      if ((*ctx->cli_tx_out)({ctx->cli_tx_buf, n}, op_cli_tx_read, false) == ErrorCode::OK) {
        ctx->cli_tx_len = static_cast<std::uint8_t>(n);
        if (ctx->usb_tx != nullptr && ctx->usb_tx->Writable()) {
          (*ctx->usb_tx)({ctx->cli_tx_buf, n}, op_usb_tx_write, false);
        }
      }
    }
  }

  // 1) 汇总异步校准完成 ACK 或执行下一条上行 0x02 App 指令（全程非阻塞）
  if (!ctx->has_stop_ack && !ctx->has_pending_ack) {
    if (g_chassis_balance.PollAsyncAck(now, ctx->pending_ack)) {
      ctx->has_pending_ack = true;
    } else {
      ds5_app_cmd_frame_t app_cmd{};
      if (ctx->rx.PopAppCommand(app_cmd)) {
        if (app_cmd.cmd_id == DS5_ACT_READ_HIP_DIAG) {
          if (ctx->cli_tx_len == 0) {
            ctx->cli_tx_len = g_chassis_balance.ReadHipDiagnostic(
                app_cmd, now, ctx->pending_ack, ctx->cli_tx_buf);
          } else {
            ctx->pending_ack = ds5_remote::Receiver::EncodeAck(
                app_cmd.seq, app_cmd.cmd_id, DS5_ACK_ERR_UNSUPPORTED);
          }
          ctx->has_pending_ack = true;
        } else if (g_chassis_balance.HandleAppCommand(app_cmd, now, ctx->pending_ack)) {
          ctx->has_pending_ack = true;
        }
      }
    }
  }

  // 2) 单拍最多发送一帧，严格保证不超过 LibXR 256B .axi_ram UART DMA 发送缓冲
  static WriteOperation op_write_noblock;
  if (ctx->has_stop_ack || ctx->has_pending_ack) {
    auto& ack = ctx->has_stop_ack ? ctx->stop_ack : ctx->pending_ack;
    if (ctx->uart->Write({ack.data(), ack.size()}, op_write_noblock, false) == ErrorCode::OK) {
      if (ctx->has_stop_ack) ctx->has_stop_ack = false;
      else ctx->has_pending_ack = false;
      ++ctx->tx_ack_frames;
    }
    return;
  }

  const ds5_remote::RemoteState st = ctx->rx.Snapshot(now);

  if ((now - ctx->last_fb_ms) >= 20u) {
    ctx->last_fb_ms = now;
    mc02_rl::Ds5FeedbackHint hint = g_chassis_balance.GetDs5FeedbackHint(st);
    if (ctx->led_override) {
      hint.r = ctx->ov_r;
      hint.g = ctx->ov_g;
      hint.b = ctx->ov_b;
      hint.rumble_weak = ctx->ov_rw;
      hint.rumble_strong = ctx->ov_rs;
    }
    const auto fb = ds5_remote::Receiver::EncodeFeedback(
        ctx->fb_seq++, hint.r, hint.g, hint.b, hint.rumble_weak, hint.rumble_strong,
        hint.fault_code);
    if (ctx->uart->Write({fb.data(), fb.size()}, op_write_noblock, false) == ErrorCode::OK) {
      ++ctx->tx_frames;
    }
    return;
  }

  if ((now - ctx->last_tlm_ms) >= 20u && (now - ctx->last_fb_ms) >= 8u) {
    ctx->last_tlm_ms = now;
    const auto tlm = g_chassis_balance.BuildTelemetryFrame(ctx->tlm_seq++, st, now);
    if (ctx->uart->Write({tlm.data(), tlm.size()}, op_write_noblock, false) == ErrorCode::OK) {
      ++ctx->tx_tlm_frames;
    }
    return;
  }

  if (ctx->cli_tx_len > 0) {
    const auto cli_pkt =
        ds5_remote::Receiver::EncodeCliRx(ctx->cli_seq++, ctx->cli_tx_buf, ctx->cli_tx_len);
    if (ctx->uart->Write({cli_pkt.data(), cli_pkt.size()}, op_write_noblock, false) ==
        ErrorCode::OK) {
      ctx->cli_tx_len = 0;
    }
  }
}

void PrintDs5Snapshot(const Ds5Context& ctx, std::uint32_t now) {
  const ds5_remote::RemoteState s = ctx.rx.Snapshot(now);
  STDIO::Printf<"ds5[%s]: rx_bytes=%lu valid=%lu app_cmd=%lu crc_err=%lu tx_fb=%lu tx_tlm=%lu tx_ack=%lu | online=%d bt=%d en=%d\r\n">(
      ctx.active_name,
      static_cast<unsigned long>(ctx.rx_bytes),
      static_cast<unsigned long>(ctx.rx.ValidFrames()),
      static_cast<unsigned long>(ctx.rx.ValidAppCommands()),
      static_cast<unsigned long>(ctx.rx.CrcErrors()),
      static_cast<unsigned long>(ctx.tx_frames),
      static_cast<unsigned long>(ctx.tx_tlm_frames),
      static_cast<unsigned long>(ctx.tx_ack_frames),
      s.online ? 1 : 0, s.bt_connected ? 1 : 0, s.enabled ? 1 : 0);
  STDIO::Printf<"  L=(%.2f, %.2f) R=(%.2f, %.2f) L2=%.2f R2=%.2f btn=0x%04x bat=%u\r\n">(
      static_cast<double>(s.lx), static_cast<double>(s.ly),
      static_cast<double>(s.rx), static_cast<double>(s.ry),
      static_cast<double>(s.l2), static_cast<double>(s.r2),
      static_cast<unsigned>(s.buttons), static_cast<unsigned>(s.battery));
}

int Ds5Command(Ds5Context* ctx, int argc, char** argv) {
  if (!ctx) return -1;
  const std::uint32_t now = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());

  if (argc >= 2 && std::string_view(argv[1]) == "probe") {
    for (int i = 0; i < 5; ++i) {
      const std::size_t sz = ctx->all_uarts[i] ? ctx->all_uarts[i]->read_port_->Size() : 0;
      STDIO::Printf<"  %s: rx_queued=%lu\r\n">(ctx->all_names[i], static_cast<unsigned long>(sz));
    }
    return 0;
  }

  if (argc >= 2 && std::string_view(argv[1]) == "watch") {
    int sec = (argc >= 3) ? std::atoi(argv[2]) : 5;
    if (sec < 1) sec = 1;
    if (sec > 30) sec = 30;
    const std::uint32_t t0 = now;
    while ((static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds()) - t0) <
           static_cast<std::uint32_t>(sec * 1000)) {
      PrintDs5Snapshot(*ctx, static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds()));
      Thread::Sleep(100);
    }
    return 0;
  }

  if (argc >= 5 && std::string_view(argv[1]) == "led") {
    ctx->led_override = true;
    ctx->ov_r = static_cast<std::uint8_t>(std::atoi(argv[2]));
    ctx->ov_g = static_cast<std::uint8_t>(std::atoi(argv[3]));
    ctx->ov_b = static_cast<std::uint8_t>(std::atoi(argv[4]));
    ctx->ov_rw = (argc >= 6) ? static_cast<std::uint8_t>(std::atoi(argv[5])) : 0;
    ctx->ov_rs = (argc >= 7) ? static_cast<std::uint8_t>(std::atoi(argv[6])) : 0;
    STDIO::Printf<"ds5 led override: rgb=(%u,%u,%u) rumble=(%u,%u)\r\n">(
        ctx->ov_r, ctx->ov_g, ctx->ov_b, ctx->ov_rw, ctx->ov_rs);
    return 0;
  }

  if (argc >= 2 && std::string_view(argv[1]) == "auto") {
    ctx->led_override = false;
    STDIO::Printf<"ds5 led auto mode\r\n">();
    return 0;
  }

  PrintDs5Snapshot(*ctx, now);
  return 0;
}

ds5_remote::RemoteState ReadDs5ForBalance(void* ctx, std::uint32_t now_ms) {
  const auto* ds5 = static_cast<const Ds5Context*>(ctx);
  if (ds5 == nullptr) {
    return ds5_remote::RemoteState{};
  }
  taskENTER_CRITICAL();
  const ds5_remote::RemoteState st = ds5->rx.Snapshot(now_ms);
  taskEXIT_CRITICAL();
  return st;
}
}  // namespace
/* User Code End 1 */
// NOLINTBEGIN
// clang-format off
/* External HAL Declarations */
extern ADC_HandleTypeDef hadc1;
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;
extern PCD_HandleTypeDef hpcd_USB_OTG_HS;
extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;
extern SPI_HandleTypeDef hspi6;
extern TIM_HandleTypeDef htim12;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim23;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart10;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart7;

/* DMA Resources */
static uint16_t adc1_buf[32] __attribute__((section(".axi_ram")));
static uint8_t spi1_tx_buf[32] __attribute__((section(".axi_ram")));
static uint8_t spi2_tx_buf[32] __attribute__((section(".axi_ram")));
static uint8_t spi2_rx_buf[32] __attribute__((section(".axi_ram")));
static uint8_t spi6_tx_buf[32] __attribute__((section(".ram_d3")));
static uint8_t uart7_tx_buf[256] __attribute__((section(".axi_ram")));
static uint8_t uart7_rx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usart1_tx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usart1_rx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usart10_tx_buf[256] __attribute__((section(".axi_ram")));
static uint8_t usart10_rx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usart2_tx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usart2_rx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usart3_tx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usart3_rx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usb_otg_hs_ep0_in_buf[8] __attribute__((section(".axi_ram")));
static uint8_t usb_otg_hs_ep0_out_buf[8] __attribute__((section(".axi_ram")));
static uint8_t usb_otg_hs_ep1_in_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usb_otg_hs_ep1_out_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usb_otg_hs_ep2_in_buf[16] __attribute__((section(".axi_ram")));

extern "C" void app_main(void) {
  // clang-format on
  // NOLINTEND
  /* User Code Begin 2 */
  
  /* User Code End 2 */
  // clang-format off
  // NOLINTBEGIN
  STM32TimerTimebase timebase(&htim23);
  PlatformInit(2, 8192);
  STM32PowerManager power_manager;

  /* GPIO Configuration */
  STM32GPIO PA15(GPIOA, GPIO_PIN_15);
  STM32GPIO LCD_BLK(LCD_BLK_GPIO_Port, LCD_BLK_Pin);
  STM32GPIO LCD_RES(LCD_RES_GPIO_Port, LCD_RES_Pin);
  STM32GPIO DCMI_REST(DCMI_REST_GPIO_Port, DCMI_REST_Pin);
  STM32GPIO ACC_CS(ACC_CS_GPIO_Port, ACC_CS_Pin);
  STM32GPIO POWER_24V_2(POWER_24V_2_GPIO_Port, POWER_24V_2_Pin);
  STM32GPIO POWER_24V_1(POWER_24V_1_GPIO_Port, POWER_24V_1_Pin);
  STM32GPIO POWER_5V(POWER_5V_GPIO_Port, POWER_5V_Pin);
  STM32GPIO GYRO_CS(GYRO_CS_GPIO_Port, GYRO_CS_Pin);
  STM32GPIO DCMI_PWDN(DCMI_PWDN_GPIO_Port, DCMI_PWDN_Pin);
  STM32GPIO LCD_DC(LCD_DC_GPIO_Port, LCD_DC_Pin);
  STM32GPIO ACC_INT(ACC_INT_GPIO_Port, ACC_INT_Pin, EXTI15_10_IRQn);
  STM32GPIO GYRO_INT(GYRO_INT_GPIO_Port, GYRO_INT_Pin, EXTI15_10_IRQn);
  STM32GPIO LCD_CS(LCD_CS_GPIO_Port, LCD_CS_Pin);

  STM32ADC adc1(&hadc1, adc1_buf, {ADC_CHANNEL_4, ADC_CHANNEL_19}, 3.3);
  auto adc1_adc_channel_4 = adc1.GetChannel(0);
  UNUSED(adc1_adc_channel_4);
  auto adc1_adc_channel_19 = adc1.GetChannel(1);
  UNUSED(adc1_adc_channel_19);

  STM32PWM pwm_tim1_ch1(&htim1, TIM_CHANNEL_1, false);
  STM32PWM pwm_tim1_ch3(&htim1, TIM_CHANNEL_3, false);

  STM32PWM pwm_tim12_ch2(&htim12, TIM_CHANNEL_2, false);

  STM32PWM pwm_tim2_ch1(&htim2, TIM_CHANNEL_1, false);
  STM32PWM pwm_tim2_ch3(&htim2, TIM_CHANNEL_3, false);

  STM32PWM pwm_tim3_ch4(&htim3, TIM_CHANNEL_4, false);

  STM32SPI spi1(&hspi1, {nullptr, 0}, spi1_tx_buf, 3);

  STM32SPI spi2(&hspi2, spi2_rx_buf, spi2_tx_buf, 3);

  STM32SPI spi6(&hspi6, {nullptr, 0}, spi6_tx_buf, 3);

  STM32UART uart7(&huart7,
              uart7_rx_buf, uart7_tx_buf, 5);

  STM32UART usart1(&huart1,
              usart1_rx_buf, usart1_tx_buf, 5);

  STM32UART usart10(&huart10,
              usart10_rx_buf, usart10_tx_buf, 5);

  STM32UART usart2(&huart2,
              usart2_rx_buf, usart2_tx_buf, 5);

  STM32UART usart3(&huart3,
              usart3_rx_buf, usart3_tx_buf, 5);

  STM32CANFD fdcan1(&hfdcan1, 16);

  STM32CANFD fdcan2(&hfdcan2, 16);

  STM32CANFD fdcan3(&hfdcan3, 16);

  static constexpr auto USB_OTG_HS_LANG_PACK = LibXR::USB::DescriptorStrings::MakeLanguagePack(LibXR::USB::DescriptorStrings::Language::EN_US, "MC02-Infantry", "MC02", "MC02-0001");
  LibXR::USB::CDCUart usb_otg_hs_cdc(LibXR::USB::Endpoint::EPNumber::EP1, LibXR::USB::Endpoint::EPNumber::EP1, LibXR::USB::Endpoint::EPNumber::EP2, 128, 128, 3);

  STM32USBDeviceOtgHS usb_hs(
      &hpcd_USB_OTG_HS,
      256,
      {usb_otg_hs_ep0_out_buf, usb_otg_hs_ep1_out_buf},
      {{usb_otg_hs_ep0_in_buf, 8}, {usb_otg_hs_ep1_in_buf, 128}, {usb_otg_hs_ep2_in_buf, 16}},
      USB::DeviceDescriptor::PacketSize0::SIZE_8,
      0x483, 0x5740, 0x100,
      {&USB_OTG_HS_LANG_PACK},
      {{&usb_otg_hs_cdc}},
      {reinterpret_cast<void *>(UID_BASE), 12}
  );
  usb_hs.Init(false);
  usb_hs.Start(false);

  /* Terminal Configuration */
  static LibXR::Pipe cli_rx_pipe(256);
  static LibXR::Pipe cli_tx_pipe(1024);
  STDIO::read_ = &cli_rx_pipe.GetReadPort();
  STDIO::write_ = &cli_tx_pipe.GetWritePort();

  RamFS ramfs("XRobot");
  Terminal<32, 64, 10, 5> terminal(ramfs);
  auto terminal_task = Timer::CreateTask(terminal.TaskFun, &terminal, 10);
  Timer::Add(terminal_task);
  Timer::Start(terminal_task);

  // clang-format on
  // NOLINTEND
  /* User Code Begin 3 */
  // 被动监视三路 FDCAN：只注册接收回调，不发送任何帧。回调在中断里，只做计数和拷贝。
  static LibXR::CAN::Callback can_rx_cb[kCanBuses] = {
      LibXR::CAN::Callback::Create(OnCanFrame, &g_can_ctx[0]),
      LibXR::CAN::Callback::Create(OnCanFrame, &g_can_ctx[1]),
      LibXR::CAN::Callback::Create(OnCanFrame, &g_can_ctx[2]),
  };
  LibXR::CAN* const buses[kCanBuses] = {&fdcan1, &fdcan2, &fdcan3};
  for (std::size_t i = 0; i < kCanBuses; ++i) {
    buses[i]->Register(can_rx_cb[i], LibXR::CAN::Type::STANDARD);
    buses[i]->Register(can_rx_cb[i], LibXR::CAN::Type::EXTENDED);
  }

  static int can_cmd_arg = 0;
  static auto can_cmd = LibXR::RamFS::CreateCommand<int*>("can", CanCommand, &can_cmd_arg);
  ramfs.Add(can_cmd);

  static Send0Context send0_ctx{{&fdcan1, &fdcan2, &fdcan3}};
  static auto send0_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("send0", RunCanCommand<Send0Command>, &send0_ctx);
  ramfs.Add(send0_cmd);

  static auto m3508_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("m3508", RunCanCommand<M3508Command>, &send0_ctx);
  ramfs.Add(m3508_cmd);

  static auto m2006_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("m2006", RunCanCommand<M2006Command>, &send0_ctx);
  ramfs.Add(m2006_cmd);

  static auto loader_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("loader", RunCanCommand<LoaderCommand>, &send0_ctx);
  ramfs.Add(loader_cmd);

  static auto fric_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("fric", RunCanCommand<FricCommand>, &send0_ctx);
  ramfs.Add(fric_cmd);
  static auto fricramp_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("fricramp", RunCanCommand<FricRampCommand>, &send0_ctx);
  ramfs.Add(fricramp_cmd);

  static auto dm_cmd = LibXR::RamFS::CreateCommand<Send0Context*>("dm", RunCanCommand<DmCommand>, &send0_ctx);
  ramfs.Add(dm_cmd);

  static auto mi_cmd = LibXR::RamFS::CreateCommand<Send0Context*>("mi", RunCanCommand<MiCommand>, &send0_ctx);
  ramfs.Add(mi_cmd);

  static auto chassistest_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("chassistest", RunCanCommand<ChassisTestCommand>, &send0_ctx);
  ramfs.Add(chassistest_cmd);

  static auto wheels_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("wheels", RunCanCommand<WheelsCommand>, &send0_ctx);
  ramfs.Add(wheels_cmd);

  static auto dmscan_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("dmscan", RunCanCommand<DmScanCommand>, &send0_ctx);
  ramfs.Add(dmscan_cmd);

  static SelfTestContext selftest_ctx{&adc1_adc_channel_4, &adc1_adc_channel_19};
  static auto selftest_cmd =
      LibXR::RamFS::CreateCommand<SelfTestContext*>("selftest", SelfTestCommand, &selftest_ctx);
  ramfs.Add(selftest_cmd);

  static auto ht_cmd = LibXR::RamFS::CreateCommand<Send0Context*>("ht", RunCanCommand<HtCommand>, &send0_ctx);
  ramfs.Add(ht_cmd);

  static Ds5Context ds5_ctx{&uart7, &usart10, {&uart7, &usart10, &usart1, &usart2, &usart3}};
  ds5_ctx.usb_rx = usb_otg_hs_cdc.read_port_;
  ds5_ctx.usb_tx = usb_otg_hs_cdc.write_port_;
  ds5_ctx.cli_rx_in = &cli_rx_pipe.GetWritePort();
  ds5_ctx.cli_tx_out = &cli_tx_pipe.GetReadPort();
  auto ds5_task = Timer::CreateTask(Ds5PollTask, &ds5_ctx, 2);
  Timer::Add(ds5_task);
  Timer::Start(ds5_task);
  static auto ds5_cmd = LibXR::RamFS::CreateCommand<Ds5Context*>("ds5", Ds5Command, &ds5_ctx);
  ramfs.Add(ds5_cmd);

  g_chassis_balance.Start(&fdcan1, &fdcan2, &fdcan3, &ReadDs5ForBalance, &ds5_ctx);
  static auto rl_cmd = LibXR::RamFS::CreateCommand<mc02_rl::ChassisBalanceApp*>(
      "rl", mc02_rl::ChassisBalanceApp::CliCommand, &g_chassis_balance);
  ramfs.Add(rl_cmd);

  while(true) {
    Thread::Sleep(UINT32_MAX);
  }
  /* User Code End 3 */
}
