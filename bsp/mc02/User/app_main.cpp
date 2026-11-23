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

#include "drivers/can_monitor.hpp"
#include "drivers/mit_motor.hpp"

extern FDCAN_HandleTypeDef hfdcan1;

// 三路 FDCAN 的被动监视。只收不发：整个命令里没有任何发送路径。
namespace {
constexpr std::size_t kCanBuses = 3;
drivers::CanMonitor<kCanBuses, 16> g_can_monitor;

// 每条总线一个长期有效的上下文（回调里拿到的指针必须一直有效）
struct CanBusCtx {
  std::size_t bus;
};
CanBusCtx g_can_ctx[kCanBuses] = {{0}, {1}, {2}};

void OnCanFrame(bool /*in_isr*/, CanBusCtx* ctx, const LibXR::CAN::ClassicPack& p) {
  const bool ext = (p.type == LibXR::CAN::Type::EXTENDED);
  g_can_monitor.OnFrame(ctx->bus, p.id, ext, p.data, p.dlc <= 8 ? p.dlc : 8,
                        static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds()));
}

// DJI C620/C610 反馈帧（标准帧 0x201..0x208）：
//   [0:1] 转子角度 0..8191 | [2:3] 转速 rpm (int16) | [4:5] 转矩电流 (int16) | [6] 温度 °C
bool LooksLikeDjiFeedback(std::uint32_t id, bool ext) { return !ext && id >= 0x201 && id <= 0x208; }

int CanCommand(int* /*ctx*/, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc >= 2 && std::strcmp(argv[1], "clear") == 0) {
    g_can_monitor.Reset();
    STDIO::Printf<"CAN 统计已清零\r\n">();
    return 0;
  }
  if (argc >= 2 && std::strcmp(argv[1], "stat") != 0) {
    STDIO::Printf<"用法: can [stat|clear]   (只收不发)\r\n">();
    return 1;
  }

  const std::uint32_t now = static_cast<std::uint32_t>(LibXR::Timebase::GetMilliseconds());
  for (std::size_t bus = 0; bus < kCanBuses; ++bus) {
    STDIO::Printf<"FDCAN%u: 共 %u 帧, %u 个 ID, 溢出 %u\r\n">(
        static_cast<unsigned>(bus + 1), static_cast<unsigned>(g_can_monitor.Total(bus)),
        static_cast<unsigned>(g_can_monitor.Used(bus)),
        static_cast<unsigned>(g_can_monitor.Overflow(bus)));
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
      if (LooksLikeDjiFeedback(r.id, r.extended)) {
        const auto ang = static_cast<unsigned>((r.data[0] << 8) | r.data[1]);
        const auto rpm = static_cast<int16_t>((r.data[2] << 8) | r.data[3]);
        const auto cur = static_cast<int16_t>((r.data[4] << 8) | r.data[5]);
        STDIO::Printf<"        -> 电调ID %u: 角度 %u/8191 (%u.%u°)  转速 %d rpm  转矩电流 %d  温度 %u°C\r\n">(
            static_cast<unsigned>(r.id - 0x200), ang, ang * 360u / 8192u, (ang * 3600u / 8192u) % 10u,
            static_cast<int>(rpm), static_cast<int>(cur), static_cast<unsigned>(r.data[6]));
      }
    }
  }
  return 0;
}

struct Send0Context {
  LibXR::CAN* can[3];
};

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
  pack.id = 0x200;
  pack.type = LibXR::CAN::Type::STANDARD;
  pack.dlc = 8;
  for (auto& byte : pack.data) {
    byte = 0;
  }
  const int slot = (esc_id - 1) * 2;
  pack.data[slot] = static_cast<uint8_t>(static_cast<uint16_t>(cur) >> 8);
  pack.data[slot + 1] = static_cast<uint8_t>(static_cast<uint16_t>(cur) & 0xFF);
  return can->AddMessage(pack) == LibXR::ErrorCode::OK;
}

// 按电调 ID 在 FDCAN1 上以 1kHz 重复发送 0x200 电流帧，结束后回零并连发 20 帧零电流，
// 期间读取 0x200+ID 的反馈统计转速。m3508 与 m2006 各自有独立命令和固定参数。
int DjiRun(Send0Context* ctx, int cur, int ms, int esc_id) {
  using LibXR::STDIO;
  int16_t rpm_max = 0;
  int16_t rpm_last = 0;
  for (int t = 0; t < ms; ++t) {
    SendDji200(ctx->can[0], static_cast<int16_t>(cur), esc_id);
    LibXR::Thread::Sleep(1);
    if (t % 20 == 0) {
      for (std::size_t i = 0; i < g_can_monitor.Used(0); ++i) {
        drivers::CanFrameRecord r;
        if (g_can_monitor.Snapshot(0, i, r) && !r.extended &&
            r.id == static_cast<uint32_t>(0x200 + esc_id)) {
          rpm_last = static_cast<int16_t>((r.data[2] << 8) | r.data[3]);
          if (rpm_last > rpm_max) rpm_max = rpm_last;
          if (-rpm_last > rpm_max) rpm_max = static_cast<int16_t>(-rpm_last);
        }
      }
    }
  }
  for (int t = 0; t < 20; ++t) {
    SendDji200(ctx->can[0], 0, esc_id);
    LibXR::Thread::Sleep(1);
  }
  STDIO::Printf<"完成: 电调ID %d 电流 %d 持续 %d ms, 期间最大|转速| %d rpm, 末次 %d rpm, 已回零\r\n">(
      esc_id, cur, ms, static_cast<int>(rpm_max), static_cast<int>(rpm_last));
  return 0;
}

// m3508 <电流> <毫秒> [电调ID]：M3508 配 C620 或大疆协议兼容电调（如 P630），
// 电调 ID 缺省为 2，限幅 |电流|<=1000、时间<=2000ms。
int M3508Command(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 3) {
    STDIO::Printf<"用法: m3508 <电流 -1000..1000> <时间ms 1..2000> [电调ID 1..4, 缺省2]\r\n">();
    return 1;
  }
  int cur = std::atoi(argv[1]);
  int ms = std::atoi(argv[2]);
  int esc_id = argc >= 4 ? std::atoi(argv[3]) : 2;
  if (cur < -1000 || cur > 1000 || ms < 1 || ms > 2000 || esc_id < 1 || esc_id > 4) {
    STDIO::Printf<"参数越界\r\n">();
    return 1;
  }
  return DjiRun(ctx, cur, ms, esc_id);
}

// m2006 <电调ID 1..4> <电流> <毫秒>：C610 + M2006，电调 ID 必须显式给出，
// 限幅 |电流|<=600、时间<=2000ms。
int M2006Command(Send0Context* ctx, int argc, char** argv) {
  using LibXR::STDIO;
  if (argc < 4) {
    STDIO::Printf<"用法: m2006 <电调ID 1..4> <电流 -600..600> <时间ms 1..2000>\r\n">();
    return 1;
  }
  int esc_id = std::atoi(argv[1]);
  int cur = std::atoi(argv[2]);
  int ms = std::atoi(argv[3]);
  if (esc_id < 1 || esc_id > 4 || cur < -600 || cur > 600 || ms < 1 || ms > 2000) {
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
  g_can_monitor.Reset();
  const drivers::MitCommand zero;  // 位置 0、速度 0、kp 0、kd 0、力矩 0
  SendStd(ctx->can[0], static_cast<uint32_t>(id), drivers::EncodeCommand(zero, kRangeA));
  for (int t = 0; t < 100; ++t) {
    LibXR::Thread::Sleep(2);
    for (std::size_t i = 0; i < g_can_monitor.Used(0); ++i) {
      drivers::CanFrameRecord r;
      if (!g_can_monitor.Snapshot(0, i, r) || r.extended || r.id != 0x006 ||
          (r.data[0] & 0x0F) != id) {
        continue;
      }
      drivers::CanPayload d;
      for (int k = 0; k < 8; ++k) d[k] = r.data[k];
      drivers::MitFeedback a, b;
      drivers::DecodeFeedback(d, kRangeA, a);
      drivers::DecodeFeedback(d, kRangeB, b);
      STDIO::Printf<"电机%d 原始 %02X %02X %02X %02X %02X %02X %02X %02X\r\n">(
          id, d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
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
  LibXR::CAN* can = ctx->can[0];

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
    for (std::size_t i = 0; i < g_can_monitor.Used(0); ++i) {
      drivers::CanFrameRecord r;
      if (!g_can_monitor.Snapshot(0, i, r) || r.extended || r.id != 0x006) continue;
      if ((r.data[0] & 0x0F) != mo.id || r.count == mo.last_count) continue;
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
static uint8_t uart7_tx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t uart7_rx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usart1_tx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usart1_rx_buf[128] __attribute__((section(".axi_ram")));
static uint8_t usart10_tx_buf[128] __attribute__((section(".axi_ram")));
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
  PlatformInit(2, 4096);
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

  STM32CANFD fdcan1(&hfdcan1, 5);

  STM32CANFD fdcan2(&hfdcan2, 5);

  STM32CANFD fdcan3(&hfdcan3, 5);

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
  STDIO::read_ = usb_otg_hs_cdc.read_port_;
  STDIO::write_ = usb_otg_hs_cdc.write_port_;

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
      LibXR::RamFS::CreateCommand<Send0Context*>("send0", Send0Command, &send0_ctx);
  ramfs.Add(send0_cmd);

  static auto m3508_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("m3508", M3508Command, &send0_ctx);
  ramfs.Add(m3508_cmd);

  static auto m2006_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("m2006", M2006Command, &send0_ctx);
  ramfs.Add(m2006_cmd);

  static auto fric_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("fric", FricCommand, &send0_ctx);
  ramfs.Add(fric_cmd);
  static auto fricramp_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("fricramp", FricRampCommand, &send0_ctx);
  ramfs.Add(fricramp_cmd);

  static auto dm_cmd = LibXR::RamFS::CreateCommand<Send0Context*>("dm", DmCommand, &send0_ctx);
  ramfs.Add(dm_cmd);

  static auto mi_cmd = LibXR::RamFS::CreateCommand<Send0Context*>("mi", MiCommand, &send0_ctx);
  ramfs.Add(mi_cmd);

  static auto dmscan_cmd =
      LibXR::RamFS::CreateCommand<Send0Context*>("dmscan", DmScanCommand, &send0_ctx);
  ramfs.Add(dmscan_cmd);

  while(true) {
    Thread::Sleep(UINT32_MAX);
  }
  /* User Code End 3 */
}