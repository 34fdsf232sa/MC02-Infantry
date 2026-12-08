#pragma once

// Bosch BMI088 SPI 原始突发帧解码、物理量标定与正交机体系坐标映射。
// 纯函数，无硬件依赖，可在主机上单测。
//
// 关键硬件特性（见 BMI088 Datasheet 6.1.2）：
//   - 加速度计 SPI 读操作在寄存器地址字节之后固定插入 1 个 dummy byte，
//     因此从 ACC_X_LSB (0x12) 连续读取 3 轴需 8 字节传输，有效数据位于 rx[2..7]；
//   - 陀螺仪 SPI 读操作无 dummy byte，从 GYRO_RATE_X_LSB (0x02) 连续读取 3 轴需 7 字节传输，
//     有效数据位于 rx[1..6]。

#include <array>
#include <cstdint>

namespace drivers {

enum class Bmi088AccRange : std::uint8_t {
  k3G = 0x00,
  k6G = 0x01,
  k12G = 0x02,
  k24G = 0x03,
};

enum class Bmi088GyroRange : std::uint8_t {
  k2000Dps = 0x00,
  k1000Dps = 0x01,
  k500Dps = 0x02,
  k250Dps = 0x03,
  k125Dps = 0x04,
};

struct ImuRawVec3 {
  std::int16_t x = 0;
  std::int16_t y = 0;
  std::int16_t z = 0;
};

// 传感器轴 -> 机器人机体系（+X 前，+Y 左，+Z 上）的正交置换映射：
//   body[i] = sign[i] * sensor[axis[i]]
// 默认恒等映射：{0, 1, 2}, {+1, +1, +1}。
struct ImuAxisMap {
  std::array<std::uint8_t, 3> axis{0, 1, 2};
  std::array<float, 3> sign{1.0f, 1.0f, 1.0f};

  bool Valid() const;
  std::array<float, 3> Map(const std::array<float, 3>& sensor_xyz) const;
};

// 解码 8 字节 ACC SPI 接收缓冲区（rx[0]=addr回显, rx[1]=dummy, rx[2..7]=XYZ 小端）。
ImuRawVec3 DecodeBmi088AccSpiBurst(const std::array<std::uint8_t, 8>& rx);

// 解码 7 字节 GYRO SPI 接收缓冲区（rx[0]=addr回显, rx[1..6]=XYZ 小端）。
ImuRawVec3 DecodeBmi088GyroSpiBurst(const std::array<std::uint8_t, 7>& rx);

// 满量程对应的 LSB -> SI 单位比例因子
float Bmi088AccScaleMps2(Bmi088AccRange range);
float Bmi088GyroScaleRadPerSec(Bmi088GyroRange range);

// 原始计数转传感器系物理量（加速度 m/s²，角速度减去 raw_bias 后转 rad/s）
std::array<float, 3> ScaleBmi088Acc(const ImuRawVec3& raw, Bmi088AccRange range);
std::array<float, 3> ScaleBmi088Gyro(const ImuRawVec3& raw,
                                     const std::array<float, 3>& raw_bias,
                                     Bmi088GyroRange range);

}  // namespace drivers
