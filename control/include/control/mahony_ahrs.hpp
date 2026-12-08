#pragma once

// 六轴 Mahony 非线性互补滤波姿态解算（SO(3)）。纯算法，无硬件依赖，可在主机上单测。
//
// 坐标系约定（与 MC02-Infantry-RL MuJoCo 训练环境完全一致）：
//   机体系：+X 向前，+Y 向左，+Z 向上（右手系）
//   四元数 q = (w, x, y, z) 表示机体系到世界系旋转 R_world_from_body：v_world = R(q) * v_body
//   水平直立时 UpInBody() = R(q)^T * [0, 0, 1]^T = [0, 0, +1]。

#include <array>

namespace control {

using Vec3 = std::array<float, 3>;

struct Quaternion {
  float w = 1.0f;
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

struct EulerRpy {
  float roll = 0.0f;   // 绕 +X (rad)
  float pitch = 0.0f;  // 绕 +Y (rad)
  float yaw = 0.0f;    // 绕 +Z (rad)
};

struct MahonyConfig {
  float kp = 1.5f;             // 加速度重力修正比例增益 (rad/s)
  float ki = 0.02f;            // 陀螺零偏积分增益
  float max_integral = 0.10f;  // 积分限幅 (rad/s)
  // 加速度模长门限 (m/s²)：过坎/落地冲击时自动跳过失真的加速度修正，仅靠陀螺递推
  float acc_norm_min = 6.0f;
  float acc_norm_max = 14.0f;
};

class MahonyAhrs {
 public:
  explicit MahonyAhrs(const MahonyConfig& cfg = {}) : cfg_(cfg) {}

  void Reset(const Quaternion& q = {1.0f, 0.0f, 0.0f, 0.0f});

  // 由静止加速度计读数直接初始化横滚/俯仰四元数（偏航角置 0），消除上电收敛延迟。
  // 输入模长过小或非有限值时返回 false 并保持当前状态。
  bool InitFromAccel(const Vec3& accel_mps2);

  // 递推一步姿态。gyro_rad_s 单位 rad/s，accel_mps2 单位 m/s²，dt 单位 s。
  void Update(const Vec3& gyro_rad_s, const Vec3& accel_mps2, float dt);

  const Quaternion& Attitude() const { return q_; }
  const Vec3& IntegralBias() const { return integral_; }

  // 世界系 +Z 单位向量在机体系下的投影 [2(xz - wy), 2(yz + wx), 1 - 2(x^2 + y^2)]。
  // 水平直立为 [0, 0, +1]，低头(+pitch)时 x < 0，右倾(+roll)时 y > 0。
  Vec3 UpInBody() const;

  // ZYX 欧拉角（R = Rz(yaw) * Ry(pitch) * Rx(roll)）
  EulerRpy RollPitchYaw() const;

  // 倾角余弦 cos(tilt) = UpInBody()[2]，直立为 1，倾倒 90° 为 0
  float TiltCosine() const { return UpInBody()[2]; }

  const MahonyConfig& Config() const { return cfg_; }
  void SetConfig(const MahonyConfig& cfg) { cfg_ = cfg; }

 private:
  MahonyConfig cfg_{};
  Quaternion q_{};
  Vec3 integral_{0.0f, 0.0f, 0.0f};
};

}  // namespace control
