#include "control/mahony_ahrs.hpp"

#include <cmath>

namespace control {
namespace {

float Clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

bool Finite3(const Vec3& v) {
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

Quaternion NormalizeOrIdentity(const Quaternion& q) {
  if (!std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z)) {
    return Quaternion{};
  }
  const float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
  if (n2 < 1e-12f) {
    return Quaternion{};
  }
  const float inv = 1.0f / std::sqrt(n2);
  return Quaternion{q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

}  // namespace

void MahonyAhrs::Reset(const Quaternion& q) {
  q_ = NormalizeOrIdentity(q);
  integral_ = {0.0f, 0.0f, 0.0f};
}

bool MahonyAhrs::InitFromAccel(const Vec3& accel_mps2) {
  if (!Finite3(accel_mps2)) {
    return false;
  }
  const float n2 = accel_mps2[0] * accel_mps2[0] + accel_mps2[1] * accel_mps2[1] +
                   accel_mps2[2] * accel_mps2[2];
  if (n2 < 1e-6f) {
    return false;
  }
  const float inv = 1.0f / std::sqrt(n2);
  const float ux = accel_mps2[0] * inv;
  const float uy = accel_mps2[1] * inv;
  const float uz = accel_mps2[2] * inv;

  // 构造零偏航最短弧四元数 q，使 R(q)^T * [0, 0, 1]^T = [ux, uy, uz]^T
  if (uz <= -0.9999f) {
    q_ = Quaternion{0.0f, 1.0f, 0.0f, 0.0f};
  } else {
    const float s = std::sqrt(2.0f * (1.0f + uz));
    q_ = NormalizeOrIdentity(Quaternion{0.5f * s, uy / s, -ux / s, 0.0f});
  }
  integral_ = {0.0f, 0.0f, 0.0f};
  return true;
}

void MahonyAhrs::Update(const Vec3& gyro_rad_s, const Vec3& accel_mps2, float dt) {
  if (!std::isfinite(dt) || dt <= 0.0f || dt > 0.5f || !Finite3(gyro_rad_s)) {
    return;
  }

  float gx = gyro_rad_s[0];
  float gy = gyro_rad_s[1];
  float gz = gyro_rad_s[2];

  if (Finite3(accel_mps2)) {
    const float acc_norm = std::sqrt(accel_mps2[0] * accel_mps2[0] +
                                     accel_mps2[1] * accel_mps2[1] +
                                     accel_mps2[2] * accel_mps2[2]);
    if (acc_norm >= cfg_.acc_norm_min && acc_norm <= cfg_.acc_norm_max && acc_norm > 1e-4f) {
      const float inv_acc = 1.0f / acc_norm;
      const float ax = accel_mps2[0] * inv_acc;
      const float ay = accel_mps2[1] * inv_acc;
      const float az = accel_mps2[2] * inv_acc;

      const Vec3 up = UpInBody();
      // 误差向量 e = a_hat x up_est
      const float ex = ay * up[2] - az * up[1];
      const float ey = az * up[0] - ax * up[2];
      const float ez = ax * up[1] - ay * up[0];

      if (cfg_.ki > 0.0f && cfg_.max_integral > 0.0f) {
        const float lim = cfg_.max_integral;
        integral_[0] = Clamp(integral_[0] + cfg_.ki * ex * dt, -lim, lim);
        integral_[1] = Clamp(integral_[1] + cfg_.ki * ey * dt, -lim, lim);
        integral_[2] = Clamp(integral_[2] + cfg_.ki * ez * dt, -lim, lim);
      } else {
        integral_ = {0.0f, 0.0f, 0.0f};
      }

      gx += cfg_.kp * ex + integral_[0];
      gy += cfg_.kp * ey + integral_[1];
      gz += cfg_.kp * ez + integral_[2];
    }
  } else {
    gx += integral_[0];
    gy += integral_[1];
    gz += integral_[2];
  }

  const float half_dt = 0.5f * dt;
  const Quaternion prev = q_;
  Quaternion next{
      prev.w + (-prev.x * gx - prev.y * gy - prev.z * gz) * half_dt,
      prev.x + (prev.w * gx + prev.y * gz - prev.z * gy) * half_dt,
      prev.y + (prev.w * gy - prev.x * gz + prev.z * gx) * half_dt,
      prev.z + (prev.w * gz + prev.x * gy - prev.y * gx) * half_dt,
  };
  q_ = NormalizeOrIdentity(next);
}

Vec3 MahonyAhrs::UpInBody() const {
  const float w = q_.w;
  const float x = q_.x;
  const float y = q_.y;
  const float z = q_.z;
  return {
      2.0f * (x * z - w * y),
      2.0f * (y * z + w * x),
      1.0f - 2.0f * (x * x + y * y),
  };
}

EulerRpy MahonyAhrs::RollPitchYaw() const {
  const float w = q_.w;
  const float x = q_.x;
  const float y = q_.y;
  const float z = q_.z;

  const float sinr_cosp = 2.0f * (w * x + y * z);
  const float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
  const float roll = std::atan2(sinr_cosp, cosr_cosp);

  const float sinp = Clamp(2.0f * (w * y - z * x), -1.0f, 1.0f);
  const float pitch = std::asin(sinp);

  const float siny_cosp = 2.0f * (w * z + x * y);
  const float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
  const float yaw = std::atan2(siny_cosp, cosy_cosp);

  return EulerRpy{roll, pitch, yaw};
}

}  // namespace control
