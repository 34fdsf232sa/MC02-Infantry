#include "control/lqr_standup_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace control {
namespace {

constexpr double kFold[4] = {-1.0, 1.0, -1.0, 1.0};
constexpr double kSide[4] = {1.0, 1.0, -1.0, -1.0};
constexpr double kDiag[4] = {-1.0, 1.0, 1.0, -1.0};  // SIDE * FOLD

constexpr double kFullMass = 15.988963;
constexpr double kFullPendMass = 15.437763;
constexpr double kFullMg4 = 39.21;
constexpr double kFullCxOff = 0.0114;
constexpr double kFullCzOff = 0.0173;

constexpr double kHeadlessMass = 14.0695183231;
constexpr double kHeadlessPendMass = 13.5183183231;
constexpr double kHeadlessMg4 = kHeadlessMass * 9.81 / 4.0;
constexpr double kHeadlessCxOff = 0.014113;
constexpr double kHeadlessCzOff = 0.041200;

using FkTable = std::array<std::array<double, 7>, 5>;
using GainTable = std::array<std::array<double, 4>, 4>;

constexpr FkTable kFkFull = {{
    {0.53895, -1.73178, 0.16767, 0.15591, 0.01595, 0.23084, -0.16767},
    {0.03209, -0.02314, -0.0095, 0.00751, 0.00154, 0.00474, -0.00395},
    {0.36097, -0.26034, -0.10685, 0.08453, 0.01727, 0.05333, -0.04442},
    {0.0054, -0.03128, -0.00242, 0.00856, 0.00088, 0.00425, -0.00359},
    {0.29846, -0.22235, -0.09116, 0.07433, 0.01518, 0.04844, -0.04024},
}};

constexpr GainTable kGainsFull = {{
    {-1.0000000000000175, 2.146581549477962e-13, -9.235061108835953e-13, 1.2058698545663249e-12},
    {-3.9144279369646187, 1.9671557332601308, -4.9765553327177985, 4.077628808373214},
    {-18.65647912361821, -69.26941480571976, 125.6047501100845, -99.10722338316613},
    {-4.428763756500718, 2.9496665338210404, -17.249560224738875, 11.858518973014123},
}};

constexpr FkTable kFkHeadless = {{
    {0.53895, -1.73178, 0.16763, 0.15619, 0.01518, 0.23177, -0.16807},
    {0.03209, -0.02314, -0.0095, 0.00752, 0.00152, 0.00476, -0.00396},
    {0.36097, -0.26034, -0.10685, 0.0846, 0.01707, 0.05358, -0.04453},
    {0.00062, -0.03239, -0.00145, 0.00871, 0.00078, 0.0042, -0.00355},
    {0.26838, -0.21717, -0.08903, 0.073, 0.01471, 0.04799, -0.03977},
}};

constexpr GainTable kGainsHeadless = {{
    {-1.0000000000000673, 6.265428143834122e-13, -1.830960354783592e-12, 1.7040024273856703e-12},
    {-3.860372124391053, 1.8788657582683144, -4.855813659035821, 4.003603707298043},
    {-17.118179472710995, -63.959030107557304, 112.21486669779894, -87.81124387729577},
    {-3.6936472867120385, 0.8818281911614081, -13.786324314369978, 9.522503651804692},
}};

template <std::size_t N>
double PolyVal(const std::array<double, N>& c, double x) {
  double p = 0.0;
  for (std::size_t i = N; i > 0u; --i) {
    p = p * x + c[i - 1u];
  }
  return p;
}

template <std::size_t N>
double PolyDeriv(const std::array<double, N>& c, double x) {
  double p = 0.0;
  for (std::size_t i = N - 1u; i > 0u; --i) {
    p = p * x + static_cast<double>(i) * c[i];
  }
  return p;
}

inline double ClampD(double x, double lo, double hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

inline double SmoothStep(double u) {
  u = ClampD(u, 0.0, 1.0);
  return u * u * (3.0 - 2.0 * u);
}

inline bool AllFinite(const double* v, std::size_t n) {
  for (std::size_t i = 0u; i < n; ++i) {
    if (!std::isfinite(v[i])) return false;
  }
  return true;
}

}  // namespace

std::array<double, kLqrActionDim> ApplyMotorLimits(
    const std::array<double, kLqrActionDim>& tau,
    const std::array<double, kLqrNumHips>& dq,
    const std::array<double, kLqrNumWheels>& dw,
    double hip_soft_limit) {
  std::array<double, kLqrActionDim> out{};
  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    const double env = kHipPeakNm * std::max(0.0, 1.0 - std::fabs(dq[i]) / kHipSpeedLimitRadS);
    const double cap = std::min(hip_soft_limit, env);
    out[i] = ClampD(tau[i], -cap, cap);
  }
  for (std::size_t i = 0u; i < kLqrNumWheels; ++i) {
    const double cap =
        kWheelOutputCapNm * std::max(0.0, 1.0 - std::fabs(dw[i]) / kWheelNoLoadRadS);
    out[kLqrNumHips + i] = ClampD(tau[kLqrNumHips + i], -cap, cap);
  }
  return out;
}

std::array<double, kLqrActionDim> ComputeLqrActorTorque(
    const std::array<double, kLqrActionDim>& action,
    const std::array<double, kLqrNumHips>& q,
    const std::array<double, kLqrNumHips>& dq,
    const std::array<double, kLqrNumWheels>& dw,
    double dh,
    bool headless) {
  const auto& nom_a = headless ? kActorNomHipsHeadless : kActorNomHipsFull;
  const auto& ff_a = headless ? kChassisFfHeadless : kChassisFfFull;

  std::array<double, kLqrNumHips> target{};
  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    target[i] = nom_a[i] + 0.35 * ClampD(action[i], -1.0, 1.0);
  }
  for (std::size_t leg = 0u; leg < 2u; ++leg) {
    const std::size_t f = 2u * leg;
    const std::size_t r = 2u * leg + 1u;
    const double mid = 0.5 * (target[f] + target[r]);
    const double half = 0.5 * ClampD(target[f] - target[r], -1.20, 1.10);
    target[f] = mid + half;
    target[r] = mid - half;
  }

  const double dh_scale = ClampD(1.0 - 2.4 * dh, 0.70, 1.30);
  std::array<double, kLqrActionDim> tau{};
  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    const double bias = ff_a[i] * dh_scale;
    tau[i] = bias + 80.0 * (target[i] - q[i]) - 2.6 * dq[i];
  }
  for (std::size_t i = 0u; i < kLqrNumWheels; ++i) {
    tau[kLqrNumHips + i] = 4.2 * ClampD(action[kLqrNumHips + i], -1.0, 1.0);
  }
  return ApplyMotorLimits(tau, dq, dw, 26.0);
}

std::array<double, kLqrActionDim> BlendStandAndWalk(
    const std::array<double, kLqrActionDim>& stand_tau,
    const std::array<double, kLqrActionDim>& walk_tau,
    double since_switch_s,
    const std::array<double, kLqrNumHips>& dq,
    const std::array<double, kLqrNumWheels>& dw,
    double duration_s,
    double hip_soft_limit) {
  const double u = (duration_s > 0.0) ? (since_switch_s / duration_s) : 1.0;
  const double s = SmoothStep(u);
  std::array<double, kLqrActionDim> mixed{};
  for (std::size_t i = 0u; i < kLqrActionDim; ++i) {
    mixed[i] = (1.0 - s) * stand_tau[i] + s * walk_tau[i];
  }
  return ApplyMotorLimits(mixed, dq, dw, hip_soft_limit);
}

void WalkHistoryBuffer::Reset(bool headless) {
  headless_ = headless;
  count_ = 0u;
  obs_.fill(0.0f);
  last_action_.fill(0.0);
}

bool WalkHistoryBuffer::Push(const std::array<double, 3>& up_in_body,
                             const std::array<double, 3>& gyro_body,
                             const std::array<double, kLqrNumHips>& q,
                             const std::array<double, kLqrNumHips>& dq,
                             const std::array<double, kLqrNumWheels>& dw,
                             double gimbal_yaw,
                             double gimbal_pitch,
                             double gimbal_yaw_rate,
                             double cmd_vx,
                             double cmd_wz,
                             double cmd_dh) {
  const auto& actor_nom = headless_ ? kActorNomHipsHeadless : kActorNomHipsFull;
  const double yaw = headless_ ? 0.0 : gimbal_yaw;
  const double pit = headless_ ? 0.0 : gimbal_pitch;
  const double dyaw = headless_ ? 0.0 : gimbal_yaw_rate;

  std::array<double, kLqrFrameDim> frame{};
  frame[0] = gyro_body[0] * 0.25;
  frame[1] = gyro_body[1] * 0.25;
  frame[2] = gyro_body[2] * 0.25;
  frame[3] = up_in_body[0];
  frame[4] = up_in_body[1];
  frame[5] = up_in_body[2];
  frame[6] = cmd_vx;
  frame[7] = 0.5 * cmd_wz;
  frame[8] = 10.0 * cmd_dh;
  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    frame[9u + i] = q[i] - actor_nom[i];
    frame[13u + i] = dq[i] * 0.12;
  }
  frame[17] = dw[0] * 0.05;
  frame[18] = dw[1] * 0.05;
  frame[19] = std::sin(yaw);
  frame[20] = std::cos(yaw);
  frame[21] = 2.0 * pit;
  frame[22] = 0.2 * dyaw;
  for (std::size_t i = 0u; i < kLqrActionDim; ++i) {
    frame[23u + i] = last_action_[i];
  }

  std::array<float, kLqrFrameDim> frame_f32{};
  for (std::size_t i = 0u; i < kLqrFrameDim; ++i) {
    const double v = std::isfinite(frame[i]) ? ClampD(frame[i], -20.0, 20.0) : 0.0;
    frame_f32[i] = static_cast<float>(v);
  }

  std::memmove(obs_.data(), obs_.data() + kLqrFrameDim,
               (kLqrHistoryLen - 1u) * kLqrFrameDim * sizeof(float));
  std::memcpy(obs_.data() + (kLqrHistoryLen - 1u) * kLqrFrameDim, frame_f32.data(),
              kLqrFrameDim * sizeof(float));
  if (count_ < kLqrHistoryLen) {
    ++count_;
  }
  return count_ == kLqrHistoryLen;
}

void WalkHistoryBuffer::RecordApplied(const std::array<double, kLqrActionDim>& tau,
                                      const std::array<double, kLqrNumHips>& q,
                                      const std::array<double, kLqrNumHips>& dq) {
  const auto& actor_nom = headless_ ? kActorNomHipsHeadless : kActorNomHipsFull;
  const auto& ff = headless_ ? kChassisFfHeadless : kChassisFfFull;
  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    const double residual = (tau[i] - ff[i] + 2.6 * dq[i]) / 80.0 + (q[i] - actor_nom[i]);
    last_action_[i] = ClampD(residual / 0.35, -1.0, 1.0);
  }
  for (std::size_t i = 0u; i < kLqrNumWheels; ++i) {
    last_action_[kLqrNumHips + i] = ClampD(tau[kLqrNumHips + i] / 4.2, -1.0, 1.0);
  }
}

void WalkHistoryBuffer::SetLastAction(const std::array<double, kLqrActionDim>& action) {
  for (std::size_t i = 0u; i < kLqrActionDim; ++i) {
    last_action_[i] = std::isfinite(action[i]) ? ClampD(action[i], -1.0, 1.0) : 0.0;
  }
}

LQRStandupController::LQRStandupController(const LqrStandupParams& params) {
  Reset(params);
}

void LQRStandupController::Reset(const LqrStandupParams& params) {
  params_ = params;
  if (!(params_.ramp_s > 0.0)) {
    params_.ramp_s = 1.15;
  }
  params_.delay_s = ClampD(params_.delay_s, 0.0, 0.020);
  Reset();
}

void LQRStandupController::Reset() {
  started_ = false;
  unloaded_ = false;
  has_since_ = false;
  start_q_.fill(0.0);
  prev_q_.fill(0.0);
  prev_dq_.fill(0.0);
  prev_pitch_ = 0.0;
  prev_roll_ = 0.0;
  prev_gx_ = 0.0;
  prev_gy_ = 0.0;
  elapsed_ = 0.0;
  x_wheel_ = 0.0;
  stable_ = 0.0;
  since_ = 0.0;
  pending_count_ = 0u;
  for (auto& p : pending_) {
    p.fill(0.0);
  }
  pending_dt_.fill(0.0);
}

void LQRStandupController::OverrideLastPendingTorque(
    const std::array<double, kLqrActionDim>& applied_tau) {
  if (pending_count_ == 0u || !AllFinite(applied_tau.data(), kLqrActionDim)) {
    return;
  }
  pending_[pending_count_ - 1u] = applied_tau;
}

LqrStandupOutput LQRStandupController::Step(
    const std::array<double, 3>& up_in_body,
    const std::array<double, 3>& gyro_body,
    const std::array<double, kLqrNumHips>& q_hip,
    const std::array<double, kLqrNumHips>& dq_hip,
    const std::array<double, kLqrNumWheels>& dq_wheel,
    double dt) {
  LqrStandupOutput out{};
  if (!(dt > 0.0 && dt <= 0.020001) || !AllFinite(up_in_body.data(), 3u) ||
      !AllFinite(gyro_body.data(), 3u) || !AllFinite(q_hip.data(), 4u) ||
      !AllFinite(dq_hip.data(), 4u) || !AllFinite(dq_wheel.data(), 2u)) {
    return out;
  }

  const double up_norm = std::sqrt(up_in_body[0] * up_in_body[0] +
                                   up_in_body[1] * up_in_body[1] +
                                   up_in_body[2] * up_in_body[2]);
  if (up_norm < 0.5) {
    return out;
  }

  const double ux = up_in_body[0];
  const double uy = up_in_body[1];
  const double uz = up_in_body[2];
  const double gx = gyro_body[0];
  const double gy = gyro_body[1];
  const double gz = gyro_body[2];

  double pitch = std::atan2(-ux, std::hypot(uy, uz));
  double roll = std::atan2(uy, uz);
  std::array<double, kLqrNumHips> q = q_hip;

  // 互补姿态与关节位置滤波（首次调用初始化使零步长跳变精确为零）
  if (!started_) {
    prev_q_ = q;
    for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
      prev_dq_[i] = -dq_hip[i];
    }
    prev_pitch_ = pitch;
    prev_roll_ = roll;
    prev_gx_ = -gx;
    prev_gy_ = -gy;
  }

  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    q[i] = q[i] + 0.82 * (prev_q_[i] + 0.5 * dt * (prev_dq_[i] + dq_hip[i]) - q[i]);
  }
  pitch += 0.88 * (prev_pitch_ + 0.5 * dt * (prev_gy_ + gy) - pitch);
  roll += 0.88 * (prev_roll_ + 0.5 * dt * (prev_gx_ + gx) - roll);

  prev_q_ = q;
  prev_dq_ = dq_hip;
  prev_pitch_ = pitch;
  prev_roll_ = roll;
  prev_gx_ = gx;
  prev_gy_ = gy;

  const double imu_pitch = pitch;
  const double imu_gy = gy;

  if (!started_) {
    started_ = true;
    start_q_ = q;
    double init_fold = 0.0;
    for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
      init_fold += (q[i] - kXmlNomHips[i]) * kFold[i];
    }
    init_fold *= 0.25;
    unloaded_ = (init_fold > 0.78) && (std::fabs(pitch) > 0.09);
  }

  const double u = std::min(1.0, elapsed_ / params_.ramp_s);
  const double su = u * u * (3.0 - 2.0 * u);
  const double dsu = 6.0 * u * (1.0 - u) / params_.ramp_s;

  std::array<double, kLqrNumHips> ref{};
  std::array<double, kLqrNumHips> dref{};
  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    const double delta = kXmlNomHips[i] - start_q_[i];
    ref[i] = start_q_[i] + delta * su;
    dref[i] = delta * dsu;
  }

  // 模态坐标分解：a=共模摆角, f=折叠角, b=左右分腿, y=对角剪刀差
  double a = 0.0, f_raw = 0.0, b = 0.0, y = 0.0;
  double da = 0.0, df = 0.0, db = 0.0, dy = 0.0;
  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    const double qi = q[i] - kXmlNomHips[i];
    const double dqi = dq_hip[i];
    a += qi;
    f_raw += qi * kFold[i];
    b += qi * kSide[i];
    y += qi * kDiag[i];
    da += dqi;
    df += dqi * kFold[i];
    db += dqi * kSide[i];
    dy += dqi * kDiag[i];
  }
  a *= 0.25;
  double f = ClampD(f_raw * 0.25, -0.08, 0.9);
  b *= 0.25;
  y *= 0.25;
  da *= 0.25;
  df *= 0.25;
  db *= 0.25;
  dy *= 0.25;

  if (elapsed_ == 0.0) {
    const double init_dt = (params_.nominal_dt > 0.0) ? params_.nominal_dt : dt;
    const long n_pend = std::llround(std::nearbyint((2.0 * params_.delay_s) / init_dt));
    pending_count_ = static_cast<std::size_t>(
        std::clamp<long>(n_pend, 0L, static_cast<long>(kLqrMaxPendingSteps)));
    for (std::size_t i = 0u; i < pending_count_; ++i) {
      pending_[i].fill(0.0);
      pending_dt_[i] = init_dt;
    }
  }

  double wheel = 0.5 * (dq_wheel[0] + dq_wheel[1]);
  double pred_gy = gy;

  const FkTable& fk = params_.headless ? kFkHeadless : kFkFull;
  const GainTable& gains = params_.headless ? kGainsHeadless : kGainsFull;
  const double mg4 = params_.headless ? kHeadlessMg4 : kFullMg4;
  const double cx_off = params_.headless ? kHeadlessCxOff : kFullCxOff;
  const double cz_off = params_.headless ? kHeadlessCzOff : kFullCzOff;
  const double m_ratio = params_.headless ? (kHeadlessMass / kHeadlessPendMass)
                                          : (kFullMass / kFullPendMass);

  // 传输延时状态预测器（delay_s == 0 时自动跳过）
  if (pending_count_ > 0u) {
    std::size_t start_idx = 0u;
    const double skip_s = params_.delay_s - elapsed_;
    if (skip_s > 0.0) {
      double skipped = 0.0;
      while (start_idx < pending_count_ &&
             (skipped + 0.5 * pending_dt_[start_idx]) < skip_s) {
        skipped += pending_dt_[start_idx];
        ++start_idx;
      }
    }
    for (std::size_t idx = start_idx; idx < pending_count_; ++idx) {
      const auto& prev = pending_[idx];
      const double step_dt = pending_dt_[idx];
      f = ClampD(f, -0.08, 0.93);
      const double cx = PolyVal(fk[3], f);
      const double cz = PolyVal(fk[4], f);
      const double z = PolyVal(fk[2], f);
      const double dcz = PolyDeriv(fk[4], f);

      double mean_hip = 0.0, fold_hip = 0.0, side_hip = 0.0, diag_hip = 0.0;
      for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
        mean_hip += prev[i];
        fold_hip += prev[i] * kFold[i];
        side_hip += prev[i] * kSide[i];
        diag_hip += prev[i] * kDiag[i];
      }
      mean_hip *= 0.25;
      fold_hip *= 0.25;
      side_hip *= 0.25;
      diag_hip *= 0.25;

      const double tc = mean_hip + mg4 * (cx_off + cx + (cz + cz_off) * (pitch + a));
      const double tp = mg4 * (cx + (cz + cz_off) * a + cz * pitch);
      const double tf = fold_hip - mg4 * dcz;
      const double tw = 0.5 * (prev[4] + prev[5]);
      const double tb = side_hip + mg4 * z * b;
      const double ty = diag_hip;
      const double tr = 0.5 * (prev[4] - prev[5]);

      const double h = step_dt / 0.02;
      const double j = 0.48 + 0.48 * f * f;
      const double wheel_coupling = 0.35 + 0.33 * f;
      const double n = 0.082 - 0.11 * f + 0.27 * f * f * f;

      const double dpitch = h * (0.37 * (tp - tc) + 0.03 * tf - 0.015 * tw);
      const double dcommon = h * (j * tc - 0.37 * tp - 0.02 * tf - wheel_coupling * tw);
      const double dfold = h * (n * tf - 0.03 * tc + 0.03 * tp + 0.04 * tw);
      const double dside = h * ((j - 0.30) * tb - wheel_coupling * tr);
      const double dtrim = h * (n * 0.46 * ty);
      wheel += h * (-(0.6 + 0.65 * f) * tc + (0.6 + 0.65 * f) * tp + 2.0 * tw);

      pitch += step_dt * (pred_gy + 0.5 * dpitch);
      pred_gy += dpitch;
      a += step_dt * (da + 0.5 * dcommon);
      da += dcommon;
      f += step_dt * (df + 0.5 * dfold);
      df += dfold;
      b += step_dt * (db + 0.5 * dside);
      db += dside;
      y += step_dt * (dy + 0.5 * dtrim);
      dy += dtrim;
    }
  }

  std::array<double, kLqrNumHips> pred{};
  std::array<double, kLqrNumHips> dpred{};
  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    pred[i] = kXmlNomHips[i] + a + f * kFold[i] + b * kSide[i] + y * kDiag[i];
    dpred[i] = da + df * kFold[i] + db * kSide[i] + dy * kDiag[i];
  }

  const double x = PolyVal(fk[1], f);
  const double z = PolyVal(fk[2], f);
  const double cx = PolyVal(fk[3], f);
  const double cz = PolyVal(fk[4], f);
  const double ds = PolyDeriv(fk[0], f);
  const double dx = PolyDeriv(fk[1], f);
  const double dz = PolyDeriv(fk[2], f);
  const double dcx = PolyDeriv(fk[3], f);
  const double dcz = PolyDeriv(fk[4], f);

  const double L0 =
      ((cz + cz_off) * std::cos(a) - (cx + cx_off) * std::sin(a) - cz_off) * m_ratio;
  const double angle = a + pitch;
  const double vw = kWheelRadiusM * (wheel + pred_gy + da + (1.0 + ds) * df);
  const double v = vw + (pred_gy + da) * (z * std::cos(angle) - x * std::sin(angle)) +
                   (dx * std::cos(angle) + dz * std::sin(angle)) * df;
  x_wheel_ += dt * (vw - 1.8 * x_wheel_);

  const double L_clamped = ClampD(L0, 0.16, 0.45);
  const double theta = pitch + (cx + (cz + cz_off) * a) / cz;
  const double soft = ClampD((f - 0.45) / 0.35, 0.0, 1.0);
  const double omega = pred_gy + (1.0 - 0.25 * soft) * da * (1.0 + cz_off / cz) +
                       df * (dcx * cz - cx * dcz) / (cz * cz);

  const double state_vec[4] = {x_wheel_, vw, theta, omega};
  double k_dot_x = 0.0;
  for (std::size_t i = 0u; i < 4u; ++i) {
    k_dot_x += PolyVal(gains[i], L_clamped) * state_vec[i];
  }
  double drive = -(0.44 - 0.08 * soft) * k_dot_x;
  const double turn = params_.turn_yaw_kd * gz + params_.turn_side_kp * b +
                      params_.turn_side_kd * db;

  const double bias = mg4 * dcz;
  const double common = -mg4 * (cx + cx_off + (cz + cz_off) * (pitch + a));

  double e_fold = 0.0;
  double de_fold = 0.0;
  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    e_fold += (ref[i] - pred[i]) * kFold[i];
    de_fold += (dref[i] - dpred[i]) * kFold[i];
  }
  e_fold *= 0.25;
  de_fold *= 0.25;

  std::array<double, kLqrNumHips> hip{};
  for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
    const double e = ref[i] - pred[i];
    const double de = dref[i] - dpred[i];
    hip[i] = bias * kFold[i] + common + params_.hip_kp * e + params_.hip_kd * de +
             kFold[i] * (params_.fold_kp * e_fold + params_.fold_kd * de_fold) +
             kDiag[i] * (params_.roll_kp * roll + params_.roll_kd * gx) -
             kSide[i] * (params_.sync_kp * b + params_.sync_kd * db);
  }

  if (unloaded_) {
    const double weight = std::min(1.0, elapsed_ / 0.09);
    const double h_w = 0.27 + 0.73 * weight;
    const double d_w = 0.10 + 0.90 * weight;
    for (double& h_val : hip) {
      h_val *= h_w;
    }
    drive *= d_w;
  }

  std::array<double, kLqrActionDim> raw_tau{
      hip[0], hip[1], hip[2], hip[3], drive + turn, drive - turn};
  const auto tau = ApplyMotorLimits(raw_tau, dq_hip, dq_wheel, params_.hip_soft_limit_nm);

  if (pending_count_ > 0u) {
    for (std::size_t i = 1u; i < pending_count_; ++i) {
      pending_[i - 1u] = pending_[i];
      pending_dt_[i - 1u] = pending_dt_[i];
    }
    pending_[pending_count_ - 1u] = tau;
    pending_dt_[pending_count_ - 1u] = dt;
  }

  // 使用滤波测量姿态评估交接就绪条件（不以预测值代替物理姿态门限）
  pitch = imu_pitch;
  (void)imu_gy;
  constexpr double kFiveDegRad = 5.0 * 3.14159265358979323846 / 180.0;
  bool ok = (std::fabs(pitch) < kFiveDegRad) && (std::fabs(roll) < kFiveDegRad) &&
            (std::max(std::fabs(gx), std::fabs(gy)) < 0.4) && (std::fabs(v) < 0.25);
  if (ok) {
    for (std::size_t i = 0u; i < kLqrNumHips; ++i) {
      if (std::fabs(q[i] - kXmlNomHips[i]) >= 0.08 ||
          std::fabs(q_hip[i] - kXmlNomHips[i]) >= 0.08) {
        ok = false;
        break;
      }
    }
  }

  if (!ok || elapsed_ < params_.ramp_s) {
    stable_ = 0.0;
    has_since_ = false;
  } else if (!has_since_) {
    since_ = elapsed_;
    has_since_ = true;
  } else {
    stable_ = elapsed_ - since_;
  }

  const double stagger = 2.0 * (z * b + dx * y);
  out.valid = true;
  out.tau_chassis = tau;
  out.q_ref_hip = ref;
  out.L0_est = L0;
  out.pitch_rad = pitch;
  out.roll_rad = roll;
  out.v_est = v;
  out.stagger_m = stagger;
  out.elapsed_s = elapsed_;
  out.stable_s = stable_;
  out.ready_for_rl_walk = (elapsed_ >= params_.ramp_s) && (stable_ >= (0.30 - 1e-10)) &&
                          (std::fabs(stagger) < 0.009);

  elapsed_ += dt;
  return out;
}

}  // namespace control
