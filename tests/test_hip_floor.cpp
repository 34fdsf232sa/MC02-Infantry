#include <gtest/gtest.h>

#include "hip_floor.hpp"

namespace {
using namespace mc02_rl::floor;
using namespace ds5_remote::floor;
using namespace control::hip_floor;
constexpr Routes ids{5, 3, 4, 2};
constexpr drivers::MitRange range{12.5f, 45, 18};
constexpr Offsets preset{0.1679f, -1.9874f, -0.1683f, 1.9870f};
constexpr Offsets signs{-1, -1, 1, 1};

TEST(HipFloor, MeasuredNominalRecoversIndependentOffsets) {
  constexpr Offsets imposed{-12.5f, 3.2f, -4.1f, 12.5f};
  MeasuredCalibration result{};
  ASSERT_TRUE(SolveMeasuredOffsets(kLeft.w, kRight.w, imposed, signs, result));
  EXPECT_EQ(result.offsets, imposed);
  for (float q : result.q) EXPECT_NEAR(q, 0, 1e-7);
}

TEST(HipFloor, MeasuredCrouchSeparatesPoseFromEncoderOffsets) {
  constexpr Offsets imposed{1.25f, -3.f, 2.5f, -.75f};
  constexpr Offsets q{-.55f, .45f, -.4f, .35f};
  Pose left{}, right{};
  ASSERT_TRUE(Forward(kLeft, {q[0], q[1]}, left));
  ASSERT_TRUE(Forward(kRight, {q[2], q[3]}, right));
  Offsets raw{};
  for (unsigned i = 0; i < 4; ++i) raw[i] = imposed[i] + signs[i] * q[i];

  MeasuredCalibration result{}, nominal{};
  ASSERT_TRUE(SolveMeasuredOffsets(left.w, right.w, raw, signs, result));
  ASSERT_TRUE(SolveMeasuredOffsets(kLeft.w, kRight.w, raw, signs, nominal));
  for (unsigned i = 0; i < 4; ++i) {
    EXPECT_NEAR(result.q[i], q[i], 1e-6);
    EXPECT_NEAR(result.offsets[i], imposed[i], 1e-6);
    EXPECT_GT(std::abs(nominal.offsets[i] - result.offsets[i]), .3f);
  }
}

void ExpectMeasuredRejection(Point left, Point right, Offsets raw, Offsets directions) {
  const MeasuredCalibration original{preset, signs};
  auto result = original;
  EXPECT_FALSE(SolveMeasuredOffsets(left, right, raw, directions, result));
  EXPECT_EQ(result.offsets, original.offsets);
  EXPECT_EQ(result.q, original.q);
}

TEST(HipFloor, InvalidMeasurementsPreserveCalibration) {
  ExpectMeasuredRejection({}, kRight.w, {}, signs);
  ExpectMeasuredRejection(kLeft.w, {-1, 0}, {}, signs);
  ExpectMeasuredRejection({.118, -.163}, kRight.w, {}, signs);
  ExpectMeasuredRejection(kLeft.w, {-.01, 0}, {}, signs);
  ExpectMeasuredRejection({NAN, kLeft.w.x}, kRight.w, {}, signs);
  ExpectMeasuredRejection(kLeft.w, {kRight.w.z, INFINITY}, {}, signs);
  for (float bad : {0.f, .5f, -2.f, NAN, INFINITY}) {
    ExpectMeasuredRejection(kLeft.w, kRight.w, {}, {-1, -1, 1, bad});
  }
  for (float bad : {NAN, -INFINITY, -12.501f, 12.501f}) {
    ExpectMeasuredRejection(kLeft.w, kRight.w, {0, 0, 0, bad}, signs);
  }
  for (float limit : {-12.5f, 12.5f}) {
    Pose right{};
    ASSERT_TRUE(Forward(kRight, {0, -std::copysign(.25f, limit)}, right));
    ExpectMeasuredRejection(kLeft.w, right.w, {0, 0, 0, limit}, signs);
  }
}

TEST(HipFloor, StaticCalibrationAcceptsStartupBoundaries) {
  for (Angles q : {Angles{.8, 0}, Angles{-.8, 0}, Angles{0, .8}, Angles{0, -.8},
                   Angles{-.58, .58}, Angles{.53, -.53}}) {
    SCOPED_TRACE(::testing::Message() << q.front << ", " << q.rear);
    Pose pose{};
    ASSERT_TRUE(Forward(kLeft, q, pose));
    MeasuredCalibration result{};
    ASSERT_TRUE(SolveMeasuredOffsets(pose.w, kRight.w, {}, signs, result));
    EXPECT_NEAR(result.q[0], q.front, 1e-6);
    EXPECT_NEAR(result.q[1], q.rear, 1e-6);
  }
}

TEST(HipFloor, VerticalShinsRecoverOffsetsOnRearKneeBranch) {
  constexpr Offsets expected{.72389053f, 1.18760668f, .72390674f, 1.18870982f};
  Offsets raw{};
  for (unsigned i = 0; i < 4; ++i) raw[i] = preset[i] + signs[i] * expected[i];
  MeasuredCalibration result{};
  ASSERT_TRUE(SolveVerticalShinOffsets(raw, signs, result));
  for (unsigned i = 0; i < 4; ++i) {
    EXPECT_NEAR(result.q[i], expected[i], 1e-6);
    EXPECT_NEAR(result.offsets[i], preset[i], 1e-6);
  }
  for (unsigned i : {0U, 2U}) {
    Pose pose{};
    ASSERT_TRUE(Forward(i == 0 ? kLeft : kRight, {result.q[i], result.q[i+1]}, pose));
    EXPECT_NEAR(pose.w.z, -.118, 1e-7);
    EXPECT_NEAR(pose.w.x, -.163171688, 1e-7);
    EXPECT_NEAR(pose.k.x, pose.w.x, 1e-7);
    EXPECT_NEAR(pose.k.z, .140, 1e-7);
  }
  const auto original = result;
  raw[3] = -12.5f;
  EXPECT_FALSE(SolveVerticalShinOffsets(raw, signs, result));
  EXPECT_EQ(result.q, original.q);
  EXPECT_EQ(result.offsets, original.offsets);
}

TEST(HipFloor, VerticalShinSensitivityAtFixedWheelHeight) {
  for (const Cad& cad : {kLeft, kRight}) {
    const double radius = cad.k.norm();
    const double length = (cad.w - cad.k).norm();
    Angles vertical{};
    ASSERT_TRUE(Inverse(cad, {-.118, -.163171688}, vertical));
    for (double degrees : {-1., -.38, .38, 1.}) {
      const Point shin = Point{-length, 0}.rotate(degrees * std::acos(-1.) / 180.);
      const double z = -.118 - shin.z;
      const Point knee{z, -std::sqrt(radius * radius - z * z)};
      Angles tilted{};
      ASSERT_TRUE(Inverse(cad, knee + shin, tilted));
      const double error = std::abs(tilted.front - vertical.front);
      if (std::abs(degrees) == 1.) {
        EXPECT_NEAR(error, .0262, .00005);
      } else {
        EXPECT_LT(error, .010);
      }
    }
  }
}

TEST(HipFloor, ExactWireVectorsAndInvalidArguments) {
  const std::array<std::uint8_t, 28> req{
      0xa5,0x5a,2,42,0x12,1, 0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0,0,0,0,0, 0x77,0x54};
  const Ack ack{0xa5,0x5a,0x83,42,0x12,0, 0xa8,0,0x3d,0xf8,0x58,0xff,0xc3,7,
                0,0,0,0,0,0,0,0,0x64,0x66};
  EXPECT_EQ(ds5_remote::Receiver::EncodeAppCommand(42, DS5_ACT_ZERO_HIPS_FLOOR, 1), req);
  EXPECT_EQ(Encode(42, 0, preset), ack);
  ds5_remote::Receiver rx;
  rx.FeedBytes(req.data(), req.size(), 1);
  ds5_app_cmd_frame_t cmd{};
  ASSERT_TRUE(rx.PopAppCommand(cmd));
  EXPECT_EQ(cmd.cmd_id, 0x12);
  EXPECT_EQ(cmd.arg_u8, 1);
  for (unsigned op = 0; op < 4; ++op) {
    cmd.arg_u8 = op;
    EXPECT_EQ(ValidArgs(cmd), op < 3);
  }
  cmd.arg_u8 = 0;
  for (unsigned i = 0; i < 4; ++i) {
    cmd.arg_i16[i] = -1;
    EXPECT_FALSE(ValidArgs(cmd));
    cmd.arg_i16[i] = 0;
  }
  for (unsigned i = 0; i < 3; ++i) {
    cmd.arg_f32[i] = i ? 1.0f : NAN;
    EXPECT_FALSE(ValidArgs(cmd));
    cmd.arg_f32[i] = 0;
  }
  const auto error = Encode(42, 0x81234567, preset);
  for (unsigned i = 6; i < 14; ++i) EXPECT_EQ(error[i], 0);
  EXPECT_EQ(error[14], 0x67);
  EXPECT_EQ(error[15], 0x45);
  EXPECT_EQ(error[16], 0x23);
  EXPECT_EQ(error[17], 0x81);
  EXPECT_EQ(ds5_crc16_ccitt(error.data(), 22), error[22] + 256*error[23]);
}

TEST(HipFloor, PriorityAndAllBits) {
  constexpr unsigned status[]{2,2,2,2, 2,2,2,2, 5,5,5,5, 4,4,4,4,
                              2,4,4,5, 5,5,5,5, 1,1,3,2, 5,5,5,5};
  for (unsigned i = 0; i < 32; ++i) EXPECT_EQ(Status(1U << i), status[i]);
  EXPECT_EQ(Status(0), DS5_ACK_OK);
  std::uint32_t d = DS5_FLOOR_REFERENCE | DS5_FLOOR_NO_RECORD;
  EXPECT_EQ(Status(d), DS5_ACK_ERR_UNSUPPORTED);
  EXPECT_EQ(Status(d |= DS5_FLOOR_SUPPORT), DS5_ACK_ERR_NOT_STATIONARY);
  EXPECT_EQ(Status(d |= DS5_FLOOR_MISSING(3)), DS5_ACK_ERR_SENSOR_OFFLINE);
  EXPECT_EQ(Status(d |= DS5_FLOOR_ARGUMENT), DS5_ACK_ERR_INVALID_ARG);
  EXPECT_EQ(Status(d |= DS5_FLOOR_CHANGED), DS5_ACK_ERR_ARMED);
}

TEST(HipFloor, IdempotenceIncludingCounterWrap) {
  Requests requests;
  using Match = Requests::Match;
  ds5_app_cmd_frame_t cmd{};
  cmd.seq = 42;
  const auto other = [&] { auto c = cmd; ++c.seq; return c; }();
  auto changed = cmd;
  changed.arg_i16[3] = 1;
  Ack out{};
  const auto ack = Encode(42, DS5_FLOOR_REFERENCE);
  requests.Start(cmd);
  EXPECT_EQ(requests.Lookup(cmd, 0, out), Match::Pending);
  EXPECT_EQ(requests.Lookup(other, 0, out), Match::Busy);
  EXPECT_EQ(requests.Lookup(changed, 0, out), Match::Conflict);
  requests.Finish(ack, UINT32_MAX);
  EXPECT_EQ(requests.Lookup(changed, 1, out), Match::Conflict);
  EXPECT_EQ(requests.Lookup(cmd, 9998, out), Match::Replay);
  EXPECT_EQ(out, ack);
  EXPECT_EQ(requests.Lookup(cmd, 9999, out), Match::New);
}

TEST(HipFloor, SectionOneReplayDoesNotEstablishForeAftPosition) {
  constexpr double x[]{0, .025, .028};
  constexpr double expected[][4]{
      {-.583146, .605259, -.583130, .606362},
      {-.777022, .381580, -.777006, .382683},
      {-.797548, .353702, -.797532, .354805}};
  for (unsigned j = 0; j < 3; ++j) {
    Reference ref{};
    ref.x.fill(x[j]);
    Offsets p{};
    for (unsigned i = 0; i < 2; ++i) {
      const auto& cad = i ? kRight : kLeft;
      const Point wheel = ref.plane.Wheel(i == 0, x[j]);
      EXPECT_NEAR(wheel.z, -.118, 1e-12);
      Angles q{};
      ASSERT_TRUE(Inverse(cad, wheel, q));
      EXPECT_NEAR(q.front, expected[j][2*i], 1e-6);
      EXPECT_NEAR(q.rear, expected[j][2*i+1], 1e-6);
      Pose pose{};
      ASSERT_TRUE(Forward(cad, q, pose));
      EXPECT_LE((pose.w-wheel).norm(), 1e-5);
      p[2*i] = preset[2*i] + signs[2*i]*q.front;
      p[2*i+1] = preset[2*i+1] + signs[2*i+1]*q.rear;
    }
    const auto blind = Solve(ref, p, preset, signs, {});
    EXPECT_EQ(blind.detail, DS5_FLOOR_REFERENCE | DS5_FLOOR_MAP);
    EXPECT_EQ(Status(blind.detail), DS5_ACK_ERR_UNSUPPORTED);
    EXPECT_EQ(blind.canonical, Offsets{});
    ref.witnessed = ref.commissioned = ref.signs_verified = true;
    const auto measured = Solve(ref, p, preset, signs, {});
    EXPECT_EQ(measured.detail, j ? 0U : DS5_FLOOR_CLOSURE);
    if (j) {
      for (unsigned i = 0; i < 4; ++i) EXPECT_NEAR(measured.canonical[i], preset[i], 1e-6);
    }
  }
  Angles hip{};
  EXPECT_FALSE(Inverse(kLeft, {}, hip));
  EXPECT_FALSE(Inverse(kRight, {-1, 0}, hip));
  Point point{};
  EXPECT_FALSE(Intersect({}, 1, {2,0}, 1, 1, point));
}

TEST(HipFloor, TurnsAnomalyAndEvidence) {
  Reference ref{};
  ref.x.fill(.025);
  Offsets p{preset[0]+.777022f, preset[1]-.381580f, preset[2]-.777006f, .231f};
  const auto blind = Solve(ref, p, preset, signs, {});
  EXPECT_TRUE(blind.detail & DS5_FLOOR_REFERENCE);
  EXPECT_TRUE(blind.detail & DS5_FLOOR_TURN(3));
  ref.witnessed = ref.commissioned = ref.signs_verified = ref.wrapping = true;
  EXPECT_TRUE(Solve(ref, p, preset, signs, {}).detail & DS5_FLOOR_TURN(3));
  p[3] = preset[3]+.382683f+2*std::numbers::pi_v<float>;
  const auto ok = Solve(ref, p, preset, signs, {});
  ASSERT_EQ(ok.detail, 0U);
  EXPECT_NEAR(ok.canonical[3], preset[3], 1e-6);
  EXPECT_NEAR(ok.effective[3], preset[3]+2*std::numbers::pi, 1e-6);
  ref.wrapping = false;
  ref.signs_verified = false;
  const auto bad = Solve(ref, p, preset, signs, {});
  EXPECT_TRUE(bad.detail & DS5_FLOOR_SIGN);
  EXPECT_TRUE(bad.detail & DS5_FLOOR_TURN(3));
  ref.bad_support = true;
  EXPECT_TRUE(Solve(ref, p, preset, signs, {}).detail & DS5_FLOOR_SUPPORT);
}

std::array<Sample, 4> Round(std::uint32_t ms, std::uint32_t count) {
  std::array<Sample, 4> samples{};
  for (unsigned i = 0; i < 4; ++i) samples[i] = {{ids[i]}, ms, count, 0, true};
  return samples;
}

TEST(HipFloor, VelocityQuantizationDoesNotRejectTheStationaryBoundary) {
  for (float v_max : {10.0f, 45.0f, 100.0f}) {
    auto feedback_range = range;
    feedback_range.v_max = v_max;
    for (float velocity : {-0.05f, 0.0f, 0.05f}) {
      SCOPED_TRACE(::testing::Message() << "v_max=" << v_max << " velocity=" << velocity);
      const auto command = drivers::EncodeCommand({0, velocity, 0, 0, 0}, feedback_range);
      auto samples = Round(1, 1);
      for (unsigned i = 0; i < 4; ++i) {
        const drivers::CanPayload frame{ids[i], command[0], command[1], command[2],
                                        command[3], 0, 0, 0};
        ASSERT_TRUE(drivers::DecodeFeedback(frame, feedback_range, samples[i].fb));
      }
      Capture capture;
      capture.Begin(0, {});
      EXPECT_FALSE(capture.Step(1, samples, ids, feedback_range, {}, 0));
      EXPECT_EQ(capture.detail, 0U);
    }
  }
}

TEST(HipFloor, WireVelocityBinsPreserveMotionAndPositionExcursionDetection) {
  for (std::uint16_t code : {0x7FC, 0x7FD, 0x7FF, 0x800, 0x802, 0x803}) {
    SCOPED_TRACE(code);
    auto samples = Round(1, 1);
    for (unsigned i = 0; i < 4; ++i) {
      const drivers::CanPayload frame{ids[i], 0x80, 0,
          static_cast<std::uint8_t>(code >> 4),
          static_cast<std::uint8_t>((code & 0xF) << 4), 0, 0, 0};
      ASSERT_TRUE(drivers::DecodeFeedback(frame, range, samples[i].fb));
    }
    Capture capture;
    capture.Begin(0, {});
    EXPECT_FALSE(capture.Step(1, samples, ids, range, {}, 0));
    const bool moving = code == 0x7FC || code == 0x803;
    EXPECT_EQ(capture.detail, moving ? 0xF000U : 0U);
    samples[0].fb.position += 0.0041f;
    samples[0].ms = 2;
    samples[0].count = 2;
    EXPECT_FALSE(capture.Step(2, samples, ids, range, {}, 0));
    EXPECT_EQ(capture.detail, (moving ? 0xF000U : 0U) | DS5_FLOOR_UNSTABLE(0));
  }
}

TEST(HipFloor, PassiveCaptureNeedsFiveCoherentNewRoundsOver400ms) {
  Capture capture;
  capture.Begin(100, {1,1,1,1});
  EXPECT_FALSE(capture.Step(102, Round(102,1), ids, range, {}, 0));
  for (unsigned i = 0; i < 5; ++i) {
    auto samples = Round(110+100*i, i+2);
    samples[0].fb.position = .0005f*i;
    EXPECT_EQ(capture.Step(samples[0].ms, samples, ids, range, {}, 0), i == 4);
  }
  EXPECT_EQ(capture.detail, 0U);
  EXPECT_FLOAT_EQ(capture.median[0], .001f);
  EXPECT_FLOAT_EQ(capture.spread[0], .002f);
}

TEST(HipFloor, CurrentBoardNeverReturnsOrWritesUnvalidatedOffsets) {
  Capture capture;
  capture.Begin(0, {});
  for (unsigned i = 1; i <= 5; ++i) {
    auto samples = Round(i == 5 ? 401 : i, i);
    for (unsigned k = 0; k < 4; ++k) samples[k].fb.position = preset[k];
    EXPECT_EQ(capture.Step(samples[0].ms, samples, ids, range, {}, 0), i == 5);
  }
  constexpr std::uint32_t blind = DS5_FLOOR_REFERENCE | DS5_FLOOR_MAP;
  constexpr std::uint32_t expected[]{blind, blind | DS5_FLOOR_NO_RECORD, DS5_FLOOR_NO_RECORD};
  for (unsigned op = 0; op <= 2; ++op) {
    const auto result = capture.Finish(op, {}, preset, signs);
    EXPECT_EQ(result.detail, expected[op]);
    EXPECT_EQ(Status(result.detail), DS5_ACK_ERR_UNSUPPORTED);
    EXPECT_EQ(result.canonical, Offsets{});
    EXPECT_EQ(result.effective, Offsets{});
  }
}

TEST(HipFloor, SkewStaleHeartbeatAndDeadline) {
  Capture capture;
  capture.Begin(0, {});
  for (unsigned i = 1; i <= 5; ++i) {
    auto samples = Round(100*i, i);
    samples[0].ms -= 41;
    EXPECT_FALSE(capture.Step(100*i, samples, ids, range, {}, 0));
  }
  auto samples = Round(2000, 10);
  samples[1].ms -= 121;
  samples[2].ms -= 120;
  const drivers::CanPayload hb{2,0xfe,1,0,0x4c,0x59,0x4a,0xef};
  samples[3].seen = !drivers::IsXiaomiHeartbeatFrame(hb);
  ASSERT_TRUE(capture.Step(2000, samples, ids, range, {}, 0));
  EXPECT_EQ(capture.detail, DS5_FLOOR_MISSING(1) | DS5_FLOOR_MISSING(3) | DS5_FLOOR_DEADLINE);
  for (unsigned i = 1; i <= 7; ++i) {
    auto changed = hb;
    changed[i] ^= 1;
    EXPECT_FALSE(drivers::IsXiaomiHeartbeatFrame(changed));
  }
}

TEST(HipFloor, ExcursionsBetweenRoundsAndInvalidSamples) {
  Capture capture;
  capture.Begin(0, {});
  EXPECT_FALSE(capture.Step(1, Round(1,1), ids, range, {}, 0));
  auto samples = Round(3,2);
  samples[0].fb.position = .0041f;
  samples[1].fb.velocity = -.08f;  // exceeds the speed limit plus MIT quantization
  samples[1].bus = 1;
  samples[2].fb.state = 1;
  samples[3].fb.position = NAN;
  EXPECT_FALSE(capture.Step(3, samples, ids, range, {}, DS5_FLOOR_MOTION));
  EXPECT_EQ(capture.detail, DS5_FLOOR_UNSTABLE(0) | DS5_FLOOR_UNSTABLE(1) |
            DS5_FLOOR_INVALID(2) | DS5_FLOOR_INVALID(3) | DS5_FLOOR_IDENTITY | DS5_FLOOR_MOTION);
}

TEST(HipFloor, ImuThresholds) {
  const Vec3 g{0,0,9.81f}, up{0,0,1};
  EXPECT_EQ(CheckImu(true, {}, g, up, {}), 0U);
  EXPECT_EQ(CheckImu(false, {}, g, up, {}), DS5_FLOOR_IMU);
  EXPECT_EQ(CheckImu(true, {}, {NAN,0,0}, up, {}), DS5_FLOOR_IMU);
  EXPECT_EQ(CheckImu(true, {0,0,.031f}, g, up, {}), DS5_FLOOR_MOTION);
  EXPECT_EQ(CheckImu(true, {}, {0,0,9}, up, {}), DS5_FLOOR_MOTION);
  EXPECT_EQ(CheckImu(true, {}, g, {.04f,0,1}, {}), DS5_FLOOR_MOTION);
}
}  // namespace
