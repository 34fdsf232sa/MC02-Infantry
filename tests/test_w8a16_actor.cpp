#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "control/w8a16_actor.hpp"
#include "golden/w8a16_v6_golden.hpp"

TEST(W8A16Actor, RejectsNullOrWrongDimension) {
  std::array<float, control::kW8A16ActionDim> out{};
  std::array<float, control::kW8A16ObsDim> obs{};
  EXPECT_FALSE(control::InferW8A16Actor(control::kW8A16StandFlatV6Headless, nullptr,
                                        control::kW8A16ObsDim, out));
  EXPECT_FALSE(control::InferW8A16Actor(control::kW8A16StandFlatV6Headless, obs.data(), 125u, out));
  EXPECT_FALSE(control::InferW8A16Actor(control::kW8A16StandFlatV6Full, obs.data(), 144u, out));
}

TEST(W8A16Actor, HeadlessV6MatchesOnnxRuntimeGolden) {
  for (const auto& tc : test_golden::kV6HeadlessGolden) {
    std::array<float, control::kW8A16ActionDim> act{};
    ASSERT_TRUE(control::InferW8A16Actor(control::kW8A16StandFlatV6Headless, tc.obs.data(),
                                         tc.obs.size(), act))
        << tc.name;
    for (std::size_t i = 0; i < control::kW8A16ActionDim; ++i) {
      EXPECT_TRUE(std::isfinite(act[i]));
      EXPECT_NEAR(act[i], tc.ort[i], 0.015f) << tc.name << " idx=" << i;
    }
  }
}

TEST(W8A16Actor, FullVehicleV6MatchesOnnxRuntimeGolden) {
  for (const auto& tc : test_golden::kV6FullGolden) {
    std::array<float, control::kW8A16ActionDim> act{};
    ASSERT_TRUE(control::InferW8A16Actor(control::kW8A16StandFlatV6Full, tc.obs.data(),
                                         tc.obs.size(), act))
        << tc.name;
    for (std::size_t i = 0; i < control::kW8A16ActionDim; ++i) {
      EXPECT_TRUE(std::isfinite(act[i]));
      EXPECT_NEAR(act[i], tc.ort[i], 0.015f) << tc.name << " idx=" << i;
    }
  }
}
