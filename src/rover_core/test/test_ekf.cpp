#include <gtest/gtest.h>

#include <Eigen/Cholesky>
#include <cmath>

#include "rover_core/ekf.hpp"

TEST(Ekf, TracksCurvatureAndEstimatesGyroBias) {
  rover::Ekf ekf;
  constexpr double dt = 0.02;
  constexpr double speed = 0.45;
  constexpr double rate = 0.3;
  constexpr double bias = 0.07;
  for (int step = 0; step < 500; ++step) {
    ekf.observe_wheels(speed, rate, 0.0025, 0.025);
    ekf.observe_gyro(rate + bias, 0.0004);
    ekf.predict(dt);
  }
  const auto& state = ekf.state();
  EXPECT_NEAR(state(rover::Ekf::X), speed / rate * std::sin(3.0), 0.05);
  EXPECT_NEAR(state(rover::Ekf::Y), speed / rate * (1.0 - std::cos(3.0)), 0.05);
  EXPECT_NEAR(state(rover::Ekf::Yaw), 3.0, 0.05);
  EXPECT_NEAR(state(rover::Ekf::GyroBias), bias, 0.01);
  EXPECT_TRUE(ekf.covariance().isApprox(ekf.covariance().transpose()));
  EXPECT_TRUE(ekf.covariance().ldlt().isPositive());
}

TEST(Ekf, HoldsPoseAcrossGapAndWrapsYaw) {
  rover::Ekf ekf;
  ekf.observe_wheels(0.5, 1.0, 0.001, 0.001);
  for (int step = 0; step < 40; ++step) {
    ekf.predict(0.1);
  }
  const auto before = ekf.state().eval();
  const double variance = ekf.covariance()(0, 0);
  EXPECT_LT(before(rover::Ekf::Yaw), 0.0);
  ekf.reset_motion(1.0);
  ekf.predict(0.1);
  EXPECT_DOUBLE_EQ(ekf.state()(rover::Ekf::X), before(rover::Ekf::X));
  EXPECT_DOUBLE_EQ(ekf.state()(rover::Ekf::Y), before(rover::Ekf::Y));
  EXPECT_GT(ekf.covariance()(0, 0), variance);
}

TEST(Ekf, RejectsInvalidProcessNoise) {
  EXPECT_THROW(rover::Ekf(rover::Ekf::State::Zero()), std::invalid_argument);
}
