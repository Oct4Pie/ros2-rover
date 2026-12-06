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

TEST(Ekf, PropagatesCrossCovarianceThroughMidpointMotion) {
  // Use the motion equation to numerically differentiate a turning, reversing trajectory.
  // The comparison checks yaw/rate couplings that a positive-definiteness check would miss.
  using rover::Ekf;
  Ekf ekf;
  ekf.observe_wheels(-0.8, -1.3, 0.005, 0.01);
  ekf.observe_gyro(-1.15, 0.002);
  ekf.predict(0.17);
  const Ekf::State before = ekf.state();
  const Ekf::Covariance covariance = ekf.covariance();
  constexpr double dt = 0.28;
  const auto motion = [dt](Ekf::State state) {
    const double heading = state(Ekf::Yaw) + state(Ekf::TurnRate) * dt / 2;
    state(Ekf::X) += state(Ekf::Speed) * dt * std::cos(heading);
    state(Ekf::Y) += state(Ekf::Speed) * dt * std::sin(heading);
    state(Ekf::Yaw) += state(Ekf::TurnRate) * dt;
    return state;
  };
  Ekf::Covariance derivative;
  for (int column = 0; column < Ekf::Count; ++column) {
    constexpr double step = 1e-5;
    Ekf::State delta = Ekf::State::Zero();
    delta(column) = step;
    derivative.col(column) = (motion(before + delta) - motion(before - delta)) / (2 * step);
  }
  Ekf::Covariance expected = derivative * covariance * derivative.transpose();
  expected.diagonal() += Ekf::default_process_variance() * dt;

  ekf.predict(dt);
  EXPECT_TRUE(ekf.covariance().isApprox(expected, 1e-9)) << ekf.covariance() - expected;
}
