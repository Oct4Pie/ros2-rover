#include "rover_core/ekf.hpp"

#include <Eigen/Cholesky>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace rover {

Ekf::State Ekf::default_process_variance() {
  return (State() << 0.0001, 0.0001, 0.0001, 0.12, 0.35, 0.00003).finished();
}

Ekf::Ekf(State process_variance) : process_variance_(process_variance) {
  if (!process_variance.allFinite() || (process_variance.array() <= 0.0).any()) {
    throw std::invalid_argument("process variance must be finite and positive");
  }
  covariance_ = (State() << 0.01, 0.01, 0.02, 0.1, 0.1, 0.02).finished().asDiagonal();
}

void Ekf::predict(double seconds) {
  const double heading = state_(Yaw) + state_(TurnRate) * seconds / 2.0;
  const double distance = state_(Speed) * seconds;
  const double cos_heading = std::cos(heading);
  const double sin_heading = std::sin(heading);

  Covariance jacobian = Covariance::Identity();
  jacobian(X, Yaw) = -distance * sin_heading;
  jacobian(Y, Yaw) = distance * cos_heading;
  jacobian(X, Speed) = seconds * cos_heading;
  jacobian(Y, Speed) = seconds * sin_heading;
  jacobian(X, TurnRate) = jacobian(X, Yaw) * seconds / 2.0;
  jacobian(Y, TurnRate) = jacobian(Y, Yaw) * seconds / 2.0;
  jacobian(Yaw, TurnRate) = seconds;

  state_(X) += distance * cos_heading;
  state_(Y) += distance * sin_heading;
  state_(Yaw) = std::remainder(state_(Yaw) + state_(TurnRate) * seconds,
                              2.0 * std::numbers::pi);
  covariance_ = jacobian * covariance_ * jacobian.transpose();
  covariance_.diagonal() += process_variance_ * seconds;
}

void Ekf::reset_motion(double gap) {
  // Hold the last pose across outages and increase uncertainty in the unobserved motion.
  state_(Speed) = 0.0;
  state_(TurnRate) = 0.0;
  covariance_.diagonal() += process_variance_ * gap;
  covariance_(X, X) += gap * gap;
  covariance_(Y, Y) += gap * gap;
  covariance_(Yaw, Yaw) += gap * gap;
}

template<int N>
void Ekf::update(const Eigen::Matrix<double, N, 1>& measurement,
                 const Eigen::Matrix<double, N, Count>& model,
                 const Eigen::Matrix<double, N, N>& noise) {
  const Eigen::Matrix<double, N, N> innovation_covariance =
      model * covariance_ * model.transpose() + noise;
  const Eigen::Matrix<double, Count, N> gain =
      innovation_covariance.ldlt().solve(model * covariance_).transpose();
  state_ += gain * (measurement - model * state_);
  state_(Yaw) = std::remainder(state_(Yaw), 2.0 * std::numbers::pi);

  const Covariance correction = Covariance::Identity() - gain * model;
  const Covariance updated =
      correction * covariance_ * correction.transpose() + gain * noise * gain.transpose();
  covariance_ = (updated + updated.transpose()) * 0.5;
}

void Ekf::observe_wheels(double speed, double rate, double speed_variance,
                         double rate_variance) {
  Eigen::Matrix<double, 2, Count> model = Eigen::Matrix<double, 2, Count>::Zero();
  model(0, Speed) = 1.0;
  model(1, TurnRate) = 1.0;
  update<2>(Eigen::Vector2d(speed, rate), model,
            Eigen::Vector2d(speed_variance, rate_variance).asDiagonal());
}

void Ekf::observe_gyro(double rate, double variance) {
  Eigen::Matrix<double, 1, Count> model = Eigen::Matrix<double, 1, Count>::Zero();
  model(TurnRate) = 1.0;
  model(GyroBias) = 1.0;
  update<1>(Eigen::Matrix<double, 1, 1>::Constant(rate), model,
            Eigen::Matrix<double, 1, 1>::Constant(variance));
}

}  // namespace rover
