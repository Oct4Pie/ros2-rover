#pragma once

#include <Eigen/Core>

namespace rover {

class Ekf {
 public:
  enum Index { X, Y, Yaw, Speed, TurnRate, GyroBias, Count };
  using State = Eigen::Matrix<double, Count, 1>;
  using Covariance = Eigen::Matrix<double, Count, Count>;

  explicit Ekf(State process_variance = default_process_variance());
  static State default_process_variance();

  void predict(double seconds);
  void observe_wheels(double speed, double rate, double speed_variance,
                     double rate_variance);
  void observe_gyro(double rate, double variance);
  void reset_motion(double gap);

  const State& state() const { return state_; }
  const Covariance& covariance() const { return covariance_; }

 private:
  template<int N>
  void update(const Eigen::Matrix<double, N, 1>& measurement,
              const Eigen::Matrix<double, N, Count>& model,
              const Eigen::Matrix<double, N, N>& noise);

  State state_ = State::Zero();
  Covariance covariance_;
  State process_variance_;
};

}  // namespace rover
