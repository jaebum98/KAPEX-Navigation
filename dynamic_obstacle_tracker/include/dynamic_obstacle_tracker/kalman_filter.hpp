#pragma once

#include <Eigen/Dense>

class KalmanFilter {
public:
  // 상태 벡터 x: [px, py, vx, vy] (4x1)
  Eigen::VectorXd x_;
  // 공분산 행렬 P: (4x4)
  Eigen::MatrixXd P_;
  // 상태 전이 행렬 F: (4x4)
  Eigen::MatrixXd F_;
  // 측정 행렬 H: (2x4)
  Eigen::MatrixXd H_;
  // 프로세스 노이즈 공분산 Q: (4x4)
  Eigen::MatrixXd Q_;
  // 측정 노이즈 공분산 R: (2x2)
  Eigen::MatrixXd R_;
  // 단위 행렬 I: (4x4)
  Eigen::MatrixXd I_;

  KalmanFilter(const Eigen::VectorXd& initial_state, double process_noise, double measurement_noise) {
    x_ = initial_state;
    P_ = Eigen::MatrixXd::Identity(4, 4) * 100.0;
    F_ = Eigen::MatrixXd::Identity(4, 4);
    H_ = Eigen::MatrixXd(2, 4);
    H_ << 1, 0, 0, 0,
          0, 1, 0, 0;
    R_ = Eigen::MatrixXd::Identity(2, 2) * measurement_noise;
    Q_ = Eigen::MatrixXd::Zero(4, 4);
    I_ = Eigen::MatrixXd::Identity(4, 4);
    process_noise_ = process_noise;
  }

  void predict(double dt) {
    F_(0, 2) = dt;
    F_(1, 3) = dt;

    double dt2 = dt * dt;
    double dt3 = dt2 * dt;
    double dt4 = dt3 * dt;

    Q_ << dt4/4 * process_noise_, 0, dt3/2 * process_noise_, 0,
          0, dt4/4 * process_noise_, 0, dt3/2 * process_noise_,
          dt3/2 * process_noise_, 0, dt2 * process_noise_, 0,
          0, dt3/2 * process_noise_, 0, dt2 * process_noise_;

    x_ = F_ * x_;
    P_ = F_ * P_ * F_.transpose() + Q_;
  }

  void update(const Eigen::VectorXd& z) {
    Eigen::VectorXd y = z - H_ * x_;
    Eigen::MatrixXd S = H_ * P_ * H_.transpose() + R_;
    Eigen::MatrixXd K = P_ * H_.transpose() * S.inverse();

    x_ = x_ + K * y;
    P_ = (I_ - K * H_) * P_;
  }

private:
    double process_noise_;
};