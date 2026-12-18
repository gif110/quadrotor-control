#include <Eigen/Dense>
#include <cmath>
#include <iostream>

int main() {
  // 构造绕 Z 轴旋转 90 度的旋转矩阵，检验 Eigen 线性代数与几何模块是否正常工作
  const double yaw = M_PI / 2.0;
  Eigen::Matrix3d R;
  R << std::cos(yaw), -std::sin(yaw), 0.0,
       std::sin(yaw),  std::cos(yaw), 0.0,
       0.0,            0.0,           1.0;

  Eigen::Vector3d v_body(1.0, 0.0, 0.0);
  Eigen::Vector3d v_world = R * v_body;
  Eigen::Matrix3d ortho_err = R.transpose() * R - Eigen::Matrix3d::Identity();

  std::cout << "Eigen version: " << EIGEN_WORLD_VERSION << "."
            << EIGEN_MAJOR_VERSION << "." << EIGEN_MINOR_VERSION << "\n";
  std::cout << "v_body  = [" << v_body.transpose() << "]\n";
  std::cout << "v_world = [" << v_world.transpose() << "]\n";
  std::cout << "||R^T R - I||_F = " << ortho_err.norm() << "\n";
  std::cout << "CMake + Eigen toolchain OK!\n";
  return 0;
}
