// 第 7 项：为什么四旋翼要倾斜才能往前飞（旋转矩阵 x 推力）
// 编译: g++ -std=c++17 -I/usr/include/eigen3 tilt_thrust.cpp -o tt && ./tt
// 验收输出应约为:  0 0   然后   4.905 -1.314   (theta=0 和 30度, T=mg, 已扣重力)
#include <Eigen/Dense>
#include <cmath>
#include <iostream>

using Eigen::Matrix3d;
using Eigen::Vector3d;

// 返回世界系加速度 (含重力 -g), m=1, g=9.81
Vector3d world_accel(double theta, double thrust) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    Matrix3d Ry;
    Ry <<  c, 0.0, s,
          0.0, 1.0, 0.0,
          -s, 0.0, c;
    return Ry * Vector3d(0.0, 0.0, thrust) + Vector3d(0.0, 0.0, -9.81);
}

int main() {
    double mg = 9.81;
    Vector3d a0 = world_accel(0.0, mg);
    Vector3d a1 = world_accel(M_PI / 6.0, mg); // 俯仰 30 度，推力不变
    std::cout << a0.x() << " " << a0.z() << "\n";
    std::cout << a1.x() << " " << a1.z() << "\n";
    return 0;
}
