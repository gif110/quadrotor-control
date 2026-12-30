// 第 7 项：为什么四旋翼要倾斜才能往前飞（旋转矩阵 × 机体系推力）
// 原理：四旋翼电机固连在机身上，机体系下总推力永远只有 +z 方向 (0, 0, T)^T；
//       当机身绕 y 轴前倾俯仰角 theta 后，世界系推力 = R_y(theta) * (0, 0, T)^T，
//       分解出向前的水平分力 T*sin(theta) 和竖直分力 T*cos(theta)。
// 编译: g++ -std=c++17 -I/usr/include/eigen3 tilt_thrust.cpp -o tt && ./tt
// 验收输出应约为:  0 0   然后   4.905 -1.314   (theta=0 和 30度, T=mg, 已扣重力)

#include <Eigen/Dense> // Eigen 矩阵与向量库
#include <cmath>       // std::cos, std::sin, M_PI
#include <iostream>

// 只引入用到的两个类型，比整句 using namespace Eigen 更干净，避免命名污染
using Eigen::Matrix3d;
using Eigen::Vector3d;

// 计算世界系下的 3D 加速度向量（含重力 -g），这里取质量 m = 1 kg，g = 9.81 m/s^2
Vector3d world_accel(double theta, double thrust) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);

    // 构造绕 y 轴旋转 theta（俯仰角 pitch）的 3x3 旋转矩阵 R_y(theta)
    // Eigen 用 "<<" 逗号初始化器按行填入矩阵元素
    Matrix3d Ry;
    Ry <<  c, 0.0, s,
          0.0, 1.0, 0.0,
          -s, 0.0, c;

    // 机体系推力 (0, 0, thrust) 左乘 Ry 变换到世界系，得到 (T*sin(theta), 0, T*cos(theta))
    // 再加上世界系重力加速度 (0, 0, -9.81)（因 m=1，力数值等于加速度）
    return Ry * Vector3d(0.0, 0.0, thrust) + Vector3d(0.0, 0.0, -9.81);
}

int main() {
    double mg = 9.81;

    // 情形 1：水平悬停 theta = 0，推力 = mg -> ax = 0, az = 0
    Vector3d a0 = world_accel(0.0, mg);

    // 情形 2：前倾俯仰 theta = 30° (pi/6)，推力仍维持 mg：
    //   向前加速度 ax = mg*sin(30°) = 4.905 m/s^2
    //   竖直加速度 az = mg*cos(30°) - mg ≈ -1.314 m/s^2（推力没加大时会边前飞边掉高）
    Vector3d a1 = world_accel(M_PI / 6.0, mg);

    std::cout << a0.x() << " " << a0.z() << "\n";
    std::cout << a1.x() << " " << a1.z() << "\n";
    return 0;
}
