// 第 3 项：把三区动力学封装进 C++ struct（面向对象封装练习）
// 编译: g++ -std=c++17 three_zone_skeleton.cpp -o tz && ./tz
// 验收输出应为:  0 0.5 1   然后   0 6.54

#include <algorithm> // std::clamp
#include <cmath>     // std::abs
#include <iostream>

// 在 C++ 中，struct 和 class 几乎完全一样，唯一区别是 struct 成员默认 public
// 把物理参数和计算函数打包进结构体，以后可以同时创建多架不同参数的飞机对象
struct ThreeZone {
    // 成员变量带类内默认初始值（C++11 起支持，声明对象时自动按这些值初始化）
    double m = 1.0, H = 0.20, V = 0.001, rho = 1000.0, g = 9.81;
    double added_full = 0.5, c_air = 0.02, c_water = 2.0;

    // 末尾的 const 表示该成员函数只读，不会修改对象里的任何物理参数
    // 计算浸没比例 s ∈ [0, 1]：空中 0，水面 z=0 时 0.5，完全水下 1
    double submerged(double z) const {
        return std::clamp((H / 2.0 - z) / H, 0.0, 1.0);
    }

    // 根据当前高度 z、速度 vz、推力 thrust 计算竖直加速度
    double accel(double z, double vz, double thrust) const {
        double s = submerged(z);                         // 浸没比例
        double buoyancy = rho * g * V * s;               // 浮力（全浸没时 = 9.81 N）
        double drag_c = (1.0 - s) * c_air + s * c_water; // 按 s 线性插值的二次阻力系数
        double drag = -drag_c * vz * std::abs(vz);       // 二次流体阻力（始终与速度反向）
        double m_eff = m + added_full * s;               // 含附加质量的等效质量
        return (thrust + buoyancy - m * g + drag) / m_eff;
    }
};

int main() {
    ThreeZone tz; // 使用默认参数创建一个三区动力学模型对象
    // 验证三个典型高度的浸没比例：空中 0.3 -> 0，水面 0 -> 0.5，水下 -0.3 -> 1
    std::cout << tz.submerged(0.3) << " " << tz.submerged(0) << " " << tz.submerged(-0.3) << "\n";
    // 验证推力 = mg (9.81 N) 且静止时：空中加速度 = 0；水下因额外浮力向上加速 = 9.81/1.5 = 6.54
    std::cout << tz.accel(0.3, 0, 9.81) << " " << tz.accel(-0.3, 0, 9.81) << "\n";
    return 0;
}
