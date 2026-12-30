// 第 1 项：三区动力学 1D 教学模型（Python three_zone_1d.py -> C++17）
// 约定：z 向上为正，水面 z=0，机体高度 H
//   空中区   z >=  H/2     完全在空气里（浸没比例 s = 0）
//   过渡区  -H/2 < z < H/2 半入水（s 从 0 线性变到 1）
//   水下区   z <= -H/2     完全浸没（s = 1）

#include <algorithm> // std::clamp（限幅函数）
#include <cassert>   // assert（单元测试断言，条件为假时直接报错退出）
#include <cmath>     // std::abs, std::round
#include <iomanip>   // std::setw, std::setprecision, std::fixed（控制对齐与小数位）
#include <iostream>  // std::cout
#include <string>    // std::string（C++ 字符串，类似 Python str）
#include <vector>    // std::vector（C++ 自动扩容动态数组，类似 Python list）

// constexpr 表示“编译期常量”，类似 C 的 #define，但带类型检查、更安全
constexpr double g = 9.81;              // 重力加速度 (m/s^2)
constexpr double m = 1.0;               // 机体质量 (kg)
constexpr double H = 0.20;              // 机体高度 (m)
constexpr double V = 0.001;             // 排水体积 (m^3)，全浸没浮力 = rho*g*V = 9.81 N（中性浮力）
constexpr double rho_water = 1000.0;    // 水密度 (kg/m^3)
constexpr double added_mass_full = 0.5; // 全浸没时的附加质量 (kg)：在水中加速要连带推开周围的水
constexpr double c_air = 0.02;          // 空气二次阻力系数
constexpr double c_water = 2.0;         // 水下二次阻力系数（比空气大两个数量级）

// 计算浸没比例 s ∈ [0, 1]
// std::clamp(x, 0.0, 1.0) 把 x 截断在 [0, 1] 之间，等价于 Python 的 min(1.0, max(0.0, x))
double submerged_fraction(double z) {
    return std::clamp((H / 2.0 - z) / H, 0.0, 1.0);
}

// 判断当前质心高度 z 处于哪个区域
std::string zone(double z) {
    if (z >= H / 2.0) return "air";
    if (z <= -H / 2.0) return "water";
    return "transition";
}

// 1D 竖直方向动力学方程（牛顿第二定律：a = F_合 / m_eff）
double accel(double z, double vz, double thrust) {
    double s = submerged_fraction(z);                  // 当前浸没比例
    double buoyancy = rho_water * g * V * s;           // 浮力（方向向上，随 s 线性增大）
    double drag_c = (1.0 - s) * c_air + s * c_water;   // 阻力系数在空气和水之间按 s 线性插值
    double drag = -drag_c * vz * std::abs(vz);         // 二次阻力：用 vz*|vz| 保证永远与速度反向
    double m_eff = m + added_mass_full * s;            // 等效质量 = 机体质量 + 附加质量
    return (thrust + buoyancy - m * g + drag) / m_eff; // 合外力除以等效质量 = 竖直加速度
}

// 定义一个结构体，用来打包保存某一个采样时刻的状态（相当于 Python 里的元组）
struct Row {
    double t;       // 时间 (s)
    double z;       // 高度 (m)
    double vz;      // 竖直速度 (m/s)
    std::string zn; // 所在区域名
    double s;       // 浸没比例
};

// 前向欧拉数值仿真：给定恒定推力 thrust，以步长 dt=1ms 积分到总时长 T
// 参数后面的 "= 0.30" 是 C++ 默认参数语法：调用时可省略不传
std::vector<Row> simulate(double thrust, double z0 = 0.30, double vz0 = -0.5,
                          double dt = 0.001, double T = 3.0) {
    double z = z0, vz = vz0, t = 0.0;
    std::vector<Row> rows; // 动态数组，用来存放每隔 0.5s 记录的一行结果
    while (t <= T + 1e-12) {
        // 每隔 0.5 s（即 t*2 接近整数时）采样记录一行
        if (std::abs(t * 2.0 - std::round(t * 2.0)) < dt) {
            rows.push_back({std::round(t * 10.0) / 10.0, z, vz, zone(z), submerged_fraction(z)});
        }
        // 前向欧拉更新：先用当前加速度更新速度，再用新速度更新位置
        vz += accel(z, vz, thrust) * dt;
        z += vz * dt;
        t += dt;
    }
    return rows;
}

int main() {
    // 1. 单元测试断言：先验证空中/水面/水下三个极端点，确保公式符号没写反
    assert(submerged_fraction(0.30) == 0.0);
    assert(submerged_fraction(0.0) == 0.5);
    assert(submerged_fraction(-0.30) == 1.0);
    // 空中推力=mg 时合力为 0；水下同推力+中性浮力 -> 合力=mg -> 向上加速 > 6 m/s^2
    assert(std::abs(accel(0.30, 0.0, m * g)) < 1e-9);
    assert(accel(-0.30, 0.0, m * g) > 6.0);

    std::cout << "checks ok\n";
    std::cout << "场景：推力恒 = mg（空中悬停值），从 z=0.30 以 -0.5 m/s 下落入水\n";
    // setw 设置列宽，std::left/right 设置左/右对齐（类似 C 的 printf("%5s", ...)）
    std::cout << std::setw(5) << "t/s" << " " << std::setw(7) << "z/m" << " "
              << std::setw(7) << "vz" << "  " << std::left << std::setw(11) << "zone"
              << std::right << " s\n";

    // 2. 范围 for 循环：遍历 simulate 返回的每一行记录（const auto& 表示只读引用、避免拷贝）
    for (const auto& r : simulate(m * g)) {
        std::cout << std::fixed << std::setprecision(1) << std::setw(5) << r.t << " "
                  << std::setprecision(3) << std::setw(7) << r.z << " "
                  << std::setw(7) << r.vz << "  "
                  << std::left << std::setw(11) << r.zn << std::right << " "
                  << std::setprecision(2) << r.s << "\n";
    }
    return 0;
}
