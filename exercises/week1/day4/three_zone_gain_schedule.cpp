// 第 2 项：增益调度推力 + 定深 P / PD 控制（Python three_zone_gain_schedule.py -> C++17）
// 对比三种控制律：
//   A) 仅增益调度前馈：thrust = mg*(1-s)          -> 能入水但停不住（缓沉）
//   B) 前馈 + 纯 P 定深：+ kp*(z_target - z)      -> 只有刚度没有阻尼（来回振荡）
//   C) 前馈 + PD 定深：  + kp*(z_target - z) - kd*vz -> 加阻尼耗散动能，平稳停在 -0.40

#include <algorithm>  // std::clamp, std::max
#include <cmath>      // std::abs, std::round
#include <functional> // std::function（用来把函数/Lambda 当作参数传递）
#include <iomanip>    // std::fixed, std::setprecision
#include <iostream>
#include <string>
#include <vector>

// 物理参数（与 three_zone_1d.cpp 完全一致）
constexpr double g = 9.81;
constexpr double m = 1.0;
constexpr double H = 0.20;
constexpr double V = 0.001;
constexpr double rho_water = 1000.0;
constexpr double added_mass_full = 0.5;
constexpr double c_air = 0.02;
constexpr double c_water = 2.0;

double submerged_fraction(double z) {
    return std::clamp((H / 2.0 - z) / H, 0.0, 1.0);
}

std::string zone(double z) {
    if (z >= H / 2.0) return "air";
    if (z <= -H / 2.0) return "water";
    return "transition";
}

double accel(double z, double vz, double thrust) {
    double s = submerged_fraction(z);
    double buoyancy = rho_water * g * V * s;
    double drag_c = (1.0 - s) * c_air + s * c_water;
    double drag = -drag_c * vz * std::abs(vz);
    double m_eff = m + added_mass_full * s;
    return (thrust + buoyancy - m * g + drag) / m_eff;
}

struct Row {
    double t;
    double z;
    double vz;
    std::string zn;
};

// 类型别名：ThrustFn 表示“接收 (z, vz, s) 三个 double、返回推力 double 的函数”
// 类似 C 的函数指针，但能直接接收 C++ Lambda 表达式
using ThrustFn = std::function<double(double, double, double)>;

// 通用仿真器：把不同的控制律 thrust_fn 传进来即可复用同一套欧拉积分逻辑
std::vector<Row> simulate(const ThrustFn& thrust_fn, double z = 0.30, double vz = -0.5,
                          double dt = 0.001, double T = 4.0) {
    double t = 0.0;
    std::vector<Row> rows;
    while (t <= T + 1e-12) {
        if (std::abs(t * 2.0 - std::round(t * 2.0)) < dt) { // 每 0.5 s 记录一行
            rows.push_back({std::round(t * 10.0) / 10.0, z, vz, zone(z)});
        }
        double s = submerged_fraction(z);
        // 调用外部传入的控制律，算出当前步的推力指令
        vz += accel(z, vz, thrust_fn(z, vz, s)) * dt;
        z += vz * dt;
        t += dt;
    }
    return rows;
}

// 辅助打印函数：const 引用传参避免拷贝整个 vector
void print_rows(const std::vector<Row>& rows) {
    for (const auto& r : rows) {
        std::cout << "  (" << std::fixed << std::setprecision(1) << r.t << ", "
                  << std::setprecision(3) << r.z << ", " << r.vz << ", '" << r.zn << "')\n";
    }
}

int main() {
    // [](double z, double vz, double s) { ... } 是 C++ Lambda 匿名函数（等价于 Python 的 lambda）
    // 参数名被注释成 /*z*/ 是为了告诉编译器“我故意没用到它”，避免 -Wextra 报未使用参数警告

    std::cout << "A 增益调度 thrust=mg*(1-s):\n";
    // 物理含义：随着浸没比例 s 从 0 变到 1，浮力自动接管重力，推力线性减到 0
    print_rows(simulate([](double /*z*/, double /*vz*/, double s) {
        return m * g * (1.0 - s);
    }));

    std::cout << "B 增益调度 + 定深P kp=20 目标z=-0.4 (推力不许为负):\n";
    // std::max(0.0, ...) 模拟普通单向桨叶无法反转产生负推力
    // 纯比例项 kp*(z_target - z) 相当于弹簧刚度，缺少阻尼导致在 -0.4 上下振荡
    print_rows(simulate([](double z, double /*vz*/, double s) {
        return std::max(0.0, m * g * (1.0 - s) + 20.0 * (-0.4 - z));
    }));

    std::cout << "C 增益调度 + 定深PD kp=5 kd=4 目标z=-0.4 (加阻尼调稳):\n";
    // 减去 kd*vz 相当于人为增加粘滞阻尼（刹车），耗散速度能量、消除振荡
    print_rows(simulate([](double z, double vz, double s) {
        return std::max(0.0, m * g * (1.0 - s) + 5.0 * (-0.4 - z) - 4.0 * vz);
    }, 0.30, -0.5, 0.001, 6.0));

    return 0;
}
