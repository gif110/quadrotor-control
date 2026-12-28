// 三区动力学 1D 教学模型（只看竖直方向，先把原理跑通）
//
// 约定：z 向上为正，水面 z=0，机体高度 H。
//   空中区   z >=  H/2      完全在空气里
//   过渡区  -H/2 < z < H/2  半入水，浸没比例 s 从 0 线性变到 1
//   水下区   z <= -H/2      完全浸没
// 这正是 Low-Cost MHAUV (arXiv:2507.03869) 的三区划分方式；
// 下面的力是教学简化版（浮力/附加质量/阻力都随 s 缩放），不是论文原式。

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

constexpr double g = 9.81;
constexpr double m = 1.0;               // 机体质量 kg
constexpr double H = 0.20;              // 机体高度 m
constexpr double V = 0.001;             // 排水体积 m^3 -> 全浸没浮力 = 1000*9.81*0.001 = 9.81 N，恰好中性浮力
constexpr double rho_water = 1000.0;
constexpr double added_mass_full = 0.5; // 全浸没附加质量 kg（教学示意值）
constexpr double c_air = 0.02;          // 空气二次阻力系数（示意值）
constexpr double c_water = 2.0;         // 水下二次阻力系数，水里大两个数量级（示意值）

struct SimRow {
    double t;
    double z;
    double vz;
    std::string zone_name;
    double s;
};

// 浸没比例 s：空中 0，过渡区线性，水下 1。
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
    double m_eff = m + added_mass_full * s; // 附加质量：推水等于多带一份质量
    return (thrust + buoyancy - m * g + drag) / m_eff;
}

std::vector<SimRow> simulate(double thrust,
                             double z0 = 0.30,
                             double vz0 = -0.5,
                             double dt = 0.001,
                             double T = 3.0) {
    double z = z0;
    double vz = vz0;
    double t = 0.0;
    std::vector<SimRow> rows;

    while (t <= T + 1e-9) {
        if (std::abs(t * 2.0 - std::round(t * 2.0)) < dt) { // 每 0.5 s 记一行
            rows.push_back({std::round(t * 10.0) / 10.0, z, vz, zone(z), submerged_fraction(z)});
        }
        vz += accel(z, vz, thrust) * dt;
        z += vz * dt;
        t += dt;
    }
    return rows;
}

int main() {
    // 先验三个极端情形，再看全过程
    assert(submerged_fraction(0.30) == 0.0);
    assert(std::abs(submerged_fraction(0.0) - 0.5) < 1e-12);
    assert(submerged_fraction(-0.30) == 1.0);
    // 空中悬停推力 = mg 时加速度约 0；水下同推力 + 中性浮力 -> 向上加速（浮力白送一份 mg）
    assert(std::abs(accel(0.30, 0.0, m * g)) < 1e-9);
    assert(accel(-0.30, 0.0, m * g) > 6.0);

    std::cout << "checks ok\n";
    std::cout << "场景：推力恒 = mg（空中悬停值），从 z=0.30 以 -0.5 m/s 下落入水\n";
    std::cout << std::setw(5) << "t/s" << " "
              << std::setw(7) << "z/m" << " "
              << std::setw(7) << "vz" << "  "
              << std::left << std::setw(11) << "zone" << " "
              << "s\n";

    std::cout << std::fixed;
    for (const auto& r : simulate(m * g)) {
        std::cout << std::right
                  << std::setw(5) << std::setprecision(1) << r.t << " "
                  << std::setw(7) << std::setprecision(3) << r.z << " "
                  << std::setw(7) << std::setprecision(3) << r.vz << "  "
                  << std::left << std::setw(11) << r.zone_name << " "
                  << std::right << std::setprecision(2) << r.s << "\n";
    }
    return 0;
}
