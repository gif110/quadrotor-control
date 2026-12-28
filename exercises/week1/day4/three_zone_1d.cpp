// 第 1 项：三区动力学 1D 教学模型（Python three_zone_1d.py -> C++17）
// 约定：z 向上为正，水面 z=0，机体高度 H
//   空中区   z >=  H/2     完全在空气里
//   过渡区  -H/2 < z < H/2 半入水，浸没比例 s 从 0 线性变到 1
//   水下区   z <= -H/2     完全浸没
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
constexpr double V = 0.001;             // 排水体积 m^3 -> 全浸没浮力 = 9.81 N（中性浮力）
constexpr double rho_water = 1000.0;
constexpr double added_mass_full = 0.5; // 全浸没附加质量 kg（教学示意值）
constexpr double c_air = 0.02;
constexpr double c_water = 2.0;         // 二次阻力系数，水里大两个数量级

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

struct Row {
    double t;
    double z;
    double vz;
    std::string zn;
    double s;
};

std::vector<Row> simulate(double thrust, double z0 = 0.30, double vz0 = -0.5,
                          double dt = 0.001, double T = 3.0) {
    double z = z0, vz = vz0, t = 0.0;
    std::vector<Row> rows;
    while (t <= T + 1e-12) {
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
    assert(submerged_fraction(0.0) == 0.5);
    assert(submerged_fraction(-0.30) == 1.0);
    assert(std::abs(accel(0.30, 0.0, m * g)) < 1e-9);
    assert(accel(-0.30, 0.0, m * g) > 6.0);

    std::cout << "checks ok\n";
    std::cout << "场景：推力恒 = mg（空中悬停值），从 z=0.30 以 -0.5 m/s 下落入水\n";
    std::cout << std::setw(5) << "t/s" << " " << std::setw(7) << "z/m" << " "
              << std::setw(7) << "vz" << "  " << std::left << std::setw(11) << "zone"
              << std::right << " s\n";

    for (const auto& r : simulate(m * g)) {
        std::cout << std::fixed << std::setprecision(1) << std::setw(5) << r.t << " "
                  << std::setprecision(3) << std::setw(7) << r.z << " "
                  << std::setw(7) << r.vz << "  "
                  << std::left << std::setw(11) << r.zn << std::right << " "
                  << std::setprecision(2) << r.s << "\n";
    }
    return 0;
}
