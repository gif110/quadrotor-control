// 第 2 项：增益调度推力 + 定深 P / PD 控制（Python three_zone_gain_schedule.py -> C++17）
//   A) thrust = mg*(1-s)
//   B) 再加 kp*(z_target - z), kp=20, z_target=-0.4（纯 P 振荡）
//   C) 小改动：再加阻尼 -kd*vz，kp=5, kd=4 调稳停在 -0.40
#include <algorithm>
#include <cmath>
#include <functional>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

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

using ThrustFn = std::function<double(double, double, double)>;

std::vector<Row> simulate(const ThrustFn& thrust_fn, double z = 0.30, double vz = -0.5,
                          double dt = 0.001, double T = 4.0) {
    double t = 0.0;
    std::vector<Row> rows;
    while (t <= T + 1e-12) {
        if (std::abs(t * 2.0 - std::round(t * 2.0)) < dt) {
            rows.push_back({std::round(t * 10.0) / 10.0, z, vz, zone(z)});
        }
        double s = submerged_fraction(z);
        vz += accel(z, vz, thrust_fn(z, vz, s)) * dt;
        z += vz * dt;
        t += dt;
    }
    return rows;
}

void print_rows(const std::vector<Row>& rows) {
    for (const auto& r : rows) {
        std::cout << "  (" << std::fixed << std::setprecision(1) << r.t << ", "
                  << std::setprecision(3) << r.z << ", " << r.vz << ", '" << r.zn << "')\n";
    }
}

int main() {
    std::cout << "A 增益调度 thrust=mg*(1-s):\n";
    print_rows(simulate([](double /*z*/, double /*vz*/, double s) {
        return m * g * (1.0 - s);
    }));

    std::cout << "B 增益调度 + 定深P kp=20 目标z=-0.4 (推力不许为负):\n";
    print_rows(simulate([](double z, double /*vz*/, double s) {
        return std::max(0.0, m * g * (1.0 - s) + 20.0 * (-0.4 - z));
    }));

    std::cout << "C 增益调度 + 定深PD kp=5 kd=4 目标z=-0.4 (加阻尼调稳):\n";
    print_rows(simulate([](double z, double vz, double s) {
        return std::max(0.0, m * g * (1.0 - s) + 5.0 * (-0.4 - z) - 4.0 * vz);
    }, 0.30, -0.5, 0.001, 6.0));

    return 0;
}
