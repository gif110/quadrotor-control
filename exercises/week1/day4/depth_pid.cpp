// 第 5 项：定深 PD 的稳态误差 + 积分项（Python depth_pid.py -> C++17）
// 场景：挂了载荷，多出恒定向下力 1.5 N，已在水下 z=-0.2，目标 z=-0.4
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

constexpr double g = 9.81;
constexpr double m = 1.0;
constexpr double H = 0.20;
constexpr double V = 0.001;
constexpr double rho_water = 1000.0;
constexpr double added_mass_full = 0.5;
constexpr double c_air = 0.02;
constexpr double c_water = 2.0;
constexpr double DISTURBANCE = -1.5; // 载荷多出的恒定向下力, N

double submerged_fraction(double z) {
    return std::clamp((H / 2.0 - z) / H, 0.0, 1.0);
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
    int t;
    double z;
    double vz;
    double i_term;
};

std::vector<Row> simulate(double kp = 5.0, double kd = 4.0, double ki = 0.0,
                          double z = -0.2, double vz = 0.0,
                          double dt = 0.001, double T = 10.0) {
    double t = 0.0, integral = 0.0;
    int step = 0;
    std::vector<Row> rows;
    while (t <= T + 1e-12) {
        if (step % 1000 == 0) {
            rows.push_back({static_cast<int>(std::round(t)), z, vz, ki * integral});
        }
        step++;
        double e = -0.4 - z;
        integral += e * dt;
        double s = submerged_fraction(z);
        double thrust = std::max(0.0, m * g * (1.0 - s) + kp * e - kd * vz + ki * integral);
        // accel 里推力先扣掉载荷的 1.5 N，等价于多一个恒定向下力
        vz += accel(z, vz, thrust + DISTURBANCE) * dt;
        z += vz * dt;
        t += dt;
    }
    return rows;
}

void print_rows(const std::vector<Row>& rows) {
    for (const auto& r : rows) {
        std::cout << "  (" << std::setw(2) << r.t << ", "
                  << std::fixed << std::setprecision(3) << r.z << ", "
                  << r.vz << ", " << r.i_term << ")\n";
    }
}

int main() {
    std::cout << "A 定深 PD kp=5 kd=4, 载荷 -1.5N:  t, z, vz, 积分项\n";
    print_rows(simulate(5.0, 4.0, 0.0));

    std::cout << "B 定深 PID kp=5 kd=4 ki=2:\n";
    print_rows(simulate(5.0, 4.0, 2.0));

    return 0;
}
