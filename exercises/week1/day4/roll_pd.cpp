// 第 6 项：姿态 PD（1D 横滚）（Python roll_pd.py -> C++17）
// phi = 横滚角 (rad), omega = 角速度, I = 转动惯量, tau = 分配器给的横滚力矩
//   phi'' = tau / I,   tau = kp*(0 - phi) - kd*omega
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

constexpr double I_roll = 0.02; // kg·m^2, 教学示意值

struct Row {
    double t;
    double phi;
    double omega;
};

std::vector<Row> simulate(double kp = 0.8, double kd = 0.05,
                          double phi = 0.3, double omega = 0.0,
                          double dt = 0.001, double T = 3.0) {
    double t = 0.0;
    std::vector<Row> rows;
    while (t <= T + 1e-12) {
        if (std::abs(t * 4.0 - std::round(t * 4.0)) < dt) { // 每 0.25 s 记一行
            rows.push_back({std::round(t * 100.0) / 100.0, phi, omega});
        }
        double tau = kp * (0.0 - phi) - kd * omega;
        omega += (tau / I_roll) * dt;
        phi += omega * dt;
        t += dt;
    }
    return rows;
}

void print_rows(const std::vector<Row>& rows) {
    for (const auto& r : rows) {
        std::cout << "  (" << std::fixed << std::setprecision(2) << r.t << ", "
                  << std::setprecision(3) << r.phi << ", " << r.omega << ")\n";
    }
}

int main() {
    std::cout << "A kp=0.8 kd=0.05 (阻尼小):  t, phi, omega\n";
    print_rows(simulate(0.8, 0.05));

    std::cout << "B kp=0.8 kd=0.25 (阻尼大):\n";
    print_rows(simulate(0.8, 0.25));

    return 0;
}
