// 第 5 项：定深 PD 的稳态误差 + 积分项 I（Python depth_pid.py -> C++17）
// 场景：机体挂了载荷，多出恒定向下扰动力 -1.5 N（浮力仍为中性）
//       初始已在水下 z=-0.2，目标深度 z=-0.4
//   A) 纯 PD：稳态时 vz=0，只能靠留出静差 e = 1.5/kp = 0.30 m 来顶住载荷 -> 停在 -0.70
//   B) PID ：积分项把误差持续累积，自动攒出 +1.5 N 抵消载荷 -> 回到 -0.40

#include <algorithm> // std::clamp, std::max
#include <cmath>     // std::abs, std::round
#include <iomanip>   // std::setw, std::fixed, std::setprecision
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
constexpr double DISTURBANCE = -1.5; // 载荷带来的未知恒定向下外力 (N)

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
    int t;         // 采样时间 (s)
    double z;      // 当前深度 (m)
    double vz;     // 竖直速度 (m/s)
    double i_term; // 积分项实际输出的推力大小 ki * ∫e dt (N)
};

// 定深 PID 仿真：通过开关 ki（0 vs 2）对比 PD 与 PID 的稳态表现
std::vector<Row> simulate(double kp = 5.0, double kd = 4.0, double ki = 0.0,
                          double z = -0.2, double vz = 0.0,
                          double dt = 0.001, double T = 10.0) {
    double t = 0.0;
    double integral = 0.0; // 误差时间积分累加器 ∫e(t)dt
    int step = 0;          // 步数计数器（每 1000 步 = 1.0 秒）
    std::vector<Row> rows;

    while (t <= T + 1e-12) {
        if (step % 1000 == 0) { // 每隔 1 秒记录一次状态和积分项输出
            // static_cast<int> 是 C++ 规范的显式类型转换（替代 C 的 (int)）
            rows.push_back({static_cast<int>(std::round(t)), z, vz, ki * integral});
        }
        step++;

        double e = -0.4 - z;       // 深度误差 = 目标深度 - 当前深度
        integral += e * dt;        // 离散积分：矩形法累加当前步的误差面积
        double s = submerged_fraction(z);

        // PID 控制律 = 增益调度前馈 + 比例项 P + 微分阻尼项 D + 积分项 I（单向桨下限截断为 0）
        double thrust = std::max(0.0, m * g * (1.0 - s) + kp * e - kd * vz + ki * integral);

        // 把恒定载荷扰动 DISTURBANCE (-1.5 N) 叠加到净推力上，再积分更新速度和位置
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
    print_rows(simulate(5.0, 4.0, 0.0)); // ki=0 -> 纯 PD，最终停在 -0.700

    std::cout << "B 定深 PID kp=5 kd=4 ki=2:\n";
    print_rows(simulate(5.0, 4.0, 2.0)); // ki=2 -> PID，积分项攒到 ~1.5 N，回到 -0.400

    return 0;
}
