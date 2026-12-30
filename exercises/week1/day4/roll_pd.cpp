// 第 6 项：姿态 PD（1D 横滚）（Python roll_pd.py -> C++17）
// 与定深 PD 是同一套二阶系统控制原理，只是把平动变量换成了转动变量：
//   z -> phi（横滚角 rad），vz -> omega（横滚角速度 rad/s），m -> I（转动惯量），F -> tau（力矩）
// 动力学方程：phi'' = tau / I_roll
// PD 控制律 ：tau = kp * (0 - phi) - kd * omega

#include <cmath>    // std::abs, std::round
#include <iomanip>  // std::fixed, std::setprecision
#include <iostream>
#include <vector>

constexpr double I_roll = 0.02; // 绕机身 x 轴的转动惯量 (kg·m^2，教学示意值)

struct Row {
    double t;     // 时间 (s)
    double phi;   // 横滚角 (rad)
    double omega; // 横滚角速度 (rad/s)
};

// 1D 横滚姿态 PD 仿真：初始倾斜 phi=0.3 rad（约 17°），目标回正到 0
std::vector<Row> simulate(double kp = 0.8, double kd = 0.05,
                          double phi = 0.3, double omega = 0.0,
                          double dt = 0.001, double T = 3.0) {
    double t = 0.0;
    std::vector<Row> rows;
    while (t <= T + 1e-12) {
        if (std::abs(t * 4.0 - std::round(t * 4.0)) < dt) { // 每 0.25 s 记录一行
            rows.push_back({std::round(t * 100.0) / 100.0, phi, omega});
        }
        // PD 力矩计算：kp*(0-phi) 把机身拉回水平，-kd*omega 提供旋转阻尼防止过冲
        double tau = kp * (0.0 - phi) - kd * omega;
        // 欧拉转动方程：角加速度 alpha = tau / I_roll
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
    // 欠阻尼：来回超调振荡（冲到 -0.159 rad），约 2 秒才收敛
    print_rows(simulate(0.8, 0.05));

    std::cout << "B kp=0.8 kd=0.25 (阻尼大):\n";
    // 接近临界阻尼：无超调，约 1 秒平滑归零
    print_rows(simulate(0.8, 0.25));

    return 0;
}
