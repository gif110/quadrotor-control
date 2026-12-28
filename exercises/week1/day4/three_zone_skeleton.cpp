// 第 3 项：把三区 accel 填进 struct
// 编译: g++ -std=c++17 three_zone_skeleton.cpp -o tz && ./tz
// 验收输出应为:  0 0.5 1   然后   0 6.54
#include <algorithm>   // std::clamp
#include <cmath>       // std::abs
#include <iostream>

struct ThreeZone {
    double m = 1.0, H = 0.20, V = 0.001, rho = 1000.0, g = 9.81;
    double added_full = 0.5, c_air = 0.02, c_water = 2.0;

    double submerged(double z) const {
        return std::clamp((H / 2.0 - z) / H, 0.0, 1.0);
    }

    double accel(double z, double vz, double thrust) const {
        double s = submerged(z);
        double buoyancy = rho * g * V * s;
        double drag_c = (1.0 - s) * c_air + s * c_water;
        double drag = -drag_c * vz * std::abs(vz);
        double m_eff = m + added_full * s;
        return (thrust + buoyancy - m * g + drag) / m_eff;
    }
};

int main() {
    ThreeZone tz;
    std::cout << tz.submerged(0.3) << " " << tz.submerged(0) << " " << tz.submerged(-0.3) << "\n";
    std::cout << tz.accel(0.3, 0, 9.81) << " " << tz.accel(-0.3, 0, 9.81) << "\n";
    return 0;
}
