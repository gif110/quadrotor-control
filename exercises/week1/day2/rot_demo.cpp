#include <iostream>
#include <cmath>

// 绕 z 轴转 180 度的旋转矩阵，写成 3 行 3 列的普通数组，先不用 Eigen
int main() {
    double R[3][3] = {{-1, 0, 0},
                      {0,  -1, 0},
                      {0,  0, 1}};

    // 1) 把向量 (1,0,0) 旋转：结果应该是 (0,1,0)，即 x 轴转到 y 轴
    double v[3] = {1, 0, 0};
    double w[3] = {0, 0, 0};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            w[i] += R[i][j] * v[j];
    std::cout << "R * (1,0,0) = (" << w[0] << ", " << w[1] << ", " << w[2] << ")\n";

    // 2) 算 R^T * R：正交矩阵的定义就是它等于单位矩阵 I
    std::cout << "R^T * R =\n";
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            double s = 0;
            for (int k = 0; k < 3; k++)
                s += R[k][i] * R[k][j];   // R^T 的第 i 行就是 R 的第 i 列
            std::cout << s << " ";
        }
        std::cout << "\n";
    }

    // 3) 长度不变：(3,4,0) 模长 5，旋转后还是 5
    double a[3] = {3, 4, 0};
    double b[3] = {0, 0, 0};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            b[i] += R[i][j] * a[j];
    double len_a = std::sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    double len_b = std::sqrt(b[0]*b[0] + b[1]*b[1] + b[2]*b[2]);
    std::cout << "R * (3,4,0) = (" << b[0] << ", " << b[1] << ", " << b[2] << ")\n";
    std::cout << "length before = " << len_a << ", after = " << len_b << "\n";
    return 0;
}
