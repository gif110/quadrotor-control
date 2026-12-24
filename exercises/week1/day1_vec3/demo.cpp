// 引入 C++ 标准输入输出流头文件（类似 C 语言的 <stdio.h>，用于使用 std::cout 打印）
#include <iostream>

// 引入自定义头文件 vec3.h（双引号表示优先在当前目录查找，里面定义了三维向量类 Vec3）
#include "vec3.h"

int main() {
    // 1. 调用三参构造函数 Vec3(double, double, double) 创建两个三维向量对象
    //    a = (1, 2, 3)，b = (4, 5, 6)
    Vec3 a(1, 2, 3), b(4, 5, 6);

    // 2. 向量减法：调用 b.operator-(a)，返回新向量 (4-1, 5-2, 6-3) = (3, 3, 3)
    //    不会修改原对象 a 和 b 的值
    Vec3 d = b - a;

    // 3. 向量标量乘法：调用 a.operator*(2)，将向量每个分量放大 2 倍 -> (2, 4, 6)
    //    注意：目前只定义了成员函数 Vec3 * double，所以要写成 a * 2（不能写成 2 * a）
    Vec3 e = a * 2;

    // 4. 构造右手坐标系中 x 轴和 y 轴的单位基向量：ex = (1,0,0), ey = (0,1,0)
    Vec3 ex(1, 0, 0), ey(0, 1, 0);

    // 5. 向量叉乘：调用成员函数 ex.cross(ey)
    //    按右手定则，x 轴单位向量叉乘 y 轴单位向量应得到 z 轴单位向量 ez = (0, 0, 1)
    Vec3 ez = ex.cross(ey);

    // 6. 使用 std::cout 打印结果：
    //    << 是流输出运算符，可以链式拼接字符串和对象的 public 成员变量（.x / .y / .z）
    std::cout << "b-a = (" << d.x << "," << d.y << "," << d.z << ")\n";
    std::cout << "a*2 = (" << e.x << "," << e.y << "," << e.z << ")\n";
    std::cout << "ex cross ey = (" << ez.x << "," << ez.y << "," << ez.z << ")\n";

    // 返回 0 表示程序正常结束
    return 0;
}
