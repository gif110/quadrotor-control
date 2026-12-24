#pragma once

#include <cmath>

class Vec3 {
 public:
  double x;
  double y;
  double z;

  // 默认构造函数：三个分量初始化为 0.成员初始化列表
  Vec3() : x(0.0), y(0.0), z(0.0) {}

  // 三参构造函数
  Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

  // 向量加法：返回新 Vec3，不修改自身和 other
  Vec3 operator+(const Vec3& other) const {
    return Vec3(x + other.x, y + other.y, z + other.z);
  }
  Vec3 operator-(const Vec3& other) const {
    return Vec3(x - other.x, y - other.y, z - other.z);
  }
  // 点乘：返回 double
  double dot(const Vec3& other) const {
    return x * other.x + y * other.y + z * other.z;
  }
  Vec3 operator*(double s) const {
    return Vec3(x * s, y * s, z * s);
  }

  Vec3 cross(const Vec3& other) const {
    return Vec3(y * other.z - z * other.y,
                z * other.x - x * other.z,
                x * other.y - y * other.x);
}

  // 模长：复用 dot(*this) 再开方
  double norm() const {
    return std::sqrt(dot(*this));
  }
};