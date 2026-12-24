#include <cassert>
#include <cmath>
#include <iostream>
#include "vec3.h"

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

int main() {
  Vec3 a;                       // 默认构造
  assert(near(a.x, 0) && near(a.y, 0) && near(a.z, 0));
  Vec3 b(1, 2, 3), c(4, 5, 6);
  Vec3 d = b + c;               // 加法
  assert(near(d.x, 5) && near(d.y, 7) && near(d.z, 9));
  assert(near(b.dot(c), 32));   // 1*4+2*5+3*6
  assert(near(Vec3(3, 4, 0).norm(), 5));
  assert(near(Vec3(0, 0, 0).norm(), 0));
  std::cout << "all tests passed" << std::endl;
  return 0;
}

