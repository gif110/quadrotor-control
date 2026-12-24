#include <iostream>
#include "vec3.h"

int main() {
    Vec3 a(1,2,3), b(4,5,6);
    Vec3 d = b - a;
    Vec3 e = a * 2;
    Vec3 ex(1,0,0), ey(0,1,0);
    Vec3 ez = ex.cross(ey);
    std::cout << "b-a = (" << d.x << "," << d.y << "," << d.z << ")\n";
    std::cout << "a*2 = (" << e.x << "," << e.y << "," << e.z << ")\n";
    std::cout << "ex cross ey = (" << ez.x << "," << ez.y << "," << ez.z << ")\n";
    return 0;
}
