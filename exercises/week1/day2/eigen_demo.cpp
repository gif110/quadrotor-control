#include <Eigen/Dense>
#include <iostream>
using namespace std;
using namespace Eigen;

int main() {
    Vector3d v(1, 1, 0);
    Matrix3d R;
    R << 0, -1, 0,
         1,  0, 0,
         0,  0, 1;

    Vector3d v2 = R * v;
    cout << "v rotated = " << v2.transpose() << endl;
    cout << "R^T * R = " << endl << R.transpose() * R << endl;
    cout << "det(R) = " << R.determinant() << endl;
    cout << "|v| = " << v.norm() << ", |v2| = " << v2.norm() << endl;
    return 0;
}
