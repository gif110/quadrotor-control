#include <iostream>
using namespace std;

int main() {
    double kf = 1.0e-5;
    double km = 2.0e-7;
    double L  = 0.15;

    // double w[4] = {500, 500, 500, 500};
    double w[4] = {550, 500, 550, 500};
    double f[4];
    for (int i = 0; i < 4; i++) f[i] = kf * w[i] * w[i];//每个电机推力 f = kf·w²

    //滚转/俯仰靠左右、前后推力差：左边推力大就向右滚（tau_x），后边推力大机头上仰（tau_y），L 是力臂。
    double thrust = f[0] + f[1] + f[2] + f[3];
    double tau_x  = L * (-f[0] - f[1] + f[2] + f[3]);
    double tau_y  = L * (-f[0] + f[1] + f[2] - f[3]);
    double tau_z  = km * (-w[0]*w[0] + w[1]*w[1] - w[2]*w[2] + w[3]*w[3]);
    // /偏航靠反扭矩差：1、3 逆时针，2、4 顺时针，对角一组加速，机身就往反方向转（tau_z）。

    cout << "thrust = " << thrust << " N" << endl;
    cout << "tau_x  = " << tau_x << endl;
    cout << "tau_y  = " << tau_y << endl;
    cout << "tau_z  = " << tau_z << endl;
    return 0;
}
