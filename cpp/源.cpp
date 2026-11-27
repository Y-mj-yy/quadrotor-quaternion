#include <cmath>
#include <iostream>

using namespace std;

const double m = 1.5;
const double g = 9.81;
const double Jx = 0.020;
const double Jy = 0.025;
const double Jz = 0.040;
const double cT = 1.0e-5;
const double cM = 2.0e-7;
const double d = 0.25;
const double C_R = 1300;
const double omega_b = -130;
const double k_drag = 1.5;
const double pi = 3.141592653589793;

// x[0..2]位置 x, y, z        x[3..5]速度 vx, vy, vz        x[6..9]四元数 q0, q1, q2, q3         x[10..12]角速度 p, q, r
const int stateSize = 13;

void rigidbodyEquations(double x[], double thrust, double torque[], double dx[]);
void printState(double time, double x[]);

int main()
{
    //数字选工况
    //1悬停，2偏航，3向前飞，4向后飞，5向左飞，6向右飞，7斜向飞行，8向上飞，9向下飞
    int choice = 3;

    double phi = 0;
    double theta = 0;
    double verticalThrust = m * g;
    double yawThrust = 0;
    double tilt = 15 * pi / 180;
    if (choice == 2) {
        yawThrust = 0.08;
    } else if (choice == 3) {
        theta = -tilt;
    } else if (choice == 4) {
        theta = tilt;
    } else if (choice == 5) {
        phi = -tilt;
    } else if (choice == 6) {
        phi = tilt;
    } else if (choice == 7) {
        phi = tilt;
        theta = -tilt;
    } else if (choice == 8) {
        verticalThrust = 1.1 * m * g;
    } else if (choice == 9) {
        verticalThrust = 0.9 * m * g;
    }

    double x[stateSize] = {};
    x[2] = -2;
    x[6] = cos(phi / 2) * cos(theta / 2);
    x[7] = sin(phi / 2) * cos(theta / 2);
    x[8] = cos(phi / 2) * sin(theta / 2);
    x[9] = -sin(phi / 2) * sin(theta / 2);

    //油门，新加的
    double requiredThrust = verticalThrust / (cos(phi) * cos(theta));
    double singleThrust = requiredThrust / 4;
    double speed13 = sqrt((singleThrust + yawThrust) / cT);
    double speed24 = sqrt((singleThrust - yawThrust) / cT);
    double sigma13 = (speed13 - omega_b) / C_R;
    double sigma24 = (speed24 - omega_b) / C_R;
    double sigma[4] = {sigma13, sigma24, sigma13, sigma24};

    double rotorSpeed[4];
    double rotorThrust[4];
    double rotorTorque[4];
    double totalThrust = 0;
    for (int i = 0; i < 4; ++i) {
        rotorSpeed[i] = C_R * sigma[i] + omega_b;
        double speedSquared = rotorSpeed[i] * rotorSpeed[i];
        rotorThrust[i] = cT * speedSquared;
        rotorTorque[i] = cM * speedSquared;
        totalThrust = totalThrust + rotorThrust[i];
    }
    double torque[3];
    torque[0] = d * (rotorThrust[3] - rotorThrust[1]);
    torque[1] = d * (rotorThrust[0] - rotorThrust[2]);
    torque[2] = rotorTorque[0] - rotorTorque[1] + rotorTorque[2] - rotorTorque[3];

    // 输出表头，顺序与下面每一行的 17 个数对应。
    cout << "time_s,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,";
    cout << "quat_q0,quat_q1,quat_q2,quat_q3,body_p_rad_s,body_q_rad_s,body_r_rad_s,";
    cout << "roll_phi_deg,pitch_theta_deg,yaw_psi_deg\n";

    //RK4
    double dt = 0.02;
    int steps = 250;
    double temp[stateSize];
    double k1[stateSize], k2[stateSize], k3[stateSize], k4[stateSize];
    for (int step = 1; step <= steps; ++step) {
        rigidbodyEquations(x, totalThrust, torque, k1);
        for (int i = 0; i < stateSize; ++i) {
            temp[i] = x[i] + dt / 2 * k1[i];
        }
        rigidbodyEquations(temp, totalThrust, torque, k2);
        for (int i = 0; i < stateSize; ++i) {
            temp[i] = x[i] + dt / 2 * k2[i];
        }
        rigidbodyEquations(temp, totalThrust, torque, k3);
        for (int i = 0; i < stateSize; ++i) {
            temp[i] = x[i] + dt * k3[i];
        }
        rigidbodyEquations(temp, totalThrust, torque, k4);
        for (int i = 0; i < stateSize; ++i) {
            x[i] = x[i] + dt / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
        }

        printState(step * dt, x);
    }
    return 0;
}

void rigidbodyEquations(double x[], double thrust, double torque[], double dx[])
{
    double q0 = x[6];
    double q1 = x[7];
    double q2 = x[8];
    double q3 = x[9];
    double p = x[10];
    double q = x[11];
    double r = x[12];

    double R[3][3];
    R[0][0] = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
    R[0][1] = 2 * (q1 * q2 - q0 * q3);
    R[0][2] = 2 * (q1 * q3 + q0 * q2);
    R[1][0] = 2 * (q1 * q2 + q0 * q3);
    R[1][1] = q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3;
    R[1][2] = 2 * (q2 * q3 - q0 * q1);
    R[2][0] = 2 * (q1 * q3 - q0 * q2);
    R[2][1] = 2 * (q2 * q3 + q0 * q1);
    R[2][2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    //阻力
    double vxBody = R[0][0] * x[3] + R[1][0] * x[4] + R[2][0] * x[5];
    double vyBody = R[0][1] * x[3] + R[1][1] * x[4] + R[2][1] * x[5];
    double dragX = -k_drag * vxBody;
    double dragY = -k_drag * vyBody;
    double gravity[3] = {0, 0, g};
    for (int i = 0; i < 3; ++i) {
        double dragGround = R[i][0] * dragX + R[i][1] * dragY;
        dx[i] = x[3 + i];//位置导数=速度
        dx[3 + i] = gravity[i] - (thrust / m) * R[i][2] + dragGround / m;//加速度
    }

    //四元数导数
    dx[6] = 0.5 * (-q1 * p - q2 * q - q3 * r);
    dx[7] = 0.5 * ( q0 * p - q3 * q + q2 * r);
    dx[8] = 0.5 * ( q3 * p + q0 * q - q1 * r);
    dx[9] = 0.5 * (-q2 * p + q1 * q + q0 * r);

    //Ga=0，直接不写
    dx[10] = (torque[0] + (Jy - Jz) * q * r) / Jx;
    dx[11] = (torque[1] + (Jz - Jx) * p * r) / Jy;
    dx[12] = (torque[2] + (Jx - Jy) * p * q) / Jz;
}


void printState(double time, double x[])
{
    double q0 = x[6], q1 = x[7], q2 = x[8], q3 = x[9];
    double phi = atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2));
    double sinTheta = 2 * (q0 * q2 - q1 * q3);
    double theta = asin(sinTheta);
    double psi = atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3));

    cout << time;
    for (int i = 0; i < stateSize; ++i) {
        cout << ',' << x[i];
    }
    cout << ',' << phi * 180 / pi;
    cout << ',' << theta * 180 / pi;
    cout << ',' << psi * 180 / pi << '\n';
}
