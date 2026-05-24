#ifndef IMU_SIMULATOR_H
#define IMU_SIMULATOR_H

#include <random>

// Imu sample struct, containing time, accelerometer, and gyro measurements.
struct ImuSample {
    // time of the measurement in seconds
    double t;
    // accel output in the body frame, in m/s^2
    double ax;
    double ay;
    double az;
    // gyro output in the body frame, in rad/s
    double gx;
    double gy;
    double gz;
};

class ImuSimulator {
public:
    ImuSimulator(double accelStdDevMps2 = 0.0,
                 double gyroStdDevRadps = 0.0,
                 double accelBiasXMps2 = 0.0,
                 double accelBiasYMps2 = 0.0,
                 double accelBiasZMps2 = 0.0,
                 double gyroBiasXRadps = 0.0,
                 double gyroBiasYRadps = 0.0,
                 double gyroBiasZRadps = 0.0);

    // Return one sample for a level, stationary IMU aligned with NED axes.
    ImuSample measureStationary(double timeSec);

private:
    double accelStdDevMps2_;
    double gyroStdDevRadps_;
    double accelBiasXMps2_;
    double accelBiasYMps2_;
    double accelBiasZMps2_;
    double gyroBiasXRadps_;
    double gyroBiasYRadps_;
    double gyroBiasZRadps_;
    std::mt19937 rng_;
    std::normal_distribution<double> standardNormal_;
};

#endif