#include "ImuSimulator.h"

#include <random>

namespace {
constexpr double kGravityMps2 = 9.80665;
}

ImuSimulator::ImuSimulator(double accelStdDevMps2,
                           double gyroStdDevRadps,
                           double accelBiasXMps2,
                           double accelBiasYMps2,
                           double accelBiasZMps2,
                           double gyroBiasXRadps,
                           double gyroBiasYRadps,
                           double gyroBiasZRadps)
    : accelStdDevMps2_(accelStdDevMps2),
      gyroStdDevRadps_(gyroStdDevRadps),
      accelBiasXMps2_(accelBiasXMps2),
      accelBiasYMps2_(accelBiasYMps2),
      accelBiasZMps2_(accelBiasZMps2),
      gyroBiasXRadps_(gyroBiasXRadps),
      gyroBiasYRadps_(gyroBiasYRadps),
      gyroBiasZRadps_(gyroBiasZRadps),
      rng_(std::random_device{}()),
      standardNormal_(0.0, 1.0) {}

ImuSample ImuSimulator::measureStationary(double timeSec) {
    // Body frame is assumed level and aligned with NED: x north, y east, z down.
    // A stationary accelerometer measures specific force, so z reads -gravity.
    return {
        timeSec,
        accelBiasXMps2_ + accelStdDevMps2_ * standardNormal_(rng_),
        accelBiasYMps2_ + accelStdDevMps2_ * standardNormal_(rng_),
        -kGravityMps2 + accelBiasZMps2_ + accelStdDevMps2_ * standardNormal_(rng_),
        gyroBiasXRadps_ + gyroStdDevRadps_ * standardNormal_(rng_),
        gyroBiasYRadps_ + gyroStdDevRadps_ * standardNormal_(rng_),
        gyroBiasZRadps_ + gyroStdDevRadps_ * standardNormal_(rng_)
    };
}
