#include "GpsSimulator.h"

#include <cmath>
#include <random>

namespace {
// WGS84 equatorial radius. Good enough for turning small local meter errors
// into latitude/longitude degree offsets for this simple simulator.
constexpr double kEarthRadiusM = 6378137.0;
constexpr double kPi = 3.14159265358979323846;

double degreesToRadians(double degrees) {
    return degrees * kPi / 180.0;
}

double radiansToDegrees(double radians) {
    return radians * 180.0 / kPi;
}
}

GpsSimulator::GpsSimulator(double horizontalPositionStdDevM,
                           double verticalPositionStdDevM,
                           double velocityStdDevMps)
    : horizontalPositionStdDevM_(horizontalPositionStdDevM),
      verticalPositionStdDevM_(verticalPositionStdDevM),
      velocityStdDevMps_(velocityStdDevMps),
      rng_(std::random_device{}()),
      standardNormal_(0.0, 1.0) {}

GpsMeasurement GpsSimulator::measure(const GpsTruth& truth) {
    // Draw random position errors in the local north/east/down frame.
    const double northErrorM = horizontalPositionStdDevM_ * standardNormal_(rng_);
    const double eastErrorM = horizontalPositionStdDevM_ * standardNormal_(rng_);
    const double altitudeErrorM = verticalPositionStdDevM_ * standardNormal_(rng_);

    // Convert local north/east meter errors into latitude/longitude degrees.
    // Longitude degrees get smaller near the poles, so scale by cos(latitude).
    const double latitudeRad = degreesToRadians(truth.latitudeDeg);
    const double latitudeErrorDeg = radiansToDegrees(northErrorM / kEarthRadiusM);
    const double longitudeErrorDeg =
        radiansToDegrees(eastErrorM / (kEarthRadiusM * std::cos(latitudeRad)));

    // Add independent Gaussian noise to position and each velocity component.
    return {
        truth.latitudeDeg + latitudeErrorDeg,
        truth.longitudeDeg + longitudeErrorDeg,
        truth.altitudeM + altitudeErrorM,
        truth.velocityNorthMps + velocityStdDevMps_ * standardNormal_(rng_),
        truth.velocityEastMps + velocityStdDevMps_ * standardNormal_(rng_),
        truth.velocityDownMps + velocityStdDevMps_ * standardNormal_(rng_)
    };
}
