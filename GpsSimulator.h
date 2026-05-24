#ifndef GPS_SIMULATOR_H
#define GPS_SIMULATOR_H

#include <random>

// Truth state passed into the GPS simulator.
// Position is geodetic latitude/longitude/altitude, and velocity is NED.
struct GpsTruth {
    double latitudeDeg;
    double longitudeDeg;
    double altitudeM;
    double velocityNorthMps;
    double velocityEastMps;
    double velocityDownMps;
};

// Simulated GPS output after adding position and velocity error.
struct GpsMeasurement {
    double latitudeDeg;
    double longitudeDeg;
    double altitudeM;
    double velocityNorthMps;
    double velocityEastMps;
    double velocityDownMps;
};

class GpsSimulator {
public:
    // Standard deviations define the expected GPS error size.
    // Horizontal position noise is applied independently in north/east meters.
    GpsSimulator(double horizontalPositionStdDevM = 0.0,
                 double verticalPositionStdDevM = 0.0,
                 double velocityStdDevMps = 0.0);

    // Return one noisy GPS measurement for the supplied truth state.
    GpsMeasurement measure(const GpsTruth& truth);

private:
    double horizontalPositionStdDevM_;
    double verticalPositionStdDevM_;
    double velocityStdDevMps_;
    std::mt19937 rng_;
    std::normal_distribution<double> standardNormal_;
};

#endif
