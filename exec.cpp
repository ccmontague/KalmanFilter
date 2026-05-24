#include <chrono>
#include <iostream>
#include <string>
#include <thread>

#include "GpsSimulator.h"
#include "ImuSimulator.h"
#include "plot.h"

int main(int argc, char* argv[]) {
    bool plotterEnabled = true;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--no-plot") {
            plotterEnabled = false;
        } else if (arg == "--plot") {
            plotterEnabled = true;
        } else {
            std::cerr << "Unknown argument: " << arg << std::endl;
            std::cerr << "Usage: exec.exe [--plot|--no-plot]" << std::endl;
            return 1;
        }
    }

    std::cout << "Starting Kalman Filter Program..." << std::endl;

    // Truth Position and Velocity (NED)
    double truthLat = 37.7749;   // true latitude (degrees)
    double truthLon = -122.4194; // true longitude (degrees)
    double truthAlt = 30.0;      // true altitude in meters (MSL)
    double truthVn  = 0.0;       // true velocity in the north direction (m/s)
    double truthVe  = 0.0;       // true velocity in the east direction (m/s)
    double truthVd  = 0.0;       // true velocity in the down direction (m/s)

    // Constants for timing the IMU and GPS updates.
    const int imuRateHz = 100;
    const int gpsRateHz = 1;
    const double imuDt = 1.0 / imuRateHz;
    const double simulationTimeSec = 10.0;
    const int totalImuTicks = static_cast<int>(simulationTimeSec * imuRateHz);
    const int gpsTicks = imuRateHz / gpsRateHz;

    // Create sensor simulator objects with specified noise and bias parameters.
    /*GpsSimulator gps(
        3.0,    // horizontal position noise standard deviation (m)
        5.0,    // vertical position noise standard deviation (m)
        0.1     // velocity noise standard deviation (m/s)
    );
    ImuSimulator imu(
        0.03,   // accelerometer noise standard deviation (m/s^2)
        0.002,  // gyro noise standard deviation (rad/s)
        0.01,   // accelerometer x bias (m/s^2)
        -0.02,  // accelerometer y bias (m/s^2)
        0.04,   // accelerometer z bias (m/s^2)
        0.0005, // gyro x bias (rad/s)
        -0.0003,// gyro y bias (rad/s)
        0.0008  // gyro z bias (rad/s)
    );*/
    // Start with no noise.
    GpsSimulator gps;
    ImuSimulator imu;

    RealtimePlotter plotter;
    if (plotterEnabled && !plotter.open(truthLat, truthLon)) {
        return 1;
    }

    // Main simulation loop. The plotter only receives data from this loop.
    for (int imuTick = 0; imuTick <= totalImuTicks; ++imuTick) {
        if (plotterEnabled && !plotter.processEvents()) {
            break;
        }

        const double timeSec = imuTick * imuDt;

        // IMU update. This block runs at 100 Hz.
        ImuSample imuSample = imu.measureStationary(timeSec);
        if (plotterEnabled) {
            plotter.addImuSample({
                imuSample.t,
                imuSample.ax,
                imuSample.ay,
                imuSample.az,
                imuSample.gx,
                imuSample.gy,
                imuSample.gz
            });
        }

        if (imuTick % gpsTicks == 0) {
            // GPS update. This block runs at 1 Hz.
            GpsMeasurement gpsMeasurement = gps.measure({
                truthLat,
                truthLon,
                truthAlt,
                truthVn,
                truthVe,
                truthVd
            });

            if (plotterEnabled) {
                plotter.addGpsSample({
                    timeSec,
                    gpsMeasurement.latitudeDeg,
                    gpsMeasurement.longitudeDeg,
                    gpsMeasurement.altitudeM,
                    gpsMeasurement.velocityNorthMps,
                    gpsMeasurement.velocityEastMps,
                    gpsMeasurement.velocityDownMps
                });
            }

            std::cout << "t = " << timeSec << " s, IMU accel (m/s^2): "
                      << imuSample.ax << ", "
                      << imuSample.ay << ", "
                      << imuSample.az << ",";

            std::cout << " IMU gyro (rad/s): "
                      << imuSample.gx << ", "
                      << imuSample.gy << ", "
                      << imuSample.gz << ",";

            std::cout << " GPS position (deg, deg, m): "
                      << gpsMeasurement.latitudeDeg << ", "
                      << gpsMeasurement.longitudeDeg << ", "
                      << gpsMeasurement.altitudeM << ",";

            std::cout << " GPS velocity NED (m/s): "
                      << gpsMeasurement.velocityNorthMps << ", "
                      << gpsMeasurement.velocityEastMps << ", "
                      << gpsMeasurement.velocityDownMps << std::endl;
        }

        if (plotterEnabled) {
            plotter.processEvents();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    if (plotterEnabled) {
        plotter.setComplete();
    }
    std::cout << "Ending Kalman Filter Program..." << std::endl;

    while (plotterEnabled && plotter.processEvents()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(16));
    }

    return 0;
}
