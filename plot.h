#ifndef PLOT_H
#define PLOT_H

struct ImuPlotSample {
    double t;
    double ax;
    double ay;
    double az;
    double gx;
    double gy;
    double gz;
};

struct GpsPlotSample {
    double t;
    double latitudeDeg;
    double longitudeDeg;
    double altitudeM;
    double velocityNorthMps;
    double velocityEastMps;
    double velocityDownMps;
};

struct PlotterState;

class RealtimePlotter {
public:
    RealtimePlotter();
    ~RealtimePlotter();

    RealtimePlotter(const RealtimePlotter&) = delete;
    RealtimePlotter& operator=(const RealtimePlotter&) = delete;

    bool open(double originLatitudeDeg, double originLongitudeDeg);
    bool processEvents();
    void addImuSample(const ImuPlotSample& sample);
    void addGpsSample(const GpsPlotSample& sample);
    void setComplete();

private:
    PlotterState* state_;
};

#endif
