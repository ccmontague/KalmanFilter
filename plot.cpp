#define NOMINMAX

#include "plot.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

namespace {
constexpr double kEarthRadiusM = 6378137.0;
constexpr double kPi = 3.14159265358979323846;

struct GpsPlotPoint {
    double t;
    double northM;
    double eastM;
    double altitudeM;
    double vn;
    double ve;
    double vd;
};

double degreesToRadians(double degrees) {
    return degrees * kPi / 180.0;
}

double latitudeMetersFromOrigin(double originLatDeg, double latitudeDeg) {
    return degreesToRadians(latitudeDeg - originLatDeg) * kEarthRadiusM;
}

double longitudeMetersFromOrigin(double originLatDeg, double originLonDeg, double longitudeDeg) {
    return degreesToRadians(longitudeDeg - originLonDeg) * kEarthRadiusM *
           std::cos(degreesToRadians(originLatDeg));
}

std::string fixed(double value, int precision = 2) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(precision) << value;
    return out.str();
}
}

struct PlotterState {
    double originLatitudeDeg = 0.0;
    double originLongitudeDeg = 0.0;
    double currentTimeSec = 0.0;
    bool complete = false;
    bool closed = false;

    std::vector<ImuPlotSample> imuHistory;
    std::vector<GpsPlotPoint> gpsHistory;

#ifdef _WIN32
    HWND hwnd = nullptr;
#endif
};

#ifdef _WIN32
namespace {
void drawText(HDC hdc, int x, int y, const std::string& text, COLORREF color) {
    SetTextColor(hdc, color);
    SetBkMode(hdc, TRANSPARENT);
    TextOutA(hdc, x, y, text.c_str(), static_cast<int>(text.size()));
}

void fillRect(HDC hdc, const RECT& rect, COLORREF color) {
    HBRUSH brush = CreateSolidBrush(color);
    FillRect(hdc, &rect, brush);
    DeleteObject(brush);
}

void drawPanelFrame(HDC hdc, const RECT& rect, const std::string& title) {
    fillRect(hdc, rect, RGB(24, 28, 32));

    HPEN borderPen = CreatePen(PS_SOLID, 1, RGB(52, 64, 74));
    HGDIOBJ oldPen = SelectObject(hdc, borderPen);
    HGDIOBJ oldBrush = SelectObject(hdc, GetStockObject(NULL_BRUSH));
    Rectangle(hdc, rect.left, rect.top, rect.right, rect.bottom);
    SelectObject(hdc, oldBrush);

    HPEN gridPen = CreatePen(PS_SOLID, 1, RGB(42, 51, 60));
    SelectObject(hdc, gridPen);
    for (int i = 1; i < 5; ++i) {
        const int x = rect.left + (rect.right - rect.left) * i / 5;
        const int y = rect.top + 34 + (rect.bottom - rect.top - 48) * i / 5;
        MoveToEx(hdc, x, rect.top + 34, nullptr);
        LineTo(hdc, x, rect.bottom - 16);
        MoveToEx(hdc, rect.left + 10, y, nullptr);
        LineTo(hdc, rect.right - 10, y);
    }

    SelectObject(hdc, oldPen);
    DeleteObject(gridPen);
    DeleteObject(borderPen);
    drawText(hdc, rect.left + 12, rect.top + 10, title, RGB(210, 220, 228));
}

double valueOrFallbackRange(double minValue, double maxValue, double fallbackMin, double fallbackMax,
                            bool hasValues, bool wantMin) {
    if (!hasValues || minValue == maxValue) {
        return wantMin ? fallbackMin : fallbackMax;
    }
    const double pad = std::max((maxValue - minValue) * 0.12, 0.001);
    return wantMin ? minValue - pad : maxValue + pad;
}

template <typename Point, typename ValueGetter1, typename ValueGetter2, typename ValueGetter3>
void drawTimeSeries(HDC hdc, const RECT& rect, const std::vector<Point>& points,
                    const std::string& title, double currentTime, double fallbackMin,
                    double fallbackMax, ValueGetter1 getter1, ValueGetter2 getter2,
                    ValueGetter3 getter3, COLORREF color1, COLORREF color2, COLORREF color3) {
    drawPanelFrame(hdc, rect, title);

    const int left = rect.left + 52;
    const int right = rect.right - 14;
    const int top = rect.top + 34;
    const int bottom = rect.bottom - 18;
    const double startTime = std::max(0.0, currentTime - 10.0);
    const double endTime = std::max(10.0, currentTime);

    double minValue = 0.0;
    double maxValue = 0.0;
    bool hasValues = false;
    for (const Point& point : points) {
        const double values[] = {getter1(point), getter2(point), getter3(point)};
        for (double value : values) {
            if (!hasValues) {
                minValue = value;
                maxValue = value;
                hasValues = true;
            } else {
                minValue = std::min(minValue, value);
                maxValue = std::max(maxValue, value);
            }
        }
    }

    const double yMin = valueOrFallbackRange(minValue, maxValue, fallbackMin, fallbackMax, hasValues, true);
    const double yMax = valueOrFallbackRange(minValue, maxValue, fallbackMin, fallbackMax, hasValues, false);

    drawText(hdc, rect.left + 8, top + 4, fixed(yMax, 2), RGB(150, 165, 176));
    drawText(hdc, rect.left + 8, bottom - 12, fixed(yMin, 2), RGB(150, 165, 176));

    auto drawChannel = [&](auto getter, COLORREF color) {
        HPEN pen = CreatePen(PS_SOLID, 2, color);
        HGDIOBJ oldPen = SelectObject(hdc, pen);
        bool started = false;
        for (const Point& point : points) {
            if (point.t < startTime) {
                continue;
            }
            const int x = left + static_cast<int>((point.t - startTime) / (endTime - startTime) * (right - left));
            const int y = bottom - static_cast<int>((getter(point) - yMin) / (yMax - yMin) * (bottom - top));
            if (!started) {
                MoveToEx(hdc, x, y, nullptr);
                started = true;
            } else {
                LineTo(hdc, x, y);
            }
        }
        SelectObject(hdc, oldPen);
        DeleteObject(pen);
    };

    drawChannel(getter1, color1);
    drawChannel(getter2, color2);
    drawChannel(getter3, color3);
}

void drawTrajectory(HDC hdc, const RECT& rect, const std::vector<GpsPlotPoint>& points) {
    drawPanelFrame(hdc, rect, "GPS local path");
    if (points.empty()) {
        drawText(hdc, rect.left + 20, rect.top + 48, "Waiting for GPS sample...", RGB(150, 165, 176));
        return;
    }

    const int left = rect.left + 44;
    const int right = rect.right - 16;
    const int top = rect.top + 34;
    const int bottom = rect.bottom - 20;

    double northMin = points.front().northM;
    double northMax = points.front().northM;
    double eastMin = points.front().eastM;
    double eastMax = points.front().eastM;
    for (const GpsPlotPoint& point : points) {
        northMin = std::min(northMin, point.northM);
        northMax = std::max(northMax, point.northM);
        eastMin = std::min(eastMin, point.eastM);
        eastMax = std::max(eastMax, point.eastM);
    }

    const double northMid = (northMin + northMax) * 0.5;
    const double eastMid = (eastMin + eastMax) * 0.5;
    const double span = std::max({northMax - northMin, eastMax - eastMin, 20.0});
    northMin = northMid - span * 0.5;
    northMax = northMid + span * 0.5;
    eastMin = eastMid - span * 0.5;
    eastMax = eastMid + span * 0.5;

    auto toX = [&](double eastM) {
        return left + static_cast<int>((eastM - eastMin) / (eastMax - eastMin) * (right - left));
    };
    auto toY = [&](double northM) {
        return bottom - static_cast<int>((northM - northMin) / (northMax - northMin) * (bottom - top));
    };

    HPEN pathPen = CreatePen(PS_SOLID, 2, RGB(56, 189, 248));
    HGDIOBJ oldPen = SelectObject(hdc, pathPen);
    bool started = false;
    for (const GpsPlotPoint& point : points) {
        const int x = toX(point.eastM);
        const int y = toY(point.northM);
        if (!started) {
            MoveToEx(hdc, x, y, nullptr);
            started = true;
        } else {
            LineTo(hdc, x, y);
        }
    }
    SelectObject(hdc, oldPen);
    DeleteObject(pathPen);

    HBRUSH dotBrush = CreateSolidBrush(RGB(247, 183, 51));
    HGDIOBJ oldBrush = SelectObject(hdc, dotBrush);
    for (const GpsPlotPoint& point : points) {
        const int x = toX(point.eastM);
        const int y = toY(point.northM);
        Ellipse(hdc, x - 4, y - 4, x + 4, y + 4);
    }
    SelectObject(hdc, oldBrush);
    DeleteObject(dotBrush);
}

void drawPlotter(HDC hdc, const RECT& client, const PlotterState& state) {
    fillRect(hdc, client, RGB(16, 18, 20));
    drawText(hdc, 18, 12, "GPS + IMU Real-Time Plotter", RGB(238, 243, 247));

    const std::string status = state.complete ? "complete" : "running";
    drawText(hdc, 18, 36, "t = " + fixed(state.currentTimeSec, 2) + " s, " + status,
             RGB(155, 169, 180));

    RECT leftPanel{18, 64, client.right * 42 / 100, client.bottom - 18};
    RECT gpsPosition{leftPanel.right + 12, 64, client.right - 18, 205};
    RECT gpsVelocity{leftPanel.right + 12, 217, client.right - 18, 358};
    RECT imuAccel{leftPanel.right + 12, 370, client.right - 18, 511};
    RECT imuGyro{leftPanel.right + 12, 523, client.right - 18, client.bottom - 18};

    drawTrajectory(hdc, leftPanel, state.gpsHistory);

    drawTimeSeries<GpsPlotPoint>(
        hdc, gpsPosition, state.gpsHistory, "GPS position: north / east / altitude",
        state.currentTimeSec, -10.0, 40.0,
        [](const GpsPlotPoint& p) { return p.northM; },
        [](const GpsPlotPoint& p) { return p.eastM; },
        [](const GpsPlotPoint& p) { return p.altitudeM; },
        RGB(247, 183, 51), RGB(56, 189, 248), RGB(154, 222, 123));

    drawTimeSeries<GpsPlotPoint>(
        hdc, gpsVelocity, state.gpsHistory, "GPS velocity: north / east / down",
        state.currentTimeSec, -1.0, 1.0,
        [](const GpsPlotPoint& p) { return p.vn; },
        [](const GpsPlotPoint& p) { return p.ve; },
        [](const GpsPlotPoint& p) { return p.vd; },
        RGB(247, 183, 51), RGB(56, 189, 248), RGB(154, 222, 123));

    drawTimeSeries<ImuPlotSample>(
        hdc, imuAccel, state.imuHistory, "IMU accelerometer: x / y / z",
        state.currentTimeSec, -10.0, 1.0,
        [](const ImuPlotSample& p) { return p.ax; },
        [](const ImuPlotSample& p) { return p.ay; },
        [](const ImuPlotSample& p) { return p.az; },
        RGB(255, 107, 107), RGB(78, 205, 196), RGB(192, 132, 252));

    drawTimeSeries<ImuPlotSample>(
        hdc, imuGyro, state.imuHistory, "IMU gyroscope: x / y / z",
        state.currentTimeSec, -0.005, 0.005,
        [](const ImuPlotSample& p) { return p.gx; },
        [](const ImuPlotSample& p) { return p.gy; },
        [](const ImuPlotSample& p) { return p.gz; },
        RGB(255, 107, 107), RGB(78, 205, 196), RGB(192, 132, 252));
}

LRESULT CALLBACK plotterWindowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam) {
    if (message == WM_NCCREATE) {
        CREATESTRUCT* create = reinterpret_cast<CREATESTRUCT*>(lParam);
        SetWindowLongPtr(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(create->lpCreateParams));
        return TRUE;
    }

    PlotterState* state = reinterpret_cast<PlotterState*>(GetWindowLongPtr(hwnd, GWLP_USERDATA));

    switch (message) {
    case WM_PAINT: {
        PAINTSTRUCT paint;
        HDC hdc = BeginPaint(hwnd, &paint);
        RECT client;
        GetClientRect(hwnd, &client);
        if (state != nullptr) {
            drawPlotter(hdc, client, *state);
        }
        EndPaint(hwnd, &paint);
        return 0;
    }
    case WM_DESTROY:
        if (state != nullptr) {
            state->closed = true;
            state->hwnd = nullptr;
        }
        return 0;
    default:
        return DefWindowProc(hwnd, message, wParam, lParam);
    }
}
}
#endif

RealtimePlotter::RealtimePlotter()
    : state_(new PlotterState()) {}

RealtimePlotter::~RealtimePlotter() {
#ifdef _WIN32
    if (state_->hwnd != nullptr) {
        DestroyWindow(state_->hwnd);
    }
#endif
    delete state_;
}

bool RealtimePlotter::open(double originLatitudeDeg, double originLongitudeDeg) {
    state_->originLatitudeDeg = originLatitudeDeg;
    state_->originLongitudeDeg = originLongitudeDeg;

#ifdef _WIN32
    const char* className = "GpsImuRealtimePlotterWindow";
    static bool registered = false;
    if (!registered) {
        WNDCLASSA wc{};
        wc.lpfnWndProc = plotterWindowProc;
        wc.hInstance = GetModuleHandle(nullptr);
        wc.lpszClassName = className;
        wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
        wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);

        if (!RegisterClassA(&wc)) {
            std::cerr << "Failed to register plotter window." << std::endl;
            return false;
        }
        registered = true;
    }

    state_->hwnd = CreateWindowExA(
        0,
        className,
        "GPS + IMU Real-Time Plotter",
        WS_OVERLAPPEDWINDOW | WS_VISIBLE,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        1200,
        720,
        nullptr,
        nullptr,
        GetModuleHandle(nullptr),
        state_);

    return state_->hwnd != nullptr;
#else
    std::cerr << "The real-time plotter is only implemented for Windows." << std::endl;
    return false;
#endif
}

bool RealtimePlotter::processEvents() {
#ifdef _WIN32
    MSG message;
    while (PeekMessage(&message, nullptr, 0, 0, PM_REMOVE)) {
        TranslateMessage(&message);
        DispatchMessage(&message);
    }
    return !state_->closed;
#else
    return true;
#endif
}

void RealtimePlotter::addImuSample(const ImuPlotSample& sample) {
    state_->imuHistory.push_back(sample);
    state_->currentTimeSec = sample.t;

#ifdef _WIN32
    if (state_->hwnd != nullptr) {
        InvalidateRect(state_->hwnd, nullptr, FALSE);
    }
#endif
}

void RealtimePlotter::addGpsSample(const GpsPlotSample& sample) {
    state_->gpsHistory.push_back({
        sample.t,
        latitudeMetersFromOrigin(state_->originLatitudeDeg, sample.latitudeDeg),
        longitudeMetersFromOrigin(state_->originLatitudeDeg, state_->originLongitudeDeg, sample.longitudeDeg),
        sample.altitudeM,
        sample.velocityNorthMps,
        sample.velocityEastMps,
        sample.velocityDownMps
    });
    state_->currentTimeSec = sample.t;

#ifdef _WIN32
    if (state_->hwnd != nullptr) {
        InvalidateRect(state_->hwnd, nullptr, FALSE);
    }
#endif
}

void RealtimePlotter::setComplete() {
    state_->complete = true;

#ifdef _WIN32
    if (state_->hwnd != nullptr) {
        InvalidateRect(state_->hwnd, nullptr, FALSE);
    }
#endif
}
