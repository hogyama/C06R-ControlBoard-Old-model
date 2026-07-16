#include "gps_to_xy.h"
GpsToXY::GpsToXY() : is_origin_set(false), origin_lat_deg(0.0), origin_lon_deg(0.0), lat0_rad(0.0), m_per_rad_lat(0.0), m_per_rad_lon(0.0) {
}
void GpsToXY::setOrigin(double lat_origin, double lon_origin) {
    origin_lat_deg = lat_origin;
    origin_lon_deg = lon_origin;
    is_origin_set = true;

    lat0_rad = origin_lat_deg * K_DEG_TO_RAD;

    double sin_lat0 = sin(lat0_rad);
    double w = sqrt(1.0 - WGS84_E2 * sin_lat0 * sin_lat0);
    // 子午線曲率半径 M
    double M = WGS84_A * (1.0 - WGS84_E2) / (w * w * w);
    // 卯酉線曲率半径 N
    double N = WGS84_A / w;

    // 1radあたりの距離[m]
    m_per_rad_lat = M;
    m_per_rad_lon = N * cos(lat0_rad);
}

bool GpsToXY::gpsToXY(double lat, double lon, int32_t* x_mm, int32_t* y_mm) {
    if (!is_origin_set) {
        return false;
    }
    double delta_lat_rad = (lat - origin_lat_deg) * K_DEG_TO_RAD;
    double delta_lon_rad = (lon - origin_lon_deg) * K_DEG_TO_RAD;

    double delta_x_m = delta_lon_rad * m_per_rad_lon;
    double delta_y_m = delta_lat_rad * m_per_rad_lat;

    *x_mm = static_cast<int32_t>(delta_x_m * 1000.0);
    *y_mm = static_cast<int32_t>(delta_y_m * 1000.0);

    return true;
}

bool GpsToXY::distance(double lat, double lon, int32_t* distance_mm) {
    
    int32_t x_mm, y_mm;
    if (!gpsToXY(lat, lon, &x_mm, &y_mm)) {
        return false;
    }
    *distance_mm = static_cast<int32_t>(sqrt(static_cast<double>(x_mm) * x_mm + static_cast<double>(y_mm) * y_mm));
    return true;
}

bool GpsToXY::heading(double lat, double lon, float* heading_rad) {
    if (!is_origin_set) {
        return false;
    }
    int32_t x_mm, y_mm;
    if (!gpsToXY(lat, lon, &x_mm, &y_mm)) {
        return false;
    }
    float heading = atan2(static_cast<double>(-y_mm), static_cast<double>(-x_mm));
    *heading_rad = (heading >= 0.0f) ? heading : (heading + 2.0f * M_PI);
    return true;
}