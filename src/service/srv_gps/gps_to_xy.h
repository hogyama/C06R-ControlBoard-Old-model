#pragma once
#include <Arduino.h>
class GpsToXY
{
    public:
        GpsToXY();
        // 原点を設定する
        void setOrigin(double lat_origin, double lon_origin);
        //　設定した原点からの相対座標を取得する。単位はmm
        bool gpsToXY(double lat, double lon, int32_t* x_mm, int32_t* y_mm);
        // 設定した原点からの距離を取得する。単位はmm
        bool distance(double lat, double lon, int32_t* distance_mm);
        // 設定した原点からの方位を取得する。東0度、反時計回り正の角度radを返す
        bool heading(double lat, double lon, float* heading_rad);
    private:
        static constexpr double K_DEG_TO_RAD = M_PI / 180.0;
        // WGS84
        static constexpr double WGS84_A = 6378137.0; // 赤道半径(m)
        static constexpr double WGS84_E2 = 6.69437999014e-3; // 第一離心率の二乗    
        bool is_origin_set;

        double origin_lat_deg;
        double origin_lon_deg;

        double lat0_rad;
        double m_per_rad_lat;
        double m_per_rad_lon;

};