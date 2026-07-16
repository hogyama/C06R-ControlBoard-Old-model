#pragma once
#include "TinyGPS++.h"
#include "../esp_config.h"
#include "gps_to_xy.h"
#include <driver/uart.h>

struct GpsUartDiagnostics {
    uint32_t total_rx_bytes;
    uint32_t gga_sentences;
    uint32_t rmc_sentences;
    uint32_t other_lines;
    uint32_t line_overflows;
    uint32_t passed_checksums;
    uint32_t failed_checksums;
    uint32_t sentences_with_fix;
};

class SrvGps {
public:
    SrvGps();
    bool begin();
    bool end();

    void poll();
    uint32_t get(uint8_t* sats_value, double* latitude, double* longitude);

    // 座標原点とゴールを分離し、ゴール変更で既存mapの座標系を変えない。
    bool setCoordinateOrigin(double latitude_deg, double longitude_deg);
    bool setGoal(double latitude_deg, double longitude_deg);
    bool setOriginAndGoal(double latitude_deg, double longitude_deg);
    bool convertCoordinateToXY(double latitude, double longitude,
                               int32_t* x_mm, int32_t* y_mm);
    uint32_t convertXY(double* latitude, double* longitude, int32_t* x_mm, int32_t* y_mm);
    int32_t getDistanceToGoal(double* latitude, double* longitude);
    float getHeadingToGoal(double* latitude, double* longitude);
    GpsUartDiagnostics getUartDiagnostics() const;

private:
    bool gps_enabled;
    TinyGPSPlus gps;
    GpsToXY gps_to_xy;

    bool is_valid;
    double latitude;
    double longitude;
    uint8_t sats_value;
    uint32_t last_update_time;

    bool goal_set;
    double goal_latitude;
    double goal_longitude;

    static constexpr size_t NMEA_DEBUG_BUFFER_SIZE = 128;
    char nmea_debug_buffer[NMEA_DEBUG_BUFFER_SIZE]{};
    size_t nmea_debug_length = 0;
    bool nmea_debug_overflow = false;
    uint32_t total_rx_bytes = 0;
    uint32_t gga_sentences = 0;
    uint32_t rmc_sentences = 0;
    uint32_t other_lines = 0;
    uint32_t line_overflows = 0;
};
