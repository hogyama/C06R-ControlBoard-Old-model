#include "srv_gps.h"
#include "app/app_parameters.h"
#include <stdio.h>
#include <string.h>

namespace {

bool isValidCoordinate(double latitude, double longitude)
{
    return isfinite(latitude) && isfinite(longitude) &&
           latitude >= -90.0 && latitude <= 90.0 &&
           longitude >= -180.0 && longitude <= 180.0;
}

bool startsWith(const char* text, const char* prefix)
{
    return text != nullptr && prefix != nullptr &&
           strncmp(text, prefix, strlen(prefix)) == 0;
}

} // namespace

SrvGps::SrvGps()
    : gps_enabled(false),
      is_valid(false),
      latitude(0.0),
      longitude(0.0),
      sats_value(0),
      last_update_time(0),
      goal_set(false),
      goal_latitude(0.0),
      goal_longitude(0.0)
{
}

bool SrvGps::begin()
{
    if (gps_enabled) return false;
    pinMode(GPS_EN, OUTPUT);
    digitalWrite(GPS_EN, HIGH);
    uart_config_t uart_config = {
        .baud_rate = GPS_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };
    if (uart_param_config(GPS_UART_NUM, &uart_config) != ESP_OK) return false;
    if (uart_set_pin(GPS_UART_NUM, GPS_TX, GPS_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) return false;
    if (uart_driver_install(GPS_UART_NUM, 1024, 0, 0, nullptr, 0) != ESP_OK) return false;
    gps_enabled = true;
    return true;
}

bool SrvGps::end()
{
    if (!gps_enabled) return false;
    uart_driver_delete(GPS_UART_NUM);
    digitalWrite(GPS_EN, LOW);
    gps_enabled = false;
    return true;
}

void SrvGps::poll()
{
    uint8_t buffer[128];
    const int length = uart_read_bytes(GPS_UART_NUM, buffer, sizeof(buffer), 0);
    for (int i = 0; i < length; i++) {
        const uint8_t byte = buffer[i];
        total_rx_bytes++;

#if GPS_DIAGNOSTIC_DEBUG_ENABLED
        // TinyGPS++へ渡す前の生データを行単位で収集する。
        if (byte == '\n') {
            if (!nmea_debug_overflow && nmea_debug_length > 0) {
                nmea_debug_buffer[nmea_debug_length] = '\0';
                if (startsWith(nmea_debug_buffer, "$GNGGA") ||
                    startsWith(nmea_debug_buffer, "$GPGGA")) {
                    gga_sentences++;
                } else if (startsWith(nmea_debug_buffer, "$GNRMC") ||
                           startsWith(nmea_debug_buffer, "$GPRMC")) {
                    rmc_sentences++;
                } else {
                    other_lines++;
                }

#if GPS_NMEA_DEBUG_ENABLED
                if (Serial) {
                    char output[160];
                    const int output_length = snprintf(
                        output, sizeof(output), "[GPS NMEA] %s\r\n", nmea_debug_buffer);
                    if (output_length > 0 &&
                        static_cast<size_t>(output_length) < sizeof(output)) {
                        Serial.write(reinterpret_cast<const uint8_t*>(output),
                                     static_cast<size_t>(output_length));
                    }
                }
#endif
            }
            nmea_debug_length = 0;
            nmea_debug_overflow = false;
        } else if (byte != '\r' && !nmea_debug_overflow) {
            if (nmea_debug_length + 1 < NMEA_DEBUG_BUFFER_SIZE) {
                nmea_debug_buffer[nmea_debug_length++] = static_cast<char>(byte);
            } else {
                nmea_debug_overflow = true;
                line_overflows++;
            }
        }
#endif

        gps.encode(byte);
    }

    if (!gps.location.isValid()) {
        is_valid = false;
        return;
    }
    is_valid = true;
    if (gps.location.isUpdated()) {
        latitude = gps.location.lat();
        longitude = gps.location.lng();
        // 衛星数だけの更新では同じ測位値を新規fixとして扱わない。
        last_update_time = millis();
    }
    if (gps.satellites.isUpdated()) sats_value = gps.satellites.value();
}

GpsUartDiagnostics SrvGps::getUartDiagnostics() const
{
    GpsUartDiagnostics diagnostics{};
    diagnostics.total_rx_bytes = total_rx_bytes;
    diagnostics.gga_sentences = gga_sentences;
    diagnostics.rmc_sentences = rmc_sentences;
    diagnostics.other_lines = other_lines;
    diagnostics.line_overflows = line_overflows;
    diagnostics.passed_checksums = gps.passedChecksum();
    diagnostics.failed_checksums = gps.failedChecksum();
    diagnostics.sentences_with_fix = gps.sentencesWithFix();
    return diagnostics;
}

uint32_t SrvGps::get(uint8_t* sats, double* lat, double* lon)
{
    if (!is_valid || sats == nullptr || lat == nullptr || lon == nullptr) return 0;
    *sats = sats_value;
    *lat = latitude;
    *lon = longitude;
    return last_update_time;
}

bool SrvGps::setCoordinateOrigin(double lat, double lon)
{
    if (!isValidCoordinate(lat, lon)) return false;
    gps_to_xy.setOrigin(lat, lon);
    return true;
}

bool SrvGps::setGoal(double lat, double lon)
{
    if (!isValidCoordinate(lat, lon)) return false;
    goal_latitude = lat;
    goal_longitude = lon;
    goal_set = true;
    return true;
}

bool SrvGps::setOriginAndGoal(double lat, double lon)
{
    // Validate first so neither setting changes on invalid input.
    if (!isValidCoordinate(lat, lon)) return false;
    gps_to_xy.setOrigin(lat, lon);
    goal_latitude = lat;
    goal_longitude = lon;
    goal_set = true;
    return true;
}

bool SrvGps::convertCoordinateToXY(double lat, double lon, int32_t* x_mm, int32_t* y_mm)
{
    if (!isValidCoordinate(lat, lon) || x_mm == nullptr || y_mm == nullptr) return false;
    return gps_to_xy.gpsToXY(lat, lon, x_mm, y_mm);
}

uint32_t SrvGps::convertXY(double* lat, double* lon, int32_t* x_mm, int32_t* y_mm)
{
    if (!is_valid || lat == nullptr || lon == nullptr) return false;
    return convertCoordinateToXY(*lat, *lon, x_mm, y_mm);
}

int32_t SrvGps::getDistanceToGoal(double* lat, double* lon)
{
    if (!is_valid || !goal_set || lat == nullptr || lon == nullptr) return -1;
    int32_t current_x = 0, current_y = 0, goal_x = 0, goal_y = 0;
    if (!convertCoordinateToXY(*lat, *lon, &current_x, &current_y) ||
        !convertCoordinateToXY(goal_latitude, goal_longitude, &goal_x, &goal_y)) return -1;
    const double dx = static_cast<double>(goal_x) - current_x;
    const double dy = static_cast<double>(goal_y) - current_y;
    return static_cast<int32_t>(sqrt(dx * dx + dy * dy));
}

float SrvGps::getHeadingToGoal(double* lat, double* lon)
{
    if (!is_valid || !goal_set || lat == nullptr || lon == nullptr) return -1.0f;
    int32_t current_x = 0, current_y = 0, goal_x = 0, goal_y = 0;
    if (!convertCoordinateToXY(*lat, *lon, &current_x, &current_y) ||
        !convertCoordinateToXY(goal_latitude, goal_longitude, &goal_x, &goal_y)) return -1.0f;
    float heading = atan2f(static_cast<float>(goal_y - current_y),
                           static_cast<float>(goal_x - current_x));
    return heading >= 0.0f ? heading : heading + 2.0f * M_PI;
}
