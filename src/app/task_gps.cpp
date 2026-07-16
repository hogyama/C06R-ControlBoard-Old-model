#include "task.h"
#include "app_context.h"
#include "app_parameters.h"
#include <Preferences.h>
#include <esp_rom_crc.h>
#include <stdio.h>
#include <string.h>

namespace {

constexpr uint32_t GPS_GOAL_NVS_MAGIC = 0x314C4F47UL; // "GOL1"
constexpr char GPS_GOAL_NVS_NAMESPACE[] = "c06r_gps";
constexpr char GPS_GOAL_NVS_KEY[] = "goal";

struct SavedGpsGoal {
    uint32_t magic;
    uint32_t crc32;
    uint64_t latitude_bits;
    uint64_t longitude_bits;
};

uint32_t savedGoalCrc(const SavedGpsGoal& record)
{
    return esp_rom_crc32_le(
        0,
        reinterpret_cast<const uint8_t*>(&record.latitude_bits),
        sizeof(record.latitude_bits) + sizeof(record.longitude_bits));
}

void notifyGpsGoal(const char* text)
{
    if (!Serial || text == nullptr) return;
    Serial.write(reinterpret_cast<const uint8_t*>(text), strlen(text));
}

const char* gpsStateName(SystemState state)
{
    switch (state) {
        case STATE_DEBUG: return "DEBUG";
        case STATE_AWAIT_SEQ: return "AWAIT_SEQ";
        case STATE_AWAIT_ASCENT: return "AWAIT_ASCENT";
        case STATE_ASCENT_TO_LANDING: return "ASCENT_TO_LANDING";
        case STATE_SEPARATION: return "SEPARATION";
        case STATE_GPS_NAV: return "GPS_NAV";
        case STATE_ESCAPE: return "ESCAPE";
        case STATE_CAMERA_NAV: return "CAMERA_NAV";
        case STATE_GOAL: return "GOAL";
    }
    return "UNKNOWN";
}

void notifyGpsDebug(const char* text)
{
#if GPS_DIAGNOSTIC_DEBUG_ENABLED
    notifyGpsGoal(text);
#else
    (void)text;
#endif
}

void notifyStart()
{
    char line[80];
    const int length = snprintf(line, sizeof(line),
        "$GPS_GOAL_CAPTURE,START,duration_ms=%lu\r\n",
        static_cast<unsigned long>(GPS_GOAL_AVERAGE_DURATION_MS));
    if (length > 0) notifyGpsGoal(line);
}

void notifyFailure(const char* reason, uint32_t samples)
{
    char line[112];
    const int length = snprintf(line, sizeof(line),
        "$GPS_GOAL_CAPTURE,ERROR,reason=%s,samples=%lu\r\n",
        reason, static_cast<unsigned long>(samples));
    if (length > 0) notifyGpsGoal(line);
}

void notifySuccess(uint32_t samples, double latitude, double longitude)
{
    char line[144];
    const int length = snprintf(line, sizeof(line),
        "$GPS_GOAL_CAPTURE,OK,samples=%lu,lat=%.8f,lon=%.8f\r\n",
        static_cast<unsigned long>(samples), latitude, longitude);
    if (length > 0) notifyGpsGoal(line);
}

bool validFix(double latitude, double longitude)
{
    return isfinite(latitude) && isfinite(longitude) &&
           latitude >= -90.0 && latitude <= 90.0 &&
           longitude >= -180.0 && longitude <= 180.0;
}

void queueGpsGoalResult(TweGpsGoalResult result, uint32_t samples,
                        double latitude, double longitude)
{
    TweGpsGoalEvent event{};
    event.result = static_cast<uint8_t>(result);
    event.sample_count = static_cast<uint16_t>(
        samples > UINT16_MAX ? UINT16_MAX : samples);
    event.coordinate_origin_revision = static_cast<uint16_t>(coordinate_origin_revision);
    event.goal_lat_1e7 = static_cast<int32_t>(llround(latitude * 1e7));
    event.goal_lon_1e7 = static_cast<int32_t>(llround(longitude * 1e7));
    if (xQueueSend(fifo_twe_gps_goal_event, &event, portMAX_DELAY) != pdTRUE)
        appSetFault(LOG_FAULT_QUEUE);
}

bool loadSavedGoal(double& latitude, double& longitude)
{
    Preferences preferences;
    if (!preferences.begin(GPS_GOAL_NVS_NAMESPACE, true)) return false;
    SavedGpsGoal record{};
    const bool size_valid = preferences.getBytesLength(GPS_GOAL_NVS_KEY) == sizeof(record);
    const size_t loaded = size_valid
        ? preferences.getBytes(GPS_GOAL_NVS_KEY, &record, sizeof(record))
        : 0;
    preferences.end();
    if (loaded != sizeof(record) || record.magic != GPS_GOAL_NVS_MAGIC ||
        record.crc32 != savedGoalCrc(record)) return false;

    memcpy(&latitude, &record.latitude_bits, sizeof(latitude));
    memcpy(&longitude, &record.longitude_bits, sizeof(longitude));
    return validFix(latitude, longitude);
}

bool saveGoal(double latitude, double longitude)
{
    if (!validFix(latitude, longitude)) return false;
    SavedGpsGoal record{};
    record.magic = GPS_GOAL_NVS_MAGIC;
    memcpy(&record.latitude_bits, &latitude, sizeof(latitude));
    memcpy(&record.longitude_bits, &longitude, sizeof(longitude));
    record.crc32 = savedGoalCrc(record);

    Preferences preferences;
    if (!preferences.begin(GPS_GOAL_NVS_NAMESPACE, false)) return false;
    const bool saved = preferences.putBytes(GPS_GOAL_NVS_KEY, &record, sizeof(record)) == sizeof(record);
    preferences.end();
    return saved;
}

enum class GoalCommitResult : uint8_t {
    Ok,
    DebugEnded,
    InvalidCoordinate,
    GpsConfigError,
    MapResetError,
    NvsError
};

GoalCommitResult commitCoordinateOrigin(double latitude, double longitude,
                                        double previous_latitude, double previous_longitude)
{
    SystemState current_state{};
    if (xQueuePeek(mbx_system_state, &current_state, 0) != pdTRUE ||
        current_state != STATE_DEBUG) {
        return GoalCommitResult::DebugEnded;
    }
    if (!app_flash_ready || m_map == nullptr || m_flash == nullptr) {
        return GoalCommitResult::MapResetError;
    }
    if (xSemaphoreTake(m_map, pdMS_TO_TICKS(5000)) != pdTRUE) {
        return GoalCommitResult::MapResetError;
    }
    if (xSemaphoreTake(m_flash, pdMS_TO_TICKS(5000)) != pdTRUE) {
        xSemaphoreGive(m_map);
        return GoalCommitResult::MapResetError;
    }

    if (xQueuePeek(mbx_system_state, &current_state, 0) != pdTRUE ||
        current_state != STATE_DEBUG) {
        xSemaphoreGive(m_flash);
        xSemaphoreGive(m_map);
        return GoalCommitResult::DebugEnded;
    }
    if (!validFix(latitude, longitude)) {
        xSemaphoreGive(m_flash);
        xSemaphoreGive(m_map);
        return GoalCommitResult::InvalidCoordinate;
    }
    if (!gps.setOriginAndGoal(latitude, longitude)) {
        xSemaphoreGive(m_flash);
        xSemaphoreGive(m_map);
        return GoalCommitResult::GpsConfigError;
    }
    if (!saveGoal(latitude, longitude)) {
        if (!gps.setOriginAndGoal(previous_latitude, previous_longitude))
            appSetFault(LOG_FAULT_GPS);
        xSemaphoreGive(m_flash);
        xSemaphoreGive(m_map);
        return GoalCommitResult::NvsError;
    }

    // 原点変更前に旧座標系の永続mapを消去する。
    const bool map_erased = flash.resetAllMaps();
    if (!map_erased) {
        if (!gps.setOriginAndGoal(previous_latitude, previous_longitude))
            appSetFault(LOG_FAULT_GPS);
        if (!saveGoal(previous_latitude, previous_longitude))
            appSetFault(LOG_FAULT_FLASH);
        xSemaphoreGive(m_flash);
        xSemaphoreGive(m_map);
        return GoalCommitResult::MapResetError;
    }

    for (size_t i = 0; i < AStar::MAP_BYTES; i++) grid_map[i] = 0xAA;
    grid_map_revision++;
    xQueueReset(mbx_cordinate);
    xQueueReset(mbx_gps_data);
    xQueueReset(mbx_target_cordinate);
    pp_path_count = 0;
    pp_state = PurePursuit::PathState{};

    coordinate_origin_lat_1e7 = static_cast<int32_t>(llround(latitude * 1e7));
    coordinate_origin_lon_1e7 = static_cast<int32_t>(llround(longitude * 1e7));
    coordinate_origin_revision++;

    Cordinate goal{};
    goal.timestamp_ms = millis();
    xQueueOverwrite(mbx_goal_cordinate, &goal);

    xSemaphoreGive(m_flash);
    xSemaphoreGive(m_map);
    return GoalCommitResult::Ok;
}

} // namespace

void taskGps(void *pvParameters)
{
    (void)pvParameters;
    const TickType_t period = pdMS_TO_TICKS(100);
    TickType_t last_wake = xTaskGetTickCount();
    bool gps_power_on = false;
    bool begin_result_logged = false;
    bool last_begin_result = false;
    uint32_t last_debug_ms = millis();
    GpsUartDiagnostics previous_uart_diagnostics{};

    uint32_t debug_fix_ms = 0;
    uint32_t debug_gps_now_ms = 0;
    uint8_t debug_sats = 0;
    double debug_latitude = 0.0;
    double debug_longitude = 0.0;
    bool debug_valid_fix = false;
    bool debug_xy_attempted = false;
    bool debug_xy_ok = false;
    int32_t debug_x_mm = 0;
    int32_t debug_y_mm = 0;
    int32_t debug_distance_mm = -1;
    float debug_heading_rad = -1.0f;
    bool debug_published = false;

    bool goal_averaging = false;
    uint32_t goal_average_start_ms = 0;
    double goal_lat_sum = 0.0;
    double goal_lon_sum = 0.0;
    uint32_t goal_sample_count = 0;
    uint32_t last_goal_fix_ms = 0;

    double initial_goal_lat = GPS_GOAL_LAT_DEG;
    double initial_goal_lon = GPS_GOAL_LON_DEG;
    loadSavedGoal(initial_goal_lat, initial_goal_lon);
    const bool initial_gps_config_ok =
        gps.setOriginAndGoal(initial_goal_lat, initial_goal_lon);
    notifyGpsDebug(initial_gps_config_ok
        ? "[GPS] setOriginAndGoal=OK\r\n"
        : "[GPS] setOriginAndGoal=FAILED\r\n");
    if (!initial_gps_config_ok)
        appSetFault(LOG_FAULT_GPS);
    double current_goal_lat = initial_goal_lat;
    double current_goal_lon = initial_goal_lon;

    Cordinate default_goal{};
    default_goal.timestamp_ms = millis();
    xQueueReset(mbx_cordinate);
    xQueueReset(mbx_gps_data);
    xQueueReset(mbx_target_cordinate);
    coordinate_origin_lat_1e7 = static_cast<int32_t>(llround(initial_goal_lat * 1e7));
    coordinate_origin_lon_1e7 = static_cast<int32_t>(llround(initial_goal_lon * 1e7));
    coordinate_origin_revision++;
    xQueueOverwrite(mbx_goal_cordinate, &default_goal);

    while (true) {
        vTaskDelayUntil(&last_wake, period);
        const uint32_t now_ms = millis();
        SystemState state{};
        if (xQueuePeek(mbx_system_state, &state, 0) != pdTRUE) continue;

        GpsCmd gps_cmd{};
        while (xQueueReceive(fifo_gps_cmd, &gps_cmd, 0) == pdTRUE) {
            if (gps_cmd.type != StartGoalAveraging || state != STATE_DEBUG) continue;
            // 再要求時は途中結果を破棄して測定窓を最初から開始する。
            goal_averaging = true;
            goal_average_start_ms = now_ms;
            goal_lat_sum = 0.0;
            goal_lon_sum = 0.0;
            goal_sample_count = 0;
            uint8_t sats = 0;
            double lat = 0.0, lon = 0.0;
            last_goal_fix_ms = gps.get(&sats, &lat, &lon);
            notifyStart();
        }

        if (goal_averaging && state != STATE_DEBUG) {
            goal_averaging = false;
            notifyFailure("debug_ended", goal_sample_count);
            queueGpsGoalResult(GPS_GOAL_RESULT_DEBUG_ENDED, goal_sample_count,
                               current_goal_lat, current_goal_lon);
        }

        // 原因調査中はAWAIT_SEQでもGPSを動作させ、電源投入直後から受信を確認する。
        if (state == STATE_GOAL) {
            if (gps_power_on) {
                gps.end();
                gps_power_on = false;
                begin_result_logged = false;
            }
        } else if (!gps_power_on) {
            const bool begin_ok = gps.begin();
            if (!begin_result_logged || begin_ok != last_begin_result) {
                notifyGpsDebug(begin_ok
                    ? "[GPS] begin=OK\r\n"
                    : "[GPS] begin=FAILED\r\n");
                begin_result_logged = true;
                last_begin_result = begin_ok;
            }
            if (begin_ok) gps_power_on = true;
        }

        debug_fix_ms = 0;
        debug_gps_now_ms = now_ms;
        debug_sats = 0;
        debug_latitude = 0.0;
        debug_longitude = 0.0;
        debug_valid_fix = false;
        debug_xy_attempted = false;
        debug_xy_ok = false;
        debug_x_mm = 0;
        debug_y_mm = 0;
        debug_distance_mm = -1;
        debug_heading_rad = -1.0f;
        debug_published = false;

        if (gps_power_on) {
            gps.poll();
            uint8_t sats = 0;
            double latitude = 0.0, longitude = 0.0;
            const uint32_t fix_ms = gps.get(&sats, &latitude, &longitude);
            // FIX時刻はpoll()中に更新されるため、鮮度判定時刻はget()後に取得する。
            debug_gps_now_ms = millis();
            debug_fix_ms = fix_ms;
            debug_sats = sats;
            debug_latitude = latitude;
            debug_longitude = longitude;
            debug_valid_fix = fix_ms != 0 && validFix(latitude, longitude);
            if (debug_valid_fix) {
                GpsData data{};
                data.latitude = latitude;
                data.longitude = longitude;
                data.sats_value = sats;
                data.last_update_time = fix_ms;
                debug_xy_attempted = true;
                debug_xy_ok = gps.convertXY(&latitude, &longitude, &data.x_mm, &data.y_mm);
                debug_x_mm = data.x_mm;
                debug_y_mm = data.y_mm;
                if (debug_xy_ok) {
                    data.distance_to_goal_mm = gps.getDistanceToGoal(&latitude, &longitude);
                    data.heading_to_goal_rad = gps.getHeadingToGoal(&latitude, &longitude);
                    debug_distance_mm = data.distance_to_goal_mm;
                    debug_heading_rad = data.heading_to_goal_rad;
                    if (data.distance_to_goal_mm >= 0 && data.heading_to_goal_rad >= 0.0f) {
                        data.is_valid = true;
                        xQueueOverwrite(mbx_gps_data, &data);
                        debug_published = true;
                    }
                }

                if (goal_averaging && sats >= GPS_GOAL_MIN_SATELLITES &&
                    fix_ms != last_goal_fix_ms &&
                    static_cast<int32_t>(fix_ms - goal_average_start_ms) >= 0) {
                    goal_lat_sum += latitude;
                    goal_lon_sum += longitude;
                    goal_sample_count++;
                    last_goal_fix_ms = fix_ms;
                }
            }
        }

#if GPS_DIAGNOSTIC_DEBUG_ENABLED
        if (static_cast<uint32_t>(now_ms - last_debug_ms) >= 1000U) {
            last_debug_ms = now_ms;
            const GpsUartDiagnostics uart_diagnostics = gps.getUartDiagnostics();
            const uint32_t rx_delta = uart_diagnostics.total_rx_bytes -
                                      previous_uart_diagnostics.total_rx_bytes;
            const uint32_t gga_delta = uart_diagnostics.gga_sentences -
                                       previous_uart_diagnostics.gga_sentences;
            const uint32_t rmc_delta = uart_diagnostics.rmc_sentences -
                                       previous_uart_diagnostics.rmc_sentences;
            const uint32_t other_delta = uart_diagnostics.other_lines -
                                         previous_uart_diagnostics.other_lines;
            const uint32_t overflow_delta = uart_diagnostics.line_overflows -
                                            previous_uart_diagnostics.line_overflows;
            const uint32_t checksum_ok_delta = uart_diagnostics.passed_checksums -
                                               previous_uart_diagnostics.passed_checksums;
            const uint32_t checksum_fail_delta = uart_diagnostics.failed_checksums -
                                                 previous_uart_diagnostics.failed_checksums;
            const uint32_t fix_sentence_delta = uart_diagnostics.sentences_with_fix -
                                                previous_uart_diagnostics.sentences_with_fix;
            previous_uart_diagnostics = uart_diagnostics;

            const uint32_t fix_age_ms = debug_fix_ms == 0
                ? 0U : static_cast<uint32_t>(debug_gps_now_ms - debug_fix_ms);
            const bool fix_fresh = debug_fix_ms != 0 &&
                                   fix_age_ms <= GPS_DATA_TIMEOUT_MS;
            const uint8_t sticky_faults = appGetFaultFlags();

            const char* current_status = "OK";
            if (!gps_power_on) current_status = "POWER_OFF";
            else if (rx_delta == 0) current_status = "NO_UART_DATA";
            else if (gga_delta + rmc_delta == 0) current_status = "NO_GGA_RMC";
            else if (checksum_fail_delta > 0 && checksum_ok_delta == 0)
                current_status = "NMEA_CHECKSUM_FAILED";
            else if (!debug_valid_fix) current_status = "NO_FIX";
            else if (!fix_fresh) current_status = "STALE_FIX";
            else if (debug_sats < GPS_GOAL_MIN_SATELLITES)
                current_status = "LOW_SATELLITES";
            else if (!debug_xy_ok) current_status = "CONVERT_XY_FAILED";
            else if (!debug_published) current_status = "DOWNSTREAM_FAILED";

            char line[320];
            int length = snprintf(
                line, sizeof(line),
                "[GPS UART] rx_bytes_per_sec=%lu total_rx_bytes=%lu\r\n",
                static_cast<unsigned long>(rx_delta),
                static_cast<unsigned long>(uart_diagnostics.total_rx_bytes));
            if (length > 0 && static_cast<size_t>(length) < sizeof(line))
                notifyGpsDebug(line);

            length = snprintf(
                line, sizeof(line),
                "[GPS NMEA] GGA=%lu RMC=%lu other=%lu checksum_ok=%lu checksum_failed=%lu "
                "fix_sentences=%lu overflow=%lu\r\n",
                static_cast<unsigned long>(gga_delta),
                static_cast<unsigned long>(rmc_delta),
                static_cast<unsigned long>(other_delta),
                static_cast<unsigned long>(checksum_ok_delta),
                static_cast<unsigned long>(checksum_fail_delta),
                static_cast<unsigned long>(fix_sentence_delta),
                static_cast<unsigned long>(overflow_delta));
            if (length > 0 && static_cast<size_t>(length) < sizeof(line))
                notifyGpsDebug(line);

            length = snprintf(
                line, sizeof(line),
                "[GPS] state=%s power=%u fix_ms=%lu fix_age_ms=%lu fresh=%u sats=%u "
                "sats_for_goal_ok=%u lat=%.8f lon=%.8f valid=%u current=%s "
                "sticky_fault_gps=%u fault_flags=0x%02X origin_goal_ok=%u\r\n",
                gpsStateName(state), gps_power_on ? 1U : 0U,
                static_cast<unsigned long>(debug_fix_ms),
                static_cast<unsigned long>(fix_age_ms), fix_fresh ? 1U : 0U,
                debug_sats, debug_sats >= GPS_GOAL_MIN_SATELLITES ? 1U : 0U,
                debug_latitude, debug_longitude, debug_valid_fix ? 1U : 0U,
                current_status, (sticky_faults & LOG_FAULT_GPS) ? 1U : 0U,
                sticky_faults, initial_gps_config_ok ? 1U : 0U);
            if (length > 0 && static_cast<size_t>(length) < sizeof(line))
                notifyGpsDebug(line);

            length = snprintf(
                line, sizeof(line),
                "[GPS] xy_attempted=%u xy_ok=%u x=%ld y=%ld dist=%ld heading=%.3f "
                "published=%u\r\n",
                debug_xy_attempted ? 1U : 0U, debug_xy_ok ? 1U : 0U,
                static_cast<long>(debug_x_mm), static_cast<long>(debug_y_mm),
                static_cast<long>(debug_distance_mm), debug_heading_rad,
                debug_published ? 1U : 0U);
            if (length > 0 && static_cast<size_t>(length) < sizeof(line))
                notifyGpsDebug(line);
        }
#endif

        if (!goal_averaging ||
            static_cast<uint32_t>(now_ms - goal_average_start_ms) < GPS_GOAL_AVERAGE_DURATION_MS) {
            continue;
        }

        goal_averaging = false;
        if (goal_sample_count < GPS_GOAL_MIN_SAMPLE_COUNT) {
            notifyFailure("insufficient_samples", goal_sample_count);
            queueGpsGoalResult(GPS_GOAL_RESULT_INSUFFICIENT_SAMPLES, goal_sample_count,
                               current_goal_lat, current_goal_lon);
            continue;
        }

        const double goal_lat = goal_lat_sum / static_cast<double>(goal_sample_count);
        const double goal_lon = goal_lon_sum / static_cast<double>(goal_sample_count);
        const GoalCommitResult commit_result = commitCoordinateOrigin(
            goal_lat, goal_lon, current_goal_lat, current_goal_lon);
        if (commit_result != GoalCommitResult::Ok) {
            if (commit_result == GoalCommitResult::MapResetError ||
                commit_result == GoalCommitResult::NvsError) appSetFault(LOG_FAULT_FLASH);
            const char* reason = commit_result == GoalCommitResult::NvsError ? "nvs_save" :
                                 commit_result == GoalCommitResult::InvalidCoordinate ? "invalid_coordinate" :
                                 commit_result == GoalCommitResult::GpsConfigError ? "gps_config" :
                                 commit_result == GoalCommitResult::DebugEnded ? "debug_ended" :
                                 "map_reset";
            notifyFailure(reason, goal_sample_count);
            TweGpsGoalResult result = GPS_GOAL_RESULT_MAP_RESET_ERROR;
            if (commit_result == GoalCommitResult::DebugEnded)
                result = GPS_GOAL_RESULT_DEBUG_ENDED;
            else if (commit_result == GoalCommitResult::InvalidCoordinate)
                result = GPS_GOAL_RESULT_INVALID_COORDINATE;
            else if (commit_result == GoalCommitResult::GpsConfigError)
                result = GPS_GOAL_RESULT_GPS_CONFIG_ERROR;
            else if (commit_result == GoalCommitResult::NvsError)
                result = GPS_GOAL_RESULT_NVS_ERROR;
            queueGpsGoalResult(result, goal_sample_count,
                               current_goal_lat, current_goal_lon);
            continue;
        }
        current_goal_lat = goal_lat;
        current_goal_lon = goal_lon;
        const AppEvent app_event{APP_EVENT_GPS_GOAL_UPDATED};
        if (xQueueSend(fifo_app_event, &app_event, 0) != pdTRUE)
            appSetFault(LOG_FAULT_QUEUE);

        queueGpsGoalResult(GPS_GOAL_RESULT_OK, goal_sample_count, goal_lat, goal_lon);
        notifySuccess(goal_sample_count, goal_lat, goal_lon);
    }
}
