#include "task.h"
#include "app_context.h"
#include "app_parameters.h"
#include <string.h>

namespace {

int16_t toInt16(float value)
{
    if (value > 32767.0f) return 32767;
    if (value < -32768.0f) return -32768;
    return static_cast<int16_t>(lroundf(value));
}

bool queueMapSnapshot()
{
    static FlashRequest request;
    request.type = SaveMap;
    request.map_addr = nullptr;
    if (xSemaphoreTake(m_map, pdMS_TO_TICKS(200)) != pdTRUE) return false;
    request.origin_revision = coordinate_origin_revision;
    memcpy(request.map_snapshot, grid_map, AStar::MAP_BYTES);
    xSemaphoreGive(m_map);
    const bool sent = xQueueSend(fifo_flash_req, &request, 0) == pdTRUE;
    if (!sent) appSetFault(LOG_FAULT_QUEUE);
    return sent;
}

} // namespace

void taskStuck(void *pvParameters)
{
    (void)pvParameters;
    const TickType_t period = pdMS_TO_TICKS(100);
    TickType_t last_wake = xTaskGetTickCount();

    bool map_dirty = false;
    bool goal_save_sent = false;
    bool stuck_event_sent = false;
    bool stuck_map_updated = false;
    uint32_t last_map_save_ms = millis();
    uint32_t stuck_start_ms = 0;
    uint32_t window_start_ms = 0;
    float expected_linear_mm = 0.0f;
    float actual_linear_mm = 0.0f;
    float expected_rotation_mm = 0.0f;
    float actual_rotation_mm = 0.0f;
    bool have_previous = false;
    Cordinate previous{};
    uint32_t observed_origin_revision = coordinate_origin_revision;
    SystemState previous_state = STATE_AWAIT_SEQ;

    while (true) {
        vTaskDelayUntil(&last_wake, period);
        const uint32_t now_ms = millis();
        if (observed_origin_revision != coordinate_origin_revision) {
            observed_origin_revision = coordinate_origin_revision;
            map_dirty = false;
            goal_save_sent = false;
            stuck_event_sent = false;
            stuck_map_updated = false;
            last_map_save_ms = now_ms;
            stuck_start_ms = 0;
            window_start_ms = 0;
            expected_linear_mm = actual_linear_mm = 0.0f;
            expected_rotation_mm = actual_rotation_mm = 0.0f;
            have_previous = false;
            previous = Cordinate{};
            StuckDiagnostics diagnostics{};
            diagnostics.timestamp_ms = now_ms;
            xQueueOverwrite(mbx_stuck_diagnostics, &diagnostics);
            continue;
        }
        SystemState state{};
        if (xQueuePeek(mbx_system_state, &state, 0) != pdTRUE) continue;

        const bool entered_navigation =
            state != previous_state &&
            (state == STATE_GPS_NAV || state == STATE_CAMERA_NAV);
        previous_state = state;
        if (entered_navigation) {
            have_previous = false;
            previous = Cordinate{};
            window_start_ms = 0;
            stuck_start_ms = 0;
            stuck_event_sent = false;
            stuck_map_updated = false;
            expected_linear_mm = actual_linear_mm = 0.0f;
            expected_rotation_mm = actual_rotation_mm = 0.0f;
            StuckDiagnostics diagnostics{};
            diagnostics.timestamp_ms = now_ms;
            xQueueOverwrite(mbx_stuck_diagnostics, &diagnostics);
            continue;
        }

        if (map_dirty && static_cast<uint32_t>(now_ms - last_map_save_ms) >= MAP_SAVE_INTERVAL_MS) {
            if (queueMapSnapshot()) {
                map_dirty = false;
                last_map_save_ms = now_ms;
            }
        }
        if (state == STATE_GOAL) {
            if (map_dirty && !goal_save_sent && queueMapSnapshot()) {
                map_dirty = false;
                goal_save_sent = true;
                last_map_save_ms = now_ms;
            }
        } else {
            goal_save_sent = false;
        }

        const bool navigation_state = state == STATE_GPS_NAV || state == STATE_CAMERA_NAV;
        Cordinate current{};
        JogData jog{};
        if (!navigation_state ||
            xQueuePeek(mbx_cordinate, &current, 0) != pdTRUE ||
            xQueuePeek(mbx_can_jog_cmd, &jog, 0) != pdTRUE ||
            static_cast<uint32_t>(now_ms - jog.timestamp_ms) >= jog.duration_ms ||
            (current.source_flags & CORD_SRC_ENCODER) == 0) {
            have_previous = false;
            window_start_ms = 0;
            stuck_start_ms = 0;
            stuck_event_sent = false;
            stuck_map_updated = false;
            StuckDiagnostics diagnostics{};
            diagnostics.timestamp_ms = now_ms;
            xQueueOverwrite(mbx_stuck_diagnostics, &diagnostics);
            continue;
        }
        if (!have_previous) {
            previous = current;
            have_previous = true;
            window_start_ms = now_ms;
            continue;
        }
        if (current.timestamp_ms == previous.timestamp_ms) continue;

        const uint32_t dt_ms = static_cast<uint32_t>(current.timestamp_ms - previous.timestamp_ms);
        if (dt_ms == 0 || dt_ms > ENCODER_DATA_TIMEOUT_MS) {
            previous = current;
            window_start_ms = now_ms;
            expected_linear_mm = actual_linear_mm = 0.0f;
            expected_rotation_mm = actual_rotation_mm = 0.0f;
            continue;
        }

        const float dt_s = static_cast<float>(dt_ms) / 1000.0f;
        const float delta_left = static_cast<float>(current.encoder_left_mm - previous.encoder_left_mm);
        const float delta_right = static_cast<float>(current.encoder_right_mm - previous.encoder_right_mm);
        previous = current;

        if (fabsf(jog.velocity_mm_s) >= STUCK_MIN_LINEAR_SPEED_MM_S) {
            expected_linear_mm += fabsf(jog.velocity_mm_s) * dt_s;
            actual_linear_mm += fabsf(0.5f * (delta_left + delta_right));
        }
        if (fabsf(jog.omega_rad_s) >= STUCK_MIN_ANGULAR_SPEED_RAD_S) {
            expected_rotation_mm += fabsf(jog.omega_rad_s) * (CORD_TRACK_WIDTH_MM * 0.5f) * dt_s;
            actual_rotation_mm += fabsf(0.5f * (delta_right - delta_left));
        }

        if (static_cast<uint32_t>(now_ms - window_start_ms) < STUCK_EVALUATION_WINDOW_MS) continue;

        const float linear_limit = fmaxf(STUCK_MIN_ACTUAL_TRAVEL_MM,
            expected_linear_mm * STUCK_ACTUAL_TO_EXPECTED_RATIO);
        const float rotation_limit = fmaxf(STUCK_MIN_ACTUAL_TRAVEL_MM,
            expected_rotation_mm * STUCK_ACTUAL_TO_EXPECTED_RATIO);
        const bool linear_stalled = expected_linear_mm >= STUCK_MIN_EXPECTED_TRAVEL_MM &&
                                    actual_linear_mm < linear_limit;
        const bool rotation_stalled = expected_rotation_mm >= STUCK_MIN_EXPECTED_TRAVEL_MM &&
                                      actual_rotation_mm < rotation_limit;
        const bool stalled = linear_stalled || rotation_stalled;

        if (stalled && stuck_start_ms == 0) stuck_start_ms = now_ms;
        StuckDiagnostics diagnostics{};
        diagnostics.reason = (linear_stalled ? STUCK_REASON_LINEAR : 0) |
                             (rotation_stalled ? STUCK_REASON_ROTATION : 0);
        const uint32_t stuck_duration = now_ms - stuck_start_ms;
        diagnostics.duration_ms = stalled
            ? static_cast<uint16_t>(stuck_duration > UINT16_MAX ? UINT16_MAX : stuck_duration) : 0;
        diagnostics.expected_linear_mm = toInt16(expected_linear_mm);
        diagnostics.actual_linear_mm = toInt16(actual_linear_mm);
        diagnostics.expected_rotation_mm = toInt16(expected_rotation_mm);
        diagnostics.actual_rotation_mm = toInt16(actual_rotation_mm);
        diagnostics.timestamp_ms = now_ms;
        xQueueOverwrite(mbx_stuck_diagnostics, &diagnostics);

        window_start_ms = now_ms;
        expected_linear_mm = actual_linear_mm = 0.0f;
        expected_rotation_mm = actual_rotation_mm = 0.0f;

        if (!stalled) {
            stuck_start_ms = 0;
            stuck_event_sent = false;
            stuck_map_updated = false;
            continue;
        }
        if (static_cast<uint32_t>(now_ms - stuck_start_ms) < STUCK_DURATION_MS) continue;

        if (!stuck_map_updated && xSemaphoreTake(m_map, pdMS_TO_TICKS(200)) == pdTRUE) {
            const AStar::GridPos cell = AStar::worldToGrid(
                static_cast<float>(current.x_mm), static_cast<float>(current.y_mm), astar_config);
            AStar::setCell(grid_map, cell.x, cell.y, AStar::CELL_BLOCKED);
            grid_map_revision++;
            xSemaphoreGive(m_map);
            map_dirty = true;
            stuck_map_updated = true;
        }
        if (!stuck_event_sent) {
            StateCmd cmd{StuckDetected};
            stuck_event_sent = xQueueSend(fifo_system_cmd, &cmd, pdMS_TO_TICKS(100)) == pdTRUE;
            if (!stuck_event_sent) appSetFault(LOG_FAULT_QUEUE);
        }
    }
}
