#include "task.h"
#include "app_context.h"
#include "app_parameters.h"

namespace {

int16_t compress100mm(int32_t value_mm)
{
    int32_t value = value_mm / 100;
    if (value > INT16_MAX) value = INT16_MAX;
    if (value < INT16_MIN) value = INT16_MIN;
    return static_cast<int16_t>(value);
}

} // namespace

void taskLog(void *pvParameters)
{
    (void)pvParameters;
    const TickType_t xDelay = pdMS_TO_TICKS(100);
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint32_t message_number = 0;
    uint8_t flash_ticks = 0;
    uint16_t pending_event_flags = 0;
    SystemState previous_state = STATE_AWAIT_SEQ;

    while (true) {
        vTaskDelayUntil(&xLastWakeTime, xDelay);
        SystemState state{};
        if (xQueuePeek(mbx_system_state, &state, 0) != pdTRUE) continue;

        AppEvent event{};
        while (xQueueReceive(fifo_app_event, &event, 0) == pdTRUE)
            pending_event_flags |= event.flags;

        EspLogPacket log{};
        log.log_version = ESP_LOG_VERSION;
        log.message_number = ++message_number;
        log.timestamp_ms = millis();
        log.system_state = static_cast<uint8_t>(state);
        log.event_flags = pending_event_flags;

        JogData jog{};
        if (xQueuePeek(mbx_can_jog_cmd, &jog, 0) == pdTRUE &&
            static_cast<uint32_t>(log.timestamp_ms - jog.timestamp_ms) < jog.duration_ms) {
            log.jog_velocity_mm_s = static_cast<int16_t>(jog.velocity_mm_s);
            log.jog_omega_rad_s_x100 = static_cast<int16_t>(jog.omega_rad_s * 100.0f);
            log.jog_duration_ms = jog.duration_ms;
        }

        SensorData sensor{};
        if (xQueuePeek(mbx_can_sensor, &sensor, 0) == pdTRUE &&
            log.timestamp_ms - sensor.timestamp_ms < SENSOR_DATA_TIMEOUT_MS) {
            log.valid_flags |= LOG_VALID_SENSOR;
            log.acc_x_1e3 = static_cast<int16_t>(sensor.acc_x * 1000.0f);
            log.acc_y_1e3 = static_cast<int16_t>(sensor.acc_y * 1000.0f);
            log.acc_z_1e3 = static_cast<int16_t>(sensor.acc_z * 1000.0f);
            log.pressure_pa = sensor.atm;
        }

        GpsData gps_data{};
        if (xQueuePeek(mbx_gps_data, &gps_data, 0) == pdTRUE && gps_data.is_valid &&
            log.timestamp_ms - gps_data.last_update_time < GPS_DATA_TIMEOUT_MS) {
            log.valid_flags |= LOG_VALID_GPS;
            log.lat_1e7 = static_cast<int32_t>(gps_data.latitude * 1e7);
            log.lng_1e7 = static_cast<int32_t>(gps_data.longitude * 1e7);
            log.gps_x_mm = gps_data.x_mm;
            log.gps_y_mm = gps_data.y_mm;
            log.distance_to_goal_mm = gps_data.distance_to_goal_mm;
            log.heading_to_goal_deg_1e2 = static_cast<uint16_t>(
                gps_data.heading_to_goal_rad * 180.0f / M_PI * 100.0f);
        }

        EncoderData encoder{};
        if (xQueuePeek(mbx_can_encoder, &encoder, 0) == pdTRUE &&
            log.timestamp_ms - encoder.timestamp_ms < ENCODER_DATA_TIMEOUT_MS) {
            log.valid_flags |= LOG_VALID_ENCODER;
            log.encoder_left_mm = encoder.left_mm;
            log.encoder_right_mm = encoder.right_mm;
        }

        HeadingData heading{};
        if (xQueuePeek(mbx_can_heading, &heading, 0) == pdTRUE &&
            log.timestamp_ms - heading.timestamp_ms < HEADING_TIMEOUT_MS) {
            log.valid_flags |= LOG_VALID_HEADING;
            log.heading_deg_1e2 = static_cast<uint16_t>(
                heading.heading_rad * 180.0f / M_PI * 100.0f);
        }

        Cordinate pos{};
        if (xQueuePeek(mbx_cordinate, &pos, 0) == pdTRUE &&
            log.timestamp_ms - pos.timestamp_ms < CORDINATE_TIMEOUT_MS) {
            log.valid_flags |= LOG_VALID_CORDINATE;
            log.x_mm = pos.x_mm;
            log.y_mm = pos.y_mm;
            const AStar::GridPos cell = AStar::worldToGrid(pos.x_mm, pos.y_mm, astar_config);
            log.cell_x = cell.x;
            log.cell_y = cell.y;
        }

        Cordinate target{};
        if (xQueuePeek(mbx_target_cordinate, &target, 0) == pdTRUE &&
            log.timestamp_ms - target.timestamp_ms < TARGET_CORDINATE_TIMEOUT_MS) {
            log.valid_flags |= LOG_VALID_DYNAMIC_TARGET;
            log.target_x_mm = target.x_mm;
            log.target_y_mm = target.y_mm;
        }

        AttitudeData attitude{};
        if (xQueuePeek(mbx_attitude, &attitude, 0) == pdTRUE &&
            log.timestamp_ms - attitude.timestamp_ms < SENSOR_DATA_TIMEOUT_MS) {
            log.valid_flags |= LOG_VALID_ATTITUDE;
            log.attitude = static_cast<uint8_t>(attitude.attitude);
        }

        log.goal_lat_1e7 = coordinate_origin_lat_1e7;
        log.goal_lon_1e7 = coordinate_origin_lon_1e7;
        log.coordinate_origin_revision = static_cast<uint16_t>(coordinate_origin_revision);

        RaspCamFrame cam{};
        if (rasp.peekCamFrame(cam) && rasp.isCameraLinkValid()) {
            log.valid_flags |= LOG_VALID_CAMERA;
            log.cam_target_found = cam.target_found;
            log.cam_occupancy_permille = cam.occupancy_permille;
            log.cam_angle_error_deg10 = cam.angle_error_deg10;
        }

        StuckDiagnostics stuck{};
        if (xQueuePeek(mbx_stuck_diagnostics, &stuck, 0) == pdTRUE) {
            log.stuck_reason = stuck.reason;
            log.stuck_duration_ms = stuck.duration_ms;
            log.expected_linear_mm = stuck.expected_linear_mm;
            log.actual_linear_mm = stuck.actual_linear_mm;
            log.expected_rotation_mm = stuck.expected_rotation_mm;
            log.actual_rotation_mm = stuck.actual_rotation_mm;
        }

        NavDiagnostics nav{};
        if (xQueuePeek(mbx_nav_diagnostics, &nav, 0) == pdTRUE) {
            log.astar_result = nav.astar_result;
            log.path_count = nav.path_count;
            log.current_path_index = nav.current_path_index;
            log.pp_heading_error_deg_1e2 = nav.pp_heading_error_deg_1e2;
        }

        const bool navigation_active = state == STATE_GPS_NAV || state == STATE_ESCAPE ||
                                       state == STATE_CAMERA_NAV || state == STATE_DEBUG;
        log.fault_flags = appGetFaultFlags();
        if (navigation_active &&
            (log.valid_flags & (LOG_VALID_HEADING | LOG_VALID_ENCODER | LOG_VALID_SENSOR)) == 0)
            log.fault_flags |= LOG_FAULT_CAN;
        if (navigation_active && (log.valid_flags & LOG_VALID_GPS) == 0)
            log.fault_flags |= LOG_FAULT_GPS;
        if ((state == STATE_CAMERA_NAV || state == STATE_DEBUG) && !rasp.isCameraLinkValid())
            log.fault_flags |= LOG_FAULT_RASPBERRY;
        if (!app_flash_ready) log.fault_flags |= LOG_FAULT_FLASH;

        TweLogPacket twe_log{};
        twe_log.message_number = static_cast<uint16_t>(log.message_number);
        int8_t active_file = -1;
        if (xQueuePeek(mbx_active_log_file_idx, &active_file, 0) == pdTRUE)
            twe_log.flash_file_index = active_file;
        else
            twe_log.flash_file_index = -1;
        twe_log.timestamp_ms = log.timestamp_ms;
        twe_log.system_state = log.system_state;
        twe_log.gps_nav_flags = (log.valid_flags & LOG_VALID_GPS) != 0;
        twe_log.encoder_nav_flags = (log.valid_flags & LOG_VALID_ENCODER) != 0;
        twe_log.mag_nav_flags = (log.valid_flags & LOG_VALID_HEADING) != 0;
        twe_log.cam_nav_flags = (log.valid_flags & LOG_VALID_CAMERA) != 0;
        twe_log.lat_1e7 = log.lat_1e7;
        twe_log.lng_1e7 = log.lng_1e7;
        twe_log.x_mm = log.x_mm;
        twe_log.y_mm = log.y_mm;
        twe_log.heading_deg_1e2 = log.heading_deg_1e2;
        twe_log.acc_x_1e3 = log.acc_x_1e3;
        twe_log.acc_y_1e3 = log.acc_y_1e3;
        twe_log.acc_z_1e3 = log.acc_z_1e3;
        twe_log.pressure_pa = log.pressure_pa;
        twe_log.jog_velocity_mm_s = log.jog_velocity_mm_s;
        twe_log.jog_omega_rad_s_x100 = log.jog_omega_rad_s_x100;
        twe_log.jog_duration_ms = log.jog_duration_ms;
        twe_log.rasp_power_state = static_cast<uint8_t>(rasp.getPowerState());
        twe_log.cam_target_found = log.cam_target_found;
        twe_log.cam_occupancy_permille = log.cam_occupancy_permille;
        twe_log.cam_angle_error_deg10 = log.cam_angle_error_deg10;
        twe_log.attitude = log.attitude;
        twe_log.valid_flags = log.valid_flags;
        twe_log.coordinate_origin_revision = log.coordinate_origin_revision;
        twe_log.target_x_100mm = compress100mm(log.target_x_mm);
        twe_log.target_y_100mm = compress100mm(log.target_y_mm);
        twe_log.event_flags = log.event_flags;
        twe_log.stuck_reason = log.stuck_reason;
        twe_log.astar_result = log.astar_result;
        twe_log.path_count = log.path_count;
        twe_log.fault_flags = log.fault_flags;
        xQueueOverwrite(mbx_twe_log_packet, &twe_log);

        bool should_queue_flash_log = pending_event_flags != 0;
        if (state == STATE_GOAL) {
            // GOAL transition is saved once; periodic permanent writes stay disabled.
            should_queue_flash_log |= previous_state != STATE_GOAL;
        } else if (++flash_ticks >= FLASH_LOG_PERIOD) {
            should_queue_flash_log = true;
        }
        if (should_queue_flash_log) {
            if (xQueueSend(fifo_flash_log_packet, &log, 0) == pdTRUE) {
                flash_ticks = 0;
                pending_event_flags = 0;
            } else {
                appSetFault(LOG_FAULT_QUEUE);
            }
        }
        previous_state = state;
    }
}
