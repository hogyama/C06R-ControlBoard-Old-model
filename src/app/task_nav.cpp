#include "task.h"
#include "app_context.h"
#include "app_types.h"
#include "app_parameters.h"
#include "algorithm/pure_pursuit.h"
#include "algorithm/Astar.h"

namespace {

void publishDynamicTarget(const Cordinate& current, uint32_t now_ms)
{
    if (pp_path_count == 0) return;

    size_t nearest_index = 0;
    float nearest_distance = INFINITY;
    for (size_t i = 0; i < pp_path_count; i++) {
        const float dx = pp_path[i].x_mm - static_cast<float>(current.x_mm);
        const float dy = pp_path[i].y_mm - static_cast<float>(current.y_mm);
        const float distance = sqrtf(dx * dx + dy * dy);
        if (distance < nearest_distance) {
            nearest_distance = distance;
            nearest_index = i;
        }
    }

    size_t selected_index = pp_path_count - 1;
    for (size_t i = nearest_index; i < pp_path_count; i++) {
        const float dx = pp_path[i].x_mm - static_cast<float>(current.x_mm);
        const float dy = pp_path[i].y_mm - static_cast<float>(current.y_mm);
        if (sqrtf(dx * dx + dy * dy) >= NAV_DYNAMIC_TARGET_DISTANCE_MM) {
            selected_index = i;
            break;
        }
    }

    const float dx = pp_path[selected_index].x_mm - static_cast<float>(current.x_mm);
    const float dy = pp_path[selected_index].y_mm - static_cast<float>(current.y_mm);
    Cordinate target{};
    target.x_mm = static_cast<int32_t>(lroundf(pp_path[selected_index].x_mm));
    target.y_mm = static_cast<int32_t>(lroundf(pp_path[selected_index].y_mm));
    target.heading_rad = atan2f(dy, dx);
    target.timestamp_ms = now_ms;
    xQueueOverwrite(mbx_target_cordinate, &target);
}

} // namespace

void taskNav(void *pvParameters)
{
    const TickType_t xDelay = pdMS_TO_TICKS(100);
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    if (xSemaphoreTake(m_map, pdMS_TO_TICKS(500)) == pdTRUE) {
        for (size_t i = 0; i < AStar::MAP_BYTES; i++) grid_map[i] = 0xAA;
        grid_map_revision++;
        xSemaphoreGive(m_map);
    }
    astar_config.cell_size_mm = 250.0f;
    astar_config.allow_unknown = true;
    astar_config.allow_diagonal = true;
    astar_config.simplify_path = true;

    astar_config.unknown_extra_cost = 5;
    
    astar_config.visited_extra_cost = 0;

    pp_config.lookahead_distance_mm = 700.0f;
    pp_config.base_speed_mm_s = 300.0f;
    pp_config.min_speed_mm_s = 80.0f;
    pp_config.max_speed_mm_s = 600.0f;
    pp_config.wheel_base_mm = 120.0f;
    pp_config.goal_tolerance_mm = 300.0f;
    pp_config.turn_slow_gain = 1.5f;
    pp_config.max_turn_rate_rad_s = 4.0f;

    pp_path_count = 0;
    pp_state = PurePursuit::PathState();
        
    bool map_load_requested = false;

    uint32_t last_plan_ms = 0;
    uint32_t last_planned_map_revision = UINT32_MAX;

    AStar::GridPos last_start_cell = {0, 0};
    AStar::GridPos last_goal_cell = {0, 0};

    bool has_last_cell = false;
    int32_t last_goal_x_mm = 0;
    int32_t last_goal_y_mm = 0;
    uint32_t observed_origin_revision = 0;
    NavDiagnostics nav_diagnostics{};
    SystemState previous_state = STATE_AWAIT_SEQ;

    while (true)
    {
        vTaskDelayUntil(&xLastWakeTime, xDelay);

        if (!map_load_requested && coordinate_origin_revision != 0) {
            static FlashRequest flash_req{};
            flash_req.type = FlashReqType::LoadLatestMap;
            flash_req.map_addr = grid_map;
            flash_req.origin_revision = coordinate_origin_revision;
            if (xQueueSend(fifo_flash_req, &flash_req, pdMS_TO_TICKS(100)) == pdTRUE) {
                map_load_requested = true;
            } else {
                appSetFault(LOG_FAULT_QUEUE);
                LedCmd led{LedPattern::BlinkFast};
                xQueueOverwrite(mbx_flash_led_state, &led);
            }
        }

        if (observed_origin_revision != coordinate_origin_revision) {
            observed_origin_revision = coordinate_origin_revision;
            pp_path_count = 0;
            pp_state = PurePursuit::PathState();
            has_last_cell = false;
            last_plan_ms = 0;
            last_planned_map_revision = UINT32_MAX;
            xQueueReset(mbx_target_cordinate);
            nav_diagnostics = NavDiagnostics{};
            nav_diagnostics.timestamp_ms = millis();
            xQueueOverwrite(mbx_nav_diagnostics, &nav_diagnostics);
            continue;
        }

        SystemState state;
        if (xQueuePeek(mbx_system_state, &state, 0) != pdTRUE) continue;

        if (state == STATE_GPS_NAV && previous_state != STATE_GPS_NAV) {
            pp_path_count = 0;
            pp_state = PurePursuit::PathState();
            has_last_cell = false;
            last_plan_ms = 0;
            last_planned_map_revision = UINT32_MAX;
            xQueueReset(mbx_target_cordinate);
            xQueueReset(mbx_can_jog_cmd);
            nav_diagnostics = NavDiagnostics{};
            nav_diagnostics.timestamp_ms = millis();
            xQueueOverwrite(mbx_nav_diagnostics, &nav_diagnostics);
        }
        previous_state = state;

        if (state != STATE_GPS_NAV)
        {
            pp_path_count = 0;
            pp_state = PurePursuit::PathState();
            has_last_cell = false;
            xQueueReset(mbx_target_cordinate);
            nav_diagnostics = NavDiagnostics{};
            nav_diagnostics.timestamp_ms = millis();
            xQueueOverwrite(mbx_nav_diagnostics, &nav_diagnostics);
            continue;
        }

        Cordinate cordinate;
        if (xQueuePeek(mbx_cordinate, &cordinate, 0) != pdTRUE) continue;
        if(millis() - cordinate.timestamp_ms > CORDINATE_TIMEOUT_MS) continue;

        HeadingData heading_data;
        if (xQueuePeek(mbx_can_heading, &heading_data, 0) != pdTRUE) continue;
        if(millis() - heading_data.timestamp_ms > HEADING_TIMEOUT_MS) continue;

        Cordinate goal_cordinate;
        if (xQueuePeek(mbx_goal_cordinate, &goal_cordinate, 0) != pdTRUE) continue;

        
        GpsData gps_data;
        if (xQueuePeek(mbx_gps_data, &gps_data, 0) != pdTRUE) continue;
        if(millis() - gps_data.last_update_time > GPS_DATA_TIMEOUT_MS) continue;
        if(!gps_data.is_valid) continue;
        if(gps_data.distance_to_goal_mm < GPS_TO_CAMERA_THRESHOLD_MM){
            StateCmd cmd = {};
            cmd.type = StateCmdType::GpsNavFinished;
            if (xQueueSend(fifo_system_cmd, &cmd, pdMS_TO_TICKS(50)) != pdTRUE)
                appSetFault(LOG_FAULT_QUEUE);
            continue;
        }
        
        
        
        AStar::GridPos start_cell =
            AStar::worldToGrid(
                static_cast<float>(cordinate.x_mm),
                static_cast<float>(cordinate.y_mm),
                astar_config
            );

        AStar::GridPos goal_cell =
            AStar::worldToGrid(
                static_cast<float>(goal_cordinate.x_mm),
                static_cast<float>(goal_cordinate.y_mm),
                astar_config
            );

        const uint32_t now_ms = millis();
        uint32_t current_map_revision = last_planned_map_revision;
        if (xSemaphoreTake(m_map, pdMS_TO_TICKS(50)) == pdTRUE) {
            current_map_revision = grid_map_revision;
            xSemaphoreGive(m_map);
        }

        bool need_replan = false;
        
        if (pp_path_count == 0)
        {
            need_replan = true;
        }
        
        if (!has_last_cell ||
            goal_cell.x != last_goal_cell.x ||
            goal_cell.y != last_goal_cell.y ||
            goal_cordinate.x_mm != last_goal_x_mm ||
            goal_cordinate.y_mm != last_goal_y_mm)
        {
            need_replan = true;
        }
        
        if (!has_last_cell ||
            start_cell.x != last_start_cell.x ||
            start_cell.y != last_start_cell.y)
        {
            
            if (static_cast<uint32_t>(now_ms - last_plan_ms) >= 1000U)
            {
                need_replan = true;
            }
        }

        if (current_map_revision != last_planned_map_revision) need_replan = true;
 
        if (static_cast<uint32_t>(now_ms - last_plan_ms) >= 1000U)
        {
            need_replan = true;
        }

        
        
        
        if (need_replan)
        {
            AStar::Result astar_result{};
            bool map_locked = xSemaphoreTake(m_map, pdMS_TO_TICKS(500)) == pdTRUE;
            if (map_locked) {
                current_map_revision = grid_map_revision;
                astar_result = AStar::findPathFromWorldForPurePursuit(
                    grid_map,
                    static_cast<float>(cordinate.x_mm),
                    static_cast<float>(cordinate.y_mm),
                    static_cast<float>(goal_cordinate.x_mm),
                    static_cast<float>(goal_cordinate.y_mm),
                    pp_path,
                    128,
                    grid_path,
                    128,
                    astar_work,
                    astar_config);
                xSemaphoreGive(m_map);
            }

            last_plan_ms = now_ms;
            last_planned_map_revision = current_map_revision;
            last_start_cell = start_cell;
            last_goal_cell = goal_cell;
            last_goal_x_mm = goal_cordinate.x_mm;
            last_goal_y_mm = goal_cordinate.y_mm;
            has_last_cell = true;

            if (map_locked && astar_result.found)
            {
                pp_path_count = astar_result.path_count;
                nav_diagnostics.astar_result = ASTAR_LOG_FOUND;
                nav_diagnostics.path_count = static_cast<uint8_t>(
                    pp_path_count > UINT8_MAX ? UINT8_MAX : pp_path_count);

                
                pp_state = PurePursuit::PathState();
            }
            else
            {
                pp_path_count = 0;
                nav_diagnostics.astar_result = map_locked
                    ? ASTAR_LOG_NO_PATH : ASTAR_LOG_MAP_LOCK_TIMEOUT;
                nav_diagnostics.path_count = 0;
                nav_diagnostics.current_path_index = 0;
                nav_diagnostics.pp_heading_error_deg_1e2 = 0;
                nav_diagnostics.timestamp_ms = now_ms;
                xQueueOverwrite(mbx_nav_diagnostics, &nav_diagnostics);
                xQueueReset(mbx_target_cordinate);

                JogData stop_data;
                stop_data.velocity_mm_s = 0.0f;
                stop_data.omega_rad_s = 0.0f;
                stop_data.duration_ms = 200;
                stop_data.timestamp_ms =
                    millis();

                xQueueOverwrite(mbx_can_jog_cmd, &stop_data);

                continue;
            }
        }

        if (pp_path_count == 0)
        {
            JogData stop_data;
            stop_data.velocity_mm_s = 0.0f;
            stop_data.omega_rad_s = 0.0f;
            stop_data.duration_ms = 200;
            stop_data.timestamp_ms =
                millis();
            xQueueOverwrite(mbx_can_jog_cmd, &stop_data);
            continue;
        }

        publishDynamicTarget(cordinate, millis());

        PurePursuit::Pose pose;
        pose.x_mm = static_cast<float>(cordinate.x_mm);
        pose.y_mm = static_cast<float>(cordinate.y_mm);

        pose.yaw_rad = static_cast<float>(cordinate.heading_rad);

        PurePursuit::Output pp_out =
            PurePursuit::calculatePathFollowing(
                pose,
                pp_path,
                pp_path_count,
                pp_state,
                pp_config
            );

        nav_diagnostics.path_count = static_cast<uint8_t>(
            pp_path_count > UINT8_MAX ? UINT8_MAX : pp_path_count);
        nav_diagnostics.current_path_index = static_cast<uint8_t>(
            pp_out.nearest_index > UINT8_MAX ? UINT8_MAX : pp_out.nearest_index);
        float heading_error = pp_out.relative_angle_rad * 180.0f / M_PI * 100.0f;
        if (heading_error > 32767.0f) heading_error = 32767.0f;
        if (heading_error < -32768.0f) heading_error = -32768.0f;
        nav_diagnostics.pp_heading_error_deg_1e2 = static_cast<int16_t>(lroundf(heading_error));
        nav_diagnostics.timestamp_ms = millis();
        xQueueOverwrite(mbx_nav_diagnostics, &nav_diagnostics);
        
        JogData jog_data;

        if (!pp_out.valid || pp_out.reached_goal)
        {
            jog_data.velocity_mm_s = 0.0f;
            jog_data.omega_rad_s = 0.0f;
        }
        else
        {
            jog_data.velocity_mm_s = pp_out.linear_velocity_mm_s;
            jog_data.omega_rad_s = pp_out.angular_velocity_rad_s;
        }

        
        jog_data.duration_ms = 200;

        jog_data.timestamp_ms =
            millis();

        xQueueOverwrite(mbx_can_jog_cmd, &jog_data);
    }
}
