// app_context.cpp
#include "app_context.h"

SrvCan can;
SrvFlash flash;
SrvGps gps;
SrvRasp rasp(SrvRasp::Config{});
SrvTwe twe;

SemaphoreHandle_t m_flash = nullptr;
SemaphoreHandle_t m_map = nullptr;
volatile bool app_flash_ready = false;
volatile uint32_t coordinate_origin_revision = 0;
volatile int32_t coordinate_origin_lat_1e7 = 0;
volatile int32_t coordinate_origin_lon_1e7 = 0;
QueueHandle_t mbx_gps_data = nullptr;
QueueHandle_t mbx_can_heading = nullptr;
QueueHandle_t mbx_can_sensor = nullptr;
QueueHandle_t mbx_can_encoder = nullptr;
QueueHandle_t mbx_cordinate = nullptr;
QueueHandle_t mbx_attitude = nullptr;
QueueHandle_t mbx_goal_cordinate = nullptr;
QueueHandle_t mbx_target_cordinate = nullptr;
QueueHandle_t mbx_system_state = nullptr;
QueueHandle_t mbx_active_log_file_idx = nullptr;
QueueHandle_t mbx_flash_led_state = nullptr;
QueueHandle_t mbx_flash_debug_state = nullptr;
QueueHandle_t mbx_twe_log_packet = nullptr;
QueueHandle_t mbx_stuck_diagnostics = nullptr;
QueueHandle_t mbx_nav_diagnostics = nullptr;
QueueHandle_t fifo_system_cmd = nullptr;
QueueHandle_t fifo_gps_cmd = nullptr;
QueueHandle_t fifo_app_event = nullptr;
QueueHandle_t fifo_twe_gps_goal_event = nullptr;
QueueHandle_t fifo_can_char_cmd = nullptr;
QueueHandle_t mbx_can_jog_cmd = nullptr;
QueueHandle_t fifo_flash_req = nullptr;
QueueHandle_t fifo_flash_log_packet = nullptr;

namespace {
portMUX_TYPE fault_mux = portMUX_INITIALIZER_UNLOCKED;
uint8_t sticky_fault_flags = 0;
}

void appSetFault(uint8_t flags)
{
    portENTER_CRITICAL(&fault_mux);
    sticky_fault_flags |= flags;
    portEXIT_CRITICAL(&fault_mux);
}

uint8_t appGetFaultFlags()
{
    portENTER_CRITICAL(&fault_mux);
    const uint8_t flags = sticky_fault_flags;
    portEXIT_CRITICAL(&fault_mux);
    return flags;
}

bool appInitQueues()
{
    /* Queue inventory:
     * mbx_gps_data/can_heading/can_sensor/can_encoder (1): sensor latest, Overwrite/Peek
     * mbx_cordinate/attitude (1): navigation latest, Overwrite/Peek
     * mbx_goal_cordinate (1): GPS final destination, Overwrite/Peek
     * mbx_target_cordinate (1): dynamic A* path target, Overwrite/Peek
     * mbx_system_state (1): current state, Overwrite/Peek
     * mbx_active_log_file_idx/flash_led_state/flash_debug_state/twe_log_packet (1): status latest, Overwrite/Peek
     * mbx_stuck_diagnostics/nav_diagnostics (1): latest diagnostics, Overwrite/Peek
     * mbx_can_jog_cmd (1): latest Jog only, Overwrite/Peek (expired data is Reset)
     * fifo_system_cmd (10): ordered state events, Send/Receive
     * fifo_gps_cmd (3): GPS control requests, Send/Receive
     * fifo_app_event (16): ordered one-shot log events, Send/Receive
     * fifo_twe_gps_goal_event (2): GPS goal update events, Send/Receive
     * fifo_can_char_cmd (10): ordered CAN character commands, Send/Receive
     * fifo_flash_req (5): ordered Flash requests with map snapshots, Send/Receive
     * fifo_flash_log_packet (10): ordered log records, Send/Receive
     */
    m_flash = xSemaphoreCreateMutex();
    m_map = xSemaphoreCreateMutex();
    mbx_gps_data = xQueueCreate(1, sizeof(GpsData));
    mbx_can_heading = xQueueCreate(1, sizeof(HeadingData));
    mbx_can_sensor = xQueueCreate(1, sizeof(SensorData));
    mbx_can_encoder = xQueueCreate(1, sizeof(EncoderData));
    mbx_cordinate = xQueueCreate(1, sizeof(Cordinate));
    mbx_attitude = xQueueCreate(1, sizeof(AttitudeData));
    mbx_goal_cordinate = xQueueCreate(1, sizeof(Cordinate));
    mbx_target_cordinate = xQueueCreate(1, sizeof(Cordinate));

    mbx_system_state = xQueueCreate(1, sizeof(SystemState));
    mbx_active_log_file_idx = xQueueCreate(1, sizeof(int8_t));
    mbx_twe_log_packet = xQueueCreate(1, sizeof(TweLogPacket));
    mbx_flash_led_state = xQueueCreate(1, sizeof(LedCmd));
    mbx_flash_debug_state = xQueueCreate(1, sizeof(FlashDebugState));
    mbx_stuck_diagnostics = xQueueCreate(1, sizeof(StuckDiagnostics));
    mbx_nav_diagnostics = xQueueCreate(1, sizeof(NavDiagnostics));

    fifo_system_cmd = xQueueCreate(10, sizeof(StateCmd));
    fifo_gps_cmd = xQueueCreate(3, sizeof(GpsCmd));
    fifo_app_event = xQueueCreate(16, sizeof(AppEvent));
    fifo_twe_gps_goal_event = xQueueCreate(2, sizeof(TweGpsGoalEvent));

    fifo_can_char_cmd = xQueueCreate(10, sizeof(char));
    mbx_can_jog_cmd = xQueueCreate(1, sizeof(JogData));

    fifo_flash_req = xQueueCreate(5, sizeof(FlashRequest));
    fifo_flash_log_packet = xQueueCreate(10, sizeof(EspLogPacket));

    return
        m_flash != nullptr &&
        m_map != nullptr &&
        mbx_gps_data != nullptr &&
        mbx_can_heading != nullptr &&
        mbx_can_sensor != nullptr &&
        mbx_can_encoder != nullptr &&
        mbx_cordinate != nullptr &&
        mbx_attitude != nullptr &&
        mbx_goal_cordinate != nullptr &&
        mbx_target_cordinate != nullptr &&

        mbx_system_state != nullptr &&
        mbx_active_log_file_idx != nullptr &&
        mbx_twe_log_packet != nullptr &&
        mbx_flash_led_state != nullptr &&
        mbx_flash_debug_state != nullptr &&
        mbx_stuck_diagnostics != nullptr &&
        mbx_nav_diagnostics != nullptr &&

        fifo_system_cmd != nullptr &&
        fifo_gps_cmd != nullptr &&
        fifo_app_event != nullptr &&
        fifo_twe_gps_goal_event != nullptr &&

        fifo_can_char_cmd != nullptr &&
        mbx_can_jog_cmd != nullptr &&

        fifo_flash_req != nullptr &&
        fifo_flash_log_packet != nullptr;
}
uint8_t grid_map[AStar::MAP_BYTES];
uint32_t grid_map_revision = 0;
AStar::Work astar_work;
AStar::GridPos grid_path[128];
PurePursuit::Point pp_path[128];
size_t pp_path_count = 0;

AStar::Config astar_config;
PurePursuit::Config pp_config;
PurePursuit::PathState pp_state;
