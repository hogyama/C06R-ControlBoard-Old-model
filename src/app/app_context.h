#pragma once
#include "service/srv_can/srv_can.h"
#include "service/srv_flash/srv_flash.h"
#include "service/srv_gps/srv_gps.h"
#include "service/srv_rasp/srv_rasp.h"
#include "service/srv_twe/srv_twe.h"
#include "service/system_def.h"
#include "algorithm/pure_pursuit.h"
#include "algorithm/Astar.h"
#include "app_types.h"
#include <Arduino.h>
#include "FreeRTOS.h"
#include "semphr.h"

extern SrvCan can;
extern SrvFlash flash;
extern SrvGps gps;
extern SrvRasp rasp;
extern SrvTwe twe;

extern SemaphoreHandle_t m_flash;
extern SemaphoreHandle_t m_map;
extern volatile bool app_flash_ready;
extern volatile uint32_t coordinate_origin_revision;
extern volatile int32_t coordinate_origin_lat_1e7;
extern volatile int32_t coordinate_origin_lon_1e7;

extern QueueHandle_t mbx_gps_data;
extern QueueHandle_t mbx_can_heading;
extern QueueHandle_t mbx_can_sensor;
extern QueueHandle_t mbx_can_encoder;

extern QueueHandle_t mbx_cordinate;
extern QueueHandle_t mbx_attitude;
extern QueueHandle_t mbx_goal_cordinate;   // GPSで設定された最終目的地
extern QueueHandle_t mbx_target_cordinate; // A*経路上で現在追従中の動的中間目標

extern QueueHandle_t mbx_system_state;

extern QueueHandle_t mbx_active_log_file_idx;
extern QueueHandle_t mbx_flash_led_state;
extern QueueHandle_t mbx_flash_debug_state;
extern QueueHandle_t mbx_twe_log_packet;
extern QueueHandle_t mbx_stuck_diagnostics;
extern QueueHandle_t mbx_nav_diagnostics;

extern QueueHandle_t fifo_system_cmd;
extern QueueHandle_t fifo_gps_cmd;
extern QueueHandle_t fifo_app_event;
extern QueueHandle_t fifo_twe_gps_goal_event;

extern QueueHandle_t fifo_can_char_cmd;
extern QueueHandle_t mbx_can_jog_cmd;

extern QueueHandle_t fifo_flash_req;
extern QueueHandle_t fifo_flash_log_packet;

bool appInitQueues();
void appSetFault(uint8_t flags);
uint8_t appGetFaultFlags();

// algorithm

extern uint8_t grid_map[AStar::MAP_BYTES];
extern uint32_t grid_map_revision;

extern AStar::Work astar_work;

// 経路出力用
extern AStar::GridPos grid_path[128];
extern PurePursuit::Point pp_path[128];
extern size_t pp_path_count;

extern AStar::Config astar_config;
extern PurePursuit::Config pp_config;
extern PurePursuit::PathState pp_state;
