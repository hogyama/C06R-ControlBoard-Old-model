#pragma once
#include <Arduino.h>

enum SystemState : int8_t {
    STATE_DEBUG = -1,
    STATE_AWAIT_SEQ = 0,
    STATE_AWAIT_ASCENT = 1,
    STATE_ASCENT_TO_LANDING = 2,
    STATE_SEPARATION = 3,
    STATE_GPS_NAV = 4,
    STATE_ESCAPE = 5,
    STATE_CAMERA_NAV = 6,
    STATE_GOAL = 7,
};

constexpr uint8_t ESP_LOG_VERSION = 2;

enum LogValidFlag : uint16_t {
    LOG_VALID_GPS            = 1U << 0,
    LOG_VALID_HEADING        = 1U << 1,
    LOG_VALID_ENCODER        = 1U << 2,
    LOG_VALID_SENSOR         = 1U << 3,
    LOG_VALID_CORDINATE      = 1U << 4,
    LOG_VALID_CAMERA         = 1U << 5,
    LOG_VALID_DYNAMIC_TARGET = 1U << 6,
    LOG_VALID_ATTITUDE       = 1U << 7,
};

enum LogFaultFlag : uint8_t {
    LOG_FAULT_CAN       = 1U << 0,
    LOG_FAULT_GPS       = 1U << 1,
    LOG_FAULT_RASPBERRY = 1U << 2,
    LOG_FAULT_FLASH     = 1U << 3,
    LOG_FAULT_QUEUE     = 1U << 4,
};

struct EspLogPacket {
    uint8_t log_version;
    uint32_t message_number;

    uint32_t timestamp_ms;

    uint8_t system_state;
    uint8_t attitude;
    uint16_t valid_flags;
    uint16_t event_flags;
    uint8_t fault_flags;
    
    // Jogging information
    int16_t jog_velocity_mm_s;
    int16_t jog_omega_rad_s_x100;
    uint16_t jog_duration_ms;

    int32_t lat_1e7;
    int32_t lng_1e7;
    int16_t acc_x_1e3;
    int16_t acc_y_1e3;
    int16_t acc_z_1e3;
    int32_t pressure_pa;
    int32_t encoder_left_mm;
    int32_t encoder_right_mm;
    uint16_t heading_deg_1e2;

    int32_t gps_x_mm;
    int32_t gps_y_mm;

    int32_t x_mm;
    int32_t y_mm;

    int32_t target_x_mm;
    int32_t target_y_mm;

    int32_t goal_lat_1e7;
    int32_t goal_lon_1e7;
    uint16_t coordinate_origin_revision;

    int8_t cell_x;
    int8_t cell_y;

    uint8_t new_stuck_cell_x;
    uint8_t new_stuck_cell_y;

    uint32_t distance_to_goal_mm;
    uint16_t heading_to_goal_deg_1e2;
    
    uint8_t cam_target_found;
    uint16_t cam_occupancy_permille;
    int16_t cam_angle_error_deg10;

    uint8_t stuck_reason;
    uint16_t stuck_duration_ms;
    int16_t expected_linear_mm;
    int16_t actual_linear_mm;
    int16_t expected_rotation_mm;
    int16_t actual_rotation_mm;

    uint8_t astar_result;
    uint8_t path_count;
    uint8_t current_path_index;
    int16_t pp_heading_error_deg_1e2;

} __attribute__((packed));

static_assert(sizeof(EspLogPacket) == 115, "EspLogPacket format size mismatch");
