#pragma once
#include <Arduino.h>
#include "service/system_def.h"
#include "algorithm/Astar.h"

struct HeadingData {
    float heading_rad; // rad, 東0度、反時計回り正の角度
    uint32_t timestamp_ms;
};

struct SensorData {
    float acc_x; // g
    float acc_y; // g
    float acc_z; // g
    int32_t atm; // Pa
    uint32_t timestamp_ms;
};

struct EncoderData {
    int32_t left_mm; // mm
    int32_t right_mm; // mm
    uint32_t timestamp_ms;
};

struct GpsData {
    bool is_valid;

    double latitude; // deg
    double longitude; // deg
    uint8_t sats_value; // number of satellites

    int32_t x_mm; // mm, 東0度として反時計回り正の角度とする座標系
    int32_t y_mm; // mm, 東0度として反時計回り正の角度とする座標系

    int32_t distance_to_goal_mm; // mm
    float heading_to_goal_rad; // rad, 東0度、反時計回り正の角度

    uint32_t last_update_time; // ms
};

struct JogData {
    float velocity_mm_s; // mm/s
    float omega_rad_s; // rad/s
    uint16_t duration_ms; // ms
    uint32_t timestamp_ms; // 受信時刻(ms)
};

enum StateCmdType : uint8_t {
    DebugStart,
    DebugStop,
    SeqStart_button,
    SeqStop_button,
    Goal,
    Reset,
    AscentDetected,
    LandingDetected,
    SeparationReq,
    SeparationFinished,
    StuckDetected,
    StuckResolved,
    GpsNavFinished,
    TestGpsNavStart,
    TestCameraNavStart,
    TestEscapeStart,
    TestStop
};

struct StateCmd {
    StateCmdType type;
};

enum GpsCmdType : uint8_t {
    StartGoalAveraging
};

struct GpsCmd {
    GpsCmdType type;
};

enum AppEventFlag : uint16_t {
    APP_EVENT_STATE_CHANGED    = 1U << 0,
    APP_EVENT_STUCK_DETECTED   = 1U << 1,
    APP_EVENT_STUCK_RESOLVED   = 1U << 2,
    APP_EVENT_GOAL_DETECTED    = 1U << 3,
    APP_EVENT_GPS_GOAL_UPDATED = 1U << 4,
    APP_EVENT_SEQUENCE_STARTED = 1U << 5,
    APP_EVENT_STOP_OR_RESET    = 1U << 6,
    APP_EVENT_SEPARATION       = 1U << 7,
};

struct AppEvent {
    uint16_t flags;
};

enum StuckReason : uint8_t {
    STUCK_REASON_NONE     = 0,
    STUCK_REASON_LINEAR   = 1U << 0,
    STUCK_REASON_ROTATION = 1U << 1,
};

struct StuckDiagnostics {
    uint8_t reason;
    uint16_t duration_ms;
    int16_t expected_linear_mm;
    int16_t actual_linear_mm;
    int16_t expected_rotation_mm;
    int16_t actual_rotation_mm;
    uint32_t timestamp_ms;
};

enum AStarLogResult : uint8_t {
    ASTAR_LOG_NOT_RUN = 0,
    ASTAR_LOG_FOUND,
    ASTAR_LOG_NO_PATH,
    ASTAR_LOG_MAP_LOCK_TIMEOUT,
};

struct NavDiagnostics {
    uint8_t astar_result;
    uint8_t path_count;
    uint8_t current_path_index;
    int16_t pp_heading_error_deg_1e2;
    uint32_t timestamp_ms;
};

enum FlashReqType : uint8_t {
    StartNewSequence,
    SaveMap,
    LoadLatestMap,
    StartFlashLog,
    EndFlashLog,
};

struct FlashRequest {
    FlashReqType type;
    void* map_addr;
    uint32_t origin_revision;
    // SaveMap要求は送信時点のmapを保持し、キュー待機中の変更を受けない。
    uint8_t map_snapshot[AStar::MAP_BYTES];
};

enum CordinateSourceFlag : uint8_t {
    CORD_SRC_NONE    = 0,
    CORD_SRC_GPS     = 1 << 0,
    CORD_SRC_ENCODER = 1 << 1,
    CORD_SRC_HEADING = 1 << 2,
    CORD_SRC_HOLD    = 1 << 3,
};

struct Cordinate {
    int32_t x_mm;
    int32_t y_mm;
    float heading_rad;      // rad, 東0度・反時計回り正
    uint8_t source_flags;   // CordinateSourceFlagのbitflags

    int32_t gps_x_mm;          // mm, 東を0度として反時計回り正の角度とする座標系
    int32_t gps_y_mm;          // mm, 東を0度として反時計回り正の角度とする座標系
    int32_t encoder_left_mm;   // mm
    int32_t encoder_right_mm;  // mm

    uint32_t timestamp_ms;
};

enum Attitude : uint8_t {
    UpRight = 0,
    UpInverted,
    Unknown
};

struct AttitudeData {
    Attitude attitude;
    uint32_t timestamp_ms;
};

enum class LedPattern : uint8_t {
    Off, 
    Solid,       
    BlinkSlow,    
    BlinkFast,   
    BlinkDouble,  
    Strobe        
};

struct LedCmd{
    LedPattern pattern;
};

enum class FlashDebugResult : uint8_t {
    NotInitialized,
    Empty,
    Ready,
    Logging,
    NoLogData,
    NoMap,
    OriginMismatch,
    StaleRequest,
    MutexTimeout,
    Corrupt,
    ReadError,
    WriteError,
    StorageFull
};

// Flashの「データなし」と「処理失敗」をSerial/LEDから区別するための最新状態。
struct FlashDebugState {
    FlashDebugResult last_result;
    bool initialized;
    bool logging;
    bool has_log_data;
    bool storage_full;
    int8_t active_file;
    uint16_t used_file_flags;
    uint32_t session_id;
    uint32_t saved_log_count;
    uint32_t discarded_while_stopped;
    uint32_t timestamp_ms;
};
