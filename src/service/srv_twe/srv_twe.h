#pragma once
#include "hal_twe.h"
#include "service/esp_config.h"

// DEBUG
// #define DEBUG_TWE

// 0x81cmdのpayload
// msg_type: 1byte, msg_data: 6byte, 0x00: 1byte 合計8byte
// TWE_TYPE_LOG 1byte, TweLogPacket 48byte, 0x00 1byte  合計 50byte
// msg_type
#define TWE_TYPE_NONE 0x00
#define TWE_TYPE_GPS_GOAL_EVENT 0x72
#define TWE_TYPE_LOG 0x10 // ログ送信
#define TWE_TYPE_DEBUG_START 0x20 // デバッグ開始
#define TWE_TYPE_DEBUG_STOP 0x21 // デバッグ停止
#define TWE_TYPE_EVENT 0x30 // 強制イベント(デバック時のみ使用)
#define TWE_TYPE_JOG 0x40 // ジョグ操作(CAN)
#define TWE_TYPE_SET_GPS_GOAL 0x71 // DEBUG中にGPSゴール平均取得を開始
// 0x71/0x72はGPSゴール用のため、自律テストには衝突しない型を使用する。
#define TWE_TYPE_AUTONOMOUS_TEST 0x73
#define TWE_TYPE_AUTONOMOUS_TEST_RESULT 0x74

// msg_data （ログ以外 : 6byte固定長）

// TWE_TYPE_EVENT 
#define TWE_EVENT_DATA_RESET 0x00 //全体にリセットコマンドを送る
#define TWE_EVENT_DATA_START_SEQUENCE 0x01 //シーケンス開始コマンドを送る
#define TWE_EVENT_DATA_GOAL 0x02 //ゴール到達コマンドを送る

#define TWE_EVENT_DATA_SEPARATION_REQ_UPRIGHT 0x10 // 成立状態で分離要求コマンドを送る
#define TWE_EVENT_DATA_SEPARATION_REQ_INVERTED 0x11 // 倒立状態で分離要求コマンドを送る
#define TWE_EVENT_DATA_STUCK_DETECTED 0x12 // スタック検知コマンドを送る
#define TWE_EVENT_DATA_SERVO_UNLOCK 0x13 // サーボアンロックコマンドを送る
#define TWE_EVENT_DATA_SERVO_LOCK 0x14 // サーボロックコマンドを送る

#define TWE_EVENT_DATA_FLASH_LOG_START 0x20 // フラッシュログ開始コマンドを送る
#define TWE_EVENT_DATA_FLASH_LOG_STOP 0x21 // フラッシュログ停止コマンドを送る

#define TWE_DATA_TEST_STOP              0x00
#define TWE_DATA_TEST_GPS_NAV_START     0x01
#define TWE_DATA_TEST_CAMERA_NAV_START  0x02
#define TWE_DATA_TEST_ESCAPE_START      0x03

#define TWE_TEST_RESULT_ACCEPTED       0x00
#define TWE_TEST_RESULT_INVALID_STATE  0x01
#define TWE_TEST_RESULT_QUEUE_ERROR    0x02
#define TWE_TEST_RESULT_UNKNOWN_CMD    0x03

// TWE_TYPE_JOGは　(速度(mm/s) int16_t) (角速度(rad/s)x100 int16_t) (実行時間(ms) uint16_t)

#define TWE_MSG_TYPE_LEN 1
#define TWE_DATA_LEN 6
#define TWE_PACKET_LEN (TWE_MSG_TYPE_LEN + TWE_DATA_LEN + 1) 

#define TWE_BUFFER_SIZE 8

struct TweLogPacket {
    uint16_t message_number; // 2byte: メッセージ番号
    int8_t flash_file_index; // 1byte: フラッシュログのファイル番号 (-1ならばフラッシュログなし)
    uint8_t system_state;   // 1byte: uint8_tにキャスト
    uint8_t gps_nav_flags;     // 1byte: 1ならばGPSナビゲーションが有効
    uint8_t encoder_nav_flags;  // 1byte: 1ならばエンコーダーナビゲーションが有効
    uint8_t mag_nav_flags;     // 1byte: 1ならば磁気センサーナビゲーションが有効
    uint8_t cam_nav_flags;     // 1byte: 1ならばカメラナビゲーションが有効
    uint32_t timestamp_ms;   // 4byte: 時間 // 12byte

    int32_t  lat_1e7;        // 4byte
    int32_t  lng_1e7;        // 4byte
    int32_t  x_mm;           // 4byte: 自己位置(X)
    int32_t  y_mm;           // 4byte: 自己位置(Y)
    uint16_t heading_deg_1e2;// 2byte: 機体の向き 
    int16_t  acc_x_1e3;      // 2byte
    int16_t  acc_y_1e3;      // 2byte
    int16_t  acc_z_1e3;      // 2byte
    int32_t  pressure_pa;    // 4byte:  // 28byte

    int16_t  jog_velocity_mm_s;    // 2byte
    int16_t  jog_omega_rad_s_x100; // 2byte
    uint16_t jog_duration_ms;      // 2byte
    uint8_t rasp_power_state; // 1byte: 0:OFF, 1:STARTING, 2:RUNNING, 3:WAITNGFORACK, 4:FORCED_OFF, 5: ERROR
    uint8_t cam_target_found;     // 1byte
    uint16_t cam_occupancy_permille; // 2byte
    int16_t  cam_angle_error_deg10;  // 2byte // 12byte
    uint8_t attitude;
    uint16_t valid_flags;
    uint16_t coordinate_origin_revision;
    int16_t target_x_100mm;
    int16_t target_y_100mm;
    uint16_t event_flags;
    uint8_t stuck_reason;
    uint8_t astar_result;
    uint8_t path_count;
    uint8_t fault_flags;
} __attribute__((packed));

enum TweGpsGoalResult : uint8_t {
    GPS_GOAL_RESULT_OK = 0,
    GPS_GOAL_RESULT_INSUFFICIENT_SAMPLES,
    GPS_GOAL_RESULT_DEBUG_ENDED,
    GPS_GOAL_RESULT_INVALID_COORDINATE,
    GPS_GOAL_RESULT_GPS_CONFIG_ERROR,
    GPS_GOAL_RESULT_NVS_ERROR,
    GPS_GOAL_RESULT_MAP_RESET_ERROR
};

struct TweGpsGoalEvent {
    uint8_t result;
    uint16_t sample_count;
    uint16_t coordinate_origin_revision;
    int32_t goal_lat_1e7;
    int32_t goal_lon_1e7;
} __attribute__((packed));

static_assert(sizeof(TweLogPacket) == 67, "TweLogPacket size mismatch");
static_assert(sizeof(TweLogPacket) + 2 <= HAL_TWE_USER_DATA_MAX_LEN,
              "TweLogPacket exceeds TWELITE payload");
static_assert(sizeof(TweGpsGoalEvent) == 13, "TweGpsGoalEvent size mismatch");
static_assert(sizeof(TweGpsGoalEvent) + 2 <= HAL_TWE_USER_DATA_MAX_LEN,
              "TweGpsGoalEvent exceeds TWELITE payload");

class SrvTwe {        
    // メッセージ形式
    // ログ以外: msg_type: 1byte, msg_data: 6byte （固定長), 0x00: 1byte
    public:
        SrvTwe();
        ~SrvTwe();
        bool isRemote() const { return is_remote; }
        bool begin();
        void end();
        bool sendlog(const TweLogPacket& log);
        bool sendGpsGoalEvent(const TweGpsGoalEvent& event);
        bool sendAutonomousTestResult(const uint8_t result_data[TWE_DATA_LEN]);
        void poll();

        // 戻り値: msg_type. 受信なしならば TWE_TYPE_NONE.
        // msg_data には6byteが入る.
        uint8_t readMsg(uint8_t *msg_data);
    private:
        struct twe_packet_t {
            uint8_t msg_type;
            uint8_t msg_data[TWE_DATA_LEN];
        };
        HalTwe hal_twe;
        bool is_remote;
        uint8_t rx_head;
        uint8_t rx_tail;
        uint8_t rx_count;
        twe_packet_t rx_buffer[TWE_BUFFER_SIZE];
};
