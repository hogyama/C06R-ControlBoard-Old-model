#pragma once
#include <CANCREATE.h>
#include "../esp_config.h"
#include <Arduino.h>

// 優先度
#define CAN_PRIO_CRITICAL 0b00
#define CAN_PRIO_HIGH 0b01
#define CAN_PRIO_NORMAL 0b11
// 送信先
#define CAN_ADDR_BROADCAST 0b011
#define CAN_ADDR_CONTROL 0b100
#define CAN_ADDR_SENSOR 0b010
#define CAN_ADDR_MOTOR 0b001
// 送信元
#define CAN_SRC_CONTROL 0b00
#define CAN_SRC_SENSOR 0b01
#define CAN_SRC_MOTOR 0b10
// コマンド
#define CAN_TYPE_NORMAL 0b0000
#define CAN_TYPE_HEADING 0b0001
#define CAN_TYPE_SENSOR1 0b0010
#define CAN_TYPE_SENSOR2 0b0100
#define CAN_TYPE_ENCODER 0b0001

// buffer size
#define HEADING_BUFFER_SIZE 2
#define SENSOR_BUFFER_SIZE 2
#define ENCODER_BUFFER_SIZE 2
#define EVENT_BUFFER_SIZE 3

// CAN上の1byteイベント値。脱出完了と分離完了は同じモーターイベントIDを使う。
#define CAN_EVENT_DATA_STUCK_RESOLVED       0x01
#define CAN_EVENT_DATA_SEPARATION_FINISHED  0x02
#define CAN_EVENT_DATA_ASCENT_DETECTED      0x04
#define CAN_EVENT_DATA_LANDING_DETECTED     0x05

// アプリ内では複数イベントを同時に扱えるビットフラグへ変換する。
#define CAN_EVENT_STUCK_RESOLVED       (1U << 0)
#define CAN_EVENT_SEPARATION_FINISHED  (1U << 1)
#define CAN_EVENT_ASCENT_DETECTED      (1U << 2)
#define CAN_EVENT_LANDING_DETECTED     (1U << 3)

// prio:2bit, addr:3bit, src:2bit, type:4bit
#define MAKE_CAN_ID(prio, addr, src, type) \
    ( ((prio & 0b11)   << 9) | \
      ((addr & 0b111)  << 6) | \
      ((src  & 0b11)   << 4) | \
      (type  & 0b1111) )

#define PARSE_CAN_ID(id, prio, addr, src, type) \
    do { \
        prio = (id >> 9) & 0b11; \
        addr = (id >> 6) & 0b111; \
        src  = (id >> 4) & 0b11; \
        type = id & 0b1111; \
    } while(0)


class SrvCan {
    public:
        SrvCan();
        bool begin();
        bool send(float velocity_mm_s, float omega_rad_s);
        bool send(char c);
        void poll();
        // 東0度,反時計回り正の角度(rad)を取得する
        uint32_t readHeading(float *heading);
        uint32_t readSensor(float *acc_x, float *acc_y, float *acc_z, int32_t *atm);
        uint32_t readEncoder(int32_t *left_mm, int32_t *right_mm);
        // 0: no event。返値はCAN_EVENT_*のビットフラグ。
        uint8_t readEvent();
    private:
        CAN_CREATE can_create;
        struct heading_buffer_t {
            float heading;
            uint32_t ts_ms;
        };
        struct sensor_buffer_t {
            float acc_x;
            float acc_y;
            float acc_z;
            int32_t atm;
            uint32_t ts_ms;
        };
        struct encoder_buffer_t {
            int32_t left_mm;
            int32_t right_mm;
            uint32_t ts_ms;
        };
        heading_buffer_t heading_buffer[HEADING_BUFFER_SIZE];
        sensor_buffer_t sensor_buffer[SENSOR_BUFFER_SIZE];
        encoder_buffer_t encoder_buffer[ENCODER_BUFFER_SIZE];
        uint8_t event_buffer[EVENT_BUFFER_SIZE];

        uint8_t heading_head;
        uint8_t sensor_head;
        uint8_t encoder_head;
        uint8_t event_head;

        uint8_t heading_tail;
        uint8_t sensor_tail;
        uint8_t encoder_tail;
        uint8_t event_tail;

        uint8_t heading_count;
        uint8_t sensor_count;
        uint8_t encoder_count;
        uint8_t event_count;
};
