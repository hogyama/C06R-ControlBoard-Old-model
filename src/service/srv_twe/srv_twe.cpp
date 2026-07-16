#include "srv_twe.h"
SrvTwe::SrvTwe() : hal_twe(), is_remote(false), rx_head(0), rx_tail(0), rx_count(0) {
}

SrvTwe::~SrvTwe() {
    end();
}


bool SrvTwe::begin() {
    pinMode(TWE_EN, OUTPUT);
    digitalWrite(TWE_EN, LOW);
    pinMode(TWE_TX, OUTPUT);
    pinMode(TWE_RX, INPUT);
    return hal_twe.begin(TWE_TX, TWE_RX, TWE_UART_NUM, TWE_UART_BAUD);
}

void SrvTwe::end() {
    hal_twe.end();
    pinMode(TWE_TX, INPUT);
    pinMode(TWE_RX, INPUT);
    pinMode(TWE_EN, OUTPUT);
    digitalWrite(TWE_EN, HIGH);
}

bool SrvTwe::sendlog(const TweLogPacket& log)
{
    // message_numberが0の場合は送信しない(1から65535までの範囲で送信する) 
    if (log.message_number == 0) {
        return false;
    }
    uint8_t payload[1 + sizeof(TweLogPacket) + 1] = {0};
    payload[0] = TWE_TYPE_LOG;
    memcpy(&payload[1], &log, sizeof(TweLogPacket));
    payload[1 + sizeof(TweLogPacket)] = 0x00; // パディング
    return hal_twe.sendto(HAL_TWE_LID_PARENT, payload, sizeof(TweLogPacket) + 2);
}

bool SrvTwe::sendGpsGoalEvent(const TweGpsGoalEvent& event)
{
    uint8_t payload[1 + sizeof(TweGpsGoalEvent) + 1] = {0};
    payload[0] = TWE_TYPE_GPS_GOAL_EVENT;
    memcpy(&payload[1], &event, sizeof(event));
    return hal_twe.sendto(HAL_TWE_LID_PARENT, payload, sizeof(payload));
}

bool SrvTwe::sendAutonomousTestResult(const uint8_t result_data[TWE_DATA_LEN])
{
    if (result_data == nullptr) return false;
    uint8_t payload[1 + TWE_DATA_LEN + 1] = {0};
    payload[0] = TWE_TYPE_AUTONOMOUS_TEST_RESULT;
    memcpy(&payload[1], result_data, TWE_DATA_LEN);
    return hal_twe.sendto(HAL_TWE_LID_PARENT, payload, sizeof(payload));
}

static bool isValidTweCommandType(uint8_t msg_type)
{
    switch (msg_type)
    {
        case TWE_TYPE_DEBUG_START:
        case TWE_TYPE_DEBUG_STOP:
        case TWE_TYPE_EVENT:
        case TWE_TYPE_JOG:
        case TWE_TYPE_SET_GPS_GOAL:
        case TWE_TYPE_AUTONOMOUS_TEST:
            return true;

        default:
            return false;
    }
}

void SrvTwe::poll()
{
    hal_twe.poll(millis());
    HalTwePacket packet = {};
    while (hal_twe.available())
    {
        if (!hal_twe.read(&packet)) {
            continue;
        }
        // 受信データの解析
        // [msg_type:1byte][msg_data:6byte][0x00:1byte]
        if (packet.len < 8) {
            continue;
        }
        uint8_t msg_type = packet.data[0];
        if (!isValidTweCommandType(msg_type)) {
            continue;
        }
        if (rx_count >= TWE_BUFFER_SIZE) {
            rx_head = (rx_head + 1) % TWE_BUFFER_SIZE; // 読み出し位置を進めて古いパケットを破棄
            rx_count--;
        }
        rx_buffer[rx_tail].msg_type = msg_type; // 
        memcpy(rx_buffer[rx_tail].msg_data, &packet.data[1], TWE_DATA_LEN);
        rx_tail = (rx_tail + 1) % TWE_BUFFER_SIZE; // 書き込み位置を更新
        rx_count++; 
    }
}

uint8_t SrvTwe::readMsg(uint8_t *msg_data) {
    if (rx_count == 0) {
        return TWE_TYPE_NONE;
    }
    uint8_t msg_type = rx_buffer[rx_head].msg_type;
    memcpy(msg_data, rx_buffer[rx_head].msg_data, TWE_DATA_LEN);
    rx_head = (rx_head + 1) % TWE_BUFFER_SIZE;
    rx_count--;
    return msg_type;
}
