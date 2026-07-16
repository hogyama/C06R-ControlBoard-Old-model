#pragma once

#include <Arduino.h>
#include "driver/uart.h"
#include "service/esp_config.h"

struct __attribute__((packed)) RaspCamFrame
{
    uint8_t magic;
    uint32_t msg_number;
    uint8_t target_found;
    int16_t angle_error_deg10;
    uint16_t occupancy_permille;
    uint8_t confidence;
    uint8_t checksum;
};

static_assert(
    sizeof(RaspCamFrame) == 12,
    "RaspCamFrame must be 12 bytes"
);

class SrvRasp
{
public:
    struct Config
    {
        uart_port_t uart_port = RASP_UART_NUM;
        uint32_t baud_rate = RASP_UART_BAUD;
        int uart_rx_pin = RASP_UART_TX;

        int rasp_en_pin = RASP_EN;
        bool rasp_en_active_high = true;

        int shutdown_req_pin = RASP_SHUTDOWN_REQ;
        bool shutdown_req_active_low = true;

        int power_off_ack_pin = RASP_SHUTDOWN_ACK;
        bool power_off_ack_active_high = true;

        uint32_t comm_timeout_ms = 2000;
        uint32_t partial_frame_timeout_ms = 500;
        uint32_t shutdown_timeout_ms = 20000;
    };

    enum class PowerState : uint8_t
    {
        Off,
        Starting,
        Running,
        WaitingForAck,
        ForcedOff,
        Error
    };

    explicit SrvRasp(const Config& config);

    bool begin();
    void update();

    bool getCamFrame(RaspCamFrame& frame);
    bool peekCamFrame(RaspCamFrame& frame) const;

    bool isCameraLinkValid() const;
    uint32_t getLastFrameAgeMs() const;

    void powerOn();
    void powerOffImmediate();
    void requestShutdown();

    bool isShutdownInProgress() const;
    bool isPowerOffAckActive() const;
    PowerState getPowerState() const;

    uint32_t getValidFrameCount() const;
    uint32_t getDecodeErrorCount() const;
    uint32_t getOverflowCount() const;
    uint32_t getDroppedFrameCount() const;

private:
    static constexpr uint8_t RASP_CAMERA_MAGIC = 0x43;
    static constexpr size_t RX_BUFFER_SIZE = 64;

    static uint8_t calcChecksum(const uint8_t* data, size_t length);

    bool decodeAndValidate(
        const uint8_t* input,
        size_t length,
        RaspCamFrame& output
    ) const;

    void pollUart();
    void handleFrame(const RaspCamFrame& frame);
    void updateCommunicationState();
    void updatePowerState();

    void setRaspEnable(bool enable);
    void setShutdownRequest(bool active);
    bool readPowerOffAck() const;

    Config config_;
    bool started_ = false;

    uint8_t rx_buffer_[RX_BUFFER_SIZE]{};
    size_t rx_size_ = 0;
    uint32_t last_rx_byte_ms_ = 0;

    RaspCamFrame latest_frame_{};
    bool have_frame_ = false;
    bool new_frame_available_ = false;
    bool camera_link_valid_ = false;
    uint32_t last_valid_frame_ms_ = 0;

    bool have_sequence_ = false;
    uint32_t last_msg_number_ = 0;

    PowerState power_state_ = PowerState::Off;
    uint32_t shutdown_started_ms_ = 0;

    uint32_t valid_frame_count_ = 0;
    uint32_t decode_error_count_ = 0;
    uint32_t overflow_count_ = 0;
    uint32_t dropped_frame_count_ = 0;
};