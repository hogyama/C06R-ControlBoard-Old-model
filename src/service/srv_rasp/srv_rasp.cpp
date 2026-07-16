#include "srv_rasp.h"

SrvRasp::SrvRasp(const Config& config)
    : config_(config)
{
}

bool SrvRasp::begin()
{
    if (started_) {
        return true;
    }

    if (
        config_.uart_rx_pin < 0 ||
        config_.rasp_en_pin < 0 ||
        config_.shutdown_req_pin < 0 ||
        config_.power_off_ack_pin < 0
    ) {
        power_state_ = PowerState::Error;
        return false;
    }

    pinMode(config_.rasp_en_pin, OUTPUT);
    pinMode(config_.shutdown_req_pin, OUTPUT);

    pinMode(
        config_.power_off_ack_pin,
        config_.power_off_ack_active_high ? INPUT_PULLDOWN : INPUT_PULLUP
    );

    setShutdownRequest(false);
    setRaspEnable(false);

    uart_config_t uart_config{};
    uart_config.baud_rate = static_cast<int>(config_.baud_rate);
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;

    esp_err_t result = uart_param_config(config_.uart_port, &uart_config);
    if (result != ESP_OK) {
        power_state_ = PowerState::Error;
        return false;
    }

    result = uart_set_pin(
        config_.uart_port,
        UART_PIN_NO_CHANGE,
        config_.uart_rx_pin,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    );

    if (result != ESP_OK) {
        power_state_ = PowerState::Error;
        return false;
    }

    result = uart_driver_install(
        config_.uart_port,
        1024,
        0,
        0,
        nullptr,
        0
    );

    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
        power_state_ = PowerState::Error;
        return false;
    }

    uart_flush_input(config_.uart_port);

    started_ = true;
    powerOn();
    return true;
}

void SrvRasp::update()
{
    if (!started_) {
        return;
    }

    pollUart();
    updateCommunicationState();
    updatePowerState();
}

bool SrvRasp::getCamFrame(RaspCamFrame& frame)
{
    if (!new_frame_available_) {
        return false;
    }

    frame = latest_frame_;
    new_frame_available_ = false;
    return true;
}

bool SrvRasp::peekCamFrame(RaspCamFrame& frame) const
{
    if (!have_frame_) {
        return false;
    }

    frame = latest_frame_;
    return true;
}

bool SrvRasp::isCameraLinkValid() const
{
    return camera_link_valid_;
}

uint32_t SrvRasp::getLastFrameAgeMs() const
{
    if (!have_frame_) {
        return UINT32_MAX;
    }

    return static_cast<uint32_t>(millis() - last_valid_frame_ms_);
}

void SrvRasp::powerOn()
{
    setShutdownRequest(false);
    setRaspEnable(true);

    uart_flush_input(config_.uart_port);

    rx_size_ = 0;
    have_frame_ = false;
    new_frame_available_ = false;
    camera_link_valid_ = false;
    have_sequence_ = false;

    power_state_ = PowerState::Starting;
}

void SrvRasp::powerOffImmediate()
{
    setShutdownRequest(false);
    setRaspEnable(false);

    camera_link_valid_ = false;
    rx_size_ = 0;
    power_state_ = PowerState::Off;
}

void SrvRasp::requestShutdown()
{
    if (
        power_state_ == PowerState::Off ||
        power_state_ == PowerState::WaitingForAck
    ) {
        return;
    }

    setShutdownRequest(true);
    shutdown_started_ms_ = millis();
    power_state_ = PowerState::WaitingForAck;
}

bool SrvRasp::isShutdownInProgress() const
{
    return power_state_ == PowerState::WaitingForAck;
}

bool SrvRasp::isPowerOffAckActive() const
{
    return readPowerOffAck();
}

SrvRasp::PowerState SrvRasp::getPowerState() const
{
    return power_state_;
}

uint32_t SrvRasp::getValidFrameCount() const
{
    return valid_frame_count_;
}

uint32_t SrvRasp::getDecodeErrorCount() const
{
    return decode_error_count_;
}

uint32_t SrvRasp::getOverflowCount() const
{
    return overflow_count_;
}

uint32_t SrvRasp::getDroppedFrameCount() const
{
    return dropped_frame_count_;
}

uint8_t SrvRasp::calcChecksum(const uint8_t* data, size_t length)
{
    uint8_t checksum = 0;

    for (size_t i = 0; i < length; ++i) {
        checksum ^= data[i];
    }

    return checksum;
}

bool SrvRasp::decodeAndValidate(
    const uint8_t* input,
    size_t length,
    RaspCamFrame& output
) const
{
    if (input == nullptr || length == 0) {
        return false;
    }

    uint8_t decoded[sizeof(RaspCamFrame)]{};
    size_t read_index = 0;
    size_t write_index = 0;

    while (read_index < length) {
        const uint8_t code = input[read_index++];

        if (code == 0) {
            return false;
        }

        const size_t block_size = static_cast<size_t>(code - 1U);

        if (read_index + block_size > length) {
            return false;
        }

        if (write_index + block_size > sizeof(decoded)) {
            return false;
        }

        for (size_t i = 0; i < block_size; ++i) {
            decoded[write_index++] = input[read_index++];
        }

        if (code != 0xFF && read_index < length) {
            if (write_index >= sizeof(decoded)) {
                return false;
            }

            decoded[write_index++] = 0x00;
        }
    }

    if (write_index != sizeof(RaspCamFrame)) {
        return false;
    }

    RaspCamFrame frame{};
    memcpy(&frame, decoded, sizeof(frame));

    if (frame.magic != RASP_CAMERA_MAGIC) {
        return false;
    }

    if (frame.target_found > 1U) {
        return false;
    }

    if (
        frame.angle_error_deg10 < -1800 ||
        frame.angle_error_deg10 > 1800
    ) {
        return false;
    }

    if (frame.occupancy_permille > 1000U) {
        return false;
    }

    const uint8_t expected_checksum = calcChecksum(
        decoded,
        sizeof(RaspCamFrame) - 1U
    );

    if (frame.checksum != expected_checksum) {
        return false;
    }

    output = frame;
    return true;
}

void SrvRasp::pollUart()
{
    uint8_t temporary_buffer[64];

    while (true) {
        const int received = uart_read_bytes(
            config_.uart_port,
            temporary_buffer,
            sizeof(temporary_buffer),
            0
        );

        if (received <= 0) {
            break;
        }

        for (int i = 0; i < received; ++i) {
            const uint8_t byte = temporary_buffer[i];
            last_rx_byte_ms_ = millis();

            if (byte == 0x00) {
                if (rx_size_ > 0) {
                    RaspCamFrame frame{};

                    if (decodeAndValidate(rx_buffer_, rx_size_, frame)) {
                        handleFrame(frame);
                    } else {
                        decode_error_count_++;
                    }
                }

                rx_size_ = 0;
                continue;
            }

            if (rx_size_ < sizeof(rx_buffer_)) {
                rx_buffer_[rx_size_++] = byte;
            } else {
                overflow_count_++;
                rx_size_ = 0;
            }
        }
    }

    if (
        rx_size_ > 0 &&
        static_cast<uint32_t>(millis() - last_rx_byte_ms_) >=
            config_.partial_frame_timeout_ms
    ) {
        rx_size_ = 0;
        decode_error_count_++;
    }
}

void SrvRasp::handleFrame(const RaspCamFrame& frame)
{
    if (have_sequence_) {
        if (frame.msg_number == last_msg_number_) {
            last_valid_frame_ms_ = millis();
            camera_link_valid_ = true;
            return;
        }

        const uint32_t expected = last_msg_number_ + 1U;

        if (frame.msg_number != expected) {
            const uint32_t difference = frame.msg_number - expected;

            if (difference < 100000U) {
                dropped_frame_count_ += difference;
            }
        }
    }

    latest_frame_ = frame;
    have_frame_ = true;
    new_frame_available_ = true;

    last_msg_number_ = frame.msg_number;
    have_sequence_ = true;

    last_valid_frame_ms_ = millis();
    camera_link_valid_ = true;
    valid_frame_count_++;

    if (power_state_ == PowerState::Starting) {
        power_state_ = PowerState::Running;
    }
}

void SrvRasp::updateCommunicationState()
{
    if (
        camera_link_valid_ &&
        static_cast<uint32_t>(millis() - last_valid_frame_ms_) >=
            config_.comm_timeout_ms
    ) {
        camera_link_valid_ = false;
    }
}

void SrvRasp::updatePowerState()
{
    if (power_state_ != PowerState::WaitingForAck) {
        return;
    }

    if (readPowerOffAck()) {
        setRaspEnable(false);
        setShutdownRequest(false);

        camera_link_valid_ = false;
        rx_size_ = 0;
        power_state_ = PowerState::Off;
        return;
    }

    if (
        static_cast<uint32_t>(millis() - shutdown_started_ms_) >=
        config_.shutdown_timeout_ms
    ) {
        setRaspEnable(false);
        setShutdownRequest(false);

        camera_link_valid_ = false;
        rx_size_ = 0;
        power_state_ = PowerState::ForcedOff;
    }
}

void SrvRasp::setRaspEnable(bool enable)
{
    const bool output_high = config_.rasp_en_active_high ? enable : !enable;
    digitalWrite(config_.rasp_en_pin, output_high ? HIGH : LOW);
}

void SrvRasp::setShutdownRequest(bool active)
{
    const bool output_high = config_.shutdown_req_active_low ? !active : active;
    digitalWrite(config_.shutdown_req_pin, output_high ? HIGH : LOW);
}

bool SrvRasp::readPowerOffAck() const
{
    const bool pin_high = digitalRead(config_.power_off_ack_pin) == HIGH;
    return config_.power_off_ack_active_high ? pin_high : !pin_high;
}