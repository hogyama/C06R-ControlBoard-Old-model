#include "task.h"
#include "app_context.h"

namespace {

bool queueStateCommand(StateCmdType type)
{
    StateCmd cmd{type};
    return xQueueSend(fifo_system_cmd, &cmd, portMAX_DELAY) == pdTRUE;
}

void processCharCommands(SystemState state)
{
    char command = 0;
    while (xQueueReceive(fifo_can_char_cmd, &command, 0) == pdTRUE) {
        // AWAIT_SEQでも安全停止'r'は必ず送信し、それ以外の古い指令は捨てる。
        if (state != STATE_AWAIT_SEQ || command == 'r') {
            can.send(command);
        }
    }
}

} // namespace

void taskCan(void *pvParameters)
{
    (void)pvParameters;
    const TickType_t period = pdMS_TO_TICKS(100);
    TickType_t last_wake = xTaskGetTickCount();
    SystemState previous_state = STATE_AWAIT_SEQ;

    while (true) {
        vTaskDelayUntil(&last_wake, period);
        SystemState state{};
        if (xQueuePeek(mbx_system_state, &state, 0) != pdTRUE) continue;

        const bool entered_autonomous = state != previous_state &&
            (state == STATE_GPS_NAV || state == STATE_CAMERA_NAV || state == STATE_ESCAPE);
        const bool returned_to_debug = state == STATE_DEBUG &&
            (previous_state == STATE_GPS_NAV || previous_state == STATE_CAMERA_NAV ||
             previous_state == STATE_ESCAPE);
        if (entered_autonomous || returned_to_debug) xQueueReset(mbx_can_jog_cmd);
        previous_state = state;

        processCharCommands(state);

        if (state == STATE_AWAIT_SEQ) {
            // 停止状態ではJogを保持せず、復帰時の再実行を防ぐ。
            xQueueReset(mbx_can_jog_cmd);
            continue;
        }

        JogData jog{};
        if (xQueuePeek(mbx_can_jog_cmd, &jog, 0) == pdTRUE) {
            const uint32_t age_ms = static_cast<uint32_t>(millis() - jog.timestamp_ms);
            if (age_ms >= jog.duration_ms) {
                xQueueReset(mbx_can_jog_cmd);
            } else {
                can.send(jog.velocity_mm_s, jog.omega_rad_s);
            }
        }

        if (state == STATE_GOAL) continue;

        can.poll();
        float heading = 0.0f;
        const uint32_t heading_ms = can.readHeading(&heading);
        if (heading_ms != 0) {
            HeadingData data{heading, heading_ms};
            xQueueOverwrite(mbx_can_heading, &data);
        }

        float acc_x = 0.0f, acc_y = 0.0f, acc_z = 0.0f;
        int32_t pressure = 0;
        const uint32_t sensor_ms = can.readSensor(&acc_x, &acc_y, &acc_z, &pressure);
        if (sensor_ms != 0) {
            SensorData data{acc_x, acc_y, acc_z, pressure, sensor_ms};
            xQueueOverwrite(mbx_can_sensor, &data);
        }

        int32_t left_mm = 0, right_mm = 0;
        const uint32_t encoder_ms = can.readEncoder(&left_mm, &right_mm);
        if (encoder_ms != 0) {
            EncoderData data{left_mm, right_mm, encoder_ms};
            xQueueOverwrite(mbx_can_encoder, &data);
        }

        uint8_t event_flags = 0;
        while ((event_flags = can.readEvent()) != 0) {
            if (event_flags & CAN_EVENT_STUCK_RESOLVED) queueStateCommand(StuckResolved);
            if (event_flags & CAN_EVENT_SEPARATION_FINISHED) queueStateCommand(SeparationFinished);
            if (event_flags & CAN_EVENT_ASCENT_DETECTED) queueStateCommand(AscentDetected);
            if (event_flags & CAN_EVENT_LANDING_DETECTED) queueStateCommand(LandingDetected);
        }
    }
}
