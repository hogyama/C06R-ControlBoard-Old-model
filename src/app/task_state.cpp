#include "task.h"
#include "app_context.h"
#include "app_parameters.h"

namespace {

bool sendCanChar(char command, bool safety_critical = false)
{
    BaseType_t result = safety_critical
        ? xQueueSendToFront(fifo_can_char_cmd, &command, pdMS_TO_TICKS(100))
        : xQueueSend(fifo_can_char_cmd, &command, pdMS_TO_TICKS(100));
    if (result == pdTRUE || !safety_critical) {
        if (result != pdTRUE) appSetFault(LOG_FAULT_QUEUE);
        return result == pdTRUE;
    }

    // 停止命令は古いCAN文字指令より優先し、キュー飽和時も取りこぼさない。
    xQueueReset(fifo_can_char_cmd);
    result = xQueueSendToFront(fifo_can_char_cmd, &command, pdMS_TO_TICKS(100));
    if (result != pdTRUE) appSetFault(LOG_FAULT_QUEUE);
    return result == pdTRUE;
}

void publishEvent(uint16_t flags)
{
    if (flags == 0) return;
    const AppEvent event{flags};
    if (xQueueSend(fifo_app_event, &event, 0) != pdTRUE) appSetFault(LOG_FAULT_QUEUE);
}

void sendSeparationCommand()
{
    char command = 't';
    AttitudeData attitude{};
    if (xQueuePeek(mbx_attitude, &attitude, 0) == pdTRUE &&
        static_cast<uint32_t>(millis() - attitude.timestamp_ms) <= SENSOR_DATA_TIMEOUT_MS &&
        attitude.attitude == UpInverted) {
        command = 'T';
    }
    sendCanChar(command);
}

void processStateCommand(StateCmdType type, SystemState& state, SystemState& escape_return_state)
{
    SystemState next = state;
    uint16_t event_flags = 0;
    if (type == TestStop &&
        (state == STATE_GPS_NAV || state == STATE_CAMERA_NAV || state == STATE_ESCAPE)) {
        // テスト停止は古い走行指令より優先し、停止後にDEBUGへ戻す。
        sendCanChar('r', true);
        xQueueReset(mbx_can_jog_cmd);
        xQueueReset(mbx_target_cordinate);
        event_flags |= APP_EVENT_STOP_OR_RESET;
        next = STATE_DEBUG;
    } else if (type == TestGpsNavStart && state == STATE_DEBUG) {
        next = STATE_GPS_NAV;
    } else if (type == TestCameraNavStart && state == STATE_DEBUG) {
        next = STATE_CAMERA_NAV;
    } else if (type == TestEscapeStart && state == STATE_DEBUG) {
        escape_return_state = STATE_GPS_NAV;
        next = STATE_ESCAPE;
        sendCanChar('s');
    } else if (type == DebugStart) next = STATE_DEBUG;
    else if (type == DebugStop && state == STATE_DEBUG) next = STATE_AWAIT_SEQ;
    else if (type == SeqStop_button || type == Reset) {
        event_flags |= APP_EVENT_STOP_OR_RESET;
        next = STATE_AWAIT_SEQ;
        escape_return_state = STATE_GPS_NAV;
        sendCanChar('r', true);
    } else if (type == SeqStart_button && state == STATE_AWAIT_SEQ) {
        event_flags |= APP_EVENT_SEQUENCE_STARTED;
        next = STATE_AWAIT_ASCENT;
        sendCanChar('k');
    } else if (type == AscentDetected && state == STATE_AWAIT_ASCENT) {
        next = STATE_ASCENT_TO_LANDING;
    } else if (type == LandingDetected && state == STATE_ASCENT_TO_LANDING) {
        event_flags |= APP_EVENT_SEPARATION;
        next = STATE_SEPARATION;
        sendSeparationCommand();
    } else if (type == SeparationFinished && state == STATE_SEPARATION) {
        // CANの分離完了(1byte:0x02)は分離状態だけを終了させる。DEBUGは維持する。
        next = STATE_GPS_NAV;
    } else if (type == GpsNavFinished && state == STATE_GPS_NAV) {
        next = STATE_CAMERA_NAV;
    } else if (type == StuckDetected &&
               (state == STATE_GPS_NAV || state == STATE_CAMERA_NAV)) {
        event_flags |= APP_EVENT_STUCK_DETECTED;
        escape_return_state = state;
        next = STATE_ESCAPE;
    } else if (type == StuckResolved && state == STATE_ESCAPE) {
        event_flags |= APP_EVENT_STUCK_RESOLVED;
        next = escape_return_state;
    } else if (type == Goal && state == STATE_CAMERA_NAV) {
        event_flags |= APP_EVENT_GOAL_DETECTED;
        next = STATE_GOAL;
    } else if (type == SeparationReq) {
        event_flags |= APP_EVENT_SEPARATION;
        sendSeparationCommand();
    }

    if (next != state) {
        event_flags |= APP_EVENT_STATE_CHANGED;
        state = next;
        xQueueOverwrite(mbx_system_state, &state);
    }
    publishEvent(event_flags);
}

} // namespace

void taskState(void *pvParameters)
{
    (void)pvParameters;
    SystemState state = STATE_AWAIT_SEQ;
    SystemState escape_return_state = STATE_GPS_NAV;
    xQueueOverwrite(mbx_system_state, &state);

    while (true) {
        StateCmd cmd{};
        if (xQueueReceive(fifo_system_cmd, &cmd, portMAX_DELAY) != pdTRUE) continue;
        do {
            processStateCommand(cmd.type, state, escape_return_state);
        } while (xQueueReceive(fifo_system_cmd, &cmd, 0) == pdTRUE);
    }
}
