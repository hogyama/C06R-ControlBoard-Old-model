#include "task.h"
#include "app_context.h"
#include "app_parameters.h"
#include <stdio.h>
#include <string.h>

namespace {

constexpr uint32_t RASP_DIAGNOSTIC_PERIOD_MS = 1000;

void writeDebug(const char* line)
{
#if SERIAL_DEBUG_OUTPUT_ENABLED
    if (Serial && line != nullptr) {
        Serial.write(reinterpret_cast<const uint8_t*>(line), strlen(line));
    }
#else
    (void)line;
#endif
}

const char* powerStateName(SrvRasp::PowerState state)
{
    switch (state) {
        case SrvRasp::PowerState::Off: return "OFF";
        case SrvRasp::PowerState::Starting: return "STARTING";
        case SrvRasp::PowerState::Running: return "RUNNING";
        case SrvRasp::PowerState::WaitingForAck: return "WAITING_FOR_ACK";
        case SrvRasp::PowerState::ForcedOff: return "FORCED_OFF";
        case SrvRasp::PowerState::Error: return "ERROR";
    }
    return "UNKNOWN";
}

const char* systemStateName(SystemState state)
{
    switch (state) {
        case STATE_DEBUG: return "DEBUG";
        case STATE_AWAIT_SEQ: return "AWAIT_SEQ";
        case STATE_AWAIT_ASCENT: return "AWAIT_ASCENT";
        case STATE_ASCENT_TO_LANDING: return "ASCENT_TO_LANDING";
        case STATE_SEPARATION: return "SEPARATION";
        case STATE_GPS_NAV: return "GPS_NAV";
        case STATE_ESCAPE: return "ESCAPE";
        case STATE_CAMERA_NAV: return "CAMERA_NAV";
        case STATE_GOAL: return "GOAL";
    }
    return "UNKNOWN";
}

void logConfiguration()
{
    char line[256];
    const bool uart_conflict =
        RASP_UART_NUM == TWE_UART_NUM || RASP_UART_NUM == GPS_UART_NUM;
    const int length = snprintf(
        line, sizeof(line),
        "$RASP_CONFIG,uart=%d,rx_pin=%d,rx_signal=RASP_TX,twe_uart=%d,gps_uart=%d,"
        "uart_conflict=%u,serial=USB_CDC,en_pin=%d,en_active_high=1,"
        "shutdown_req_pin=%d,shutdown_active_low=1,power_off_ack_pin=%d,ack_active_high=1\r\n",
        static_cast<int>(RASP_UART_NUM), RASP_UART_TX,
        static_cast<int>(TWE_UART_NUM), static_cast<int>(GPS_UART_NUM),
        uart_conflict ? 1U : 0U, RASP_EN, RASP_SHUTDOWN_REQ, RASP_SHUTDOWN_ACK);
    if (length > 0 && static_cast<size_t>(length) < sizeof(line)) writeDebug(line);
}

void logBegin(bool success)
{
    char line[96];
    const int length = snprintf(
        line, sizeof(line), "$RASP_BEGIN,result=%s,power=%s\r\n",
        success ? "OK" : "ERROR", powerStateName(rasp.getPowerState()));
    if (length > 0 && static_cast<size_t>(length) < sizeof(line)) writeDebug(line);
}

void logPowerState(SrvRasp::PowerState previous, SrvRasp::PowerState current)
{
    char line[144];
    const int length = snprintf(
        line, sizeof(line), "$RASP_POWER,from=%s,to=%s,power_off_ack=%u\r\n",
        powerStateName(previous), powerStateName(current),
        rasp.isPowerOffAckActive() ? 1U : 0U);
    if (length > 0 && static_cast<size_t>(length) < sizeof(line)) writeDebug(line);
}

void logLink(bool connected)
{
    char line[128];
    const int length = snprintf(
        line, sizeof(line), "$RASP_LINK,state=%s,frame_age_ms=%lu\r\n",
        connected ? "CONNECTED" : "DISCONNECTED",
        static_cast<unsigned long>(rasp.getLastFrameAgeMs()));
    if (length > 0 && static_cast<size_t>(length) < sizeof(line)) writeDebug(line);
}

void logFrame(const RaspCamFrame& frame)
{
    char line[192];
    const int length = snprintf(
        line, sizeof(line),
        "$RASP_FRAME,msg=%lu,target=%u,confidence=%u,angle_deg10=%d,"
        "occupancy_permille=%u,age_ms=%lu\r\n",
        static_cast<unsigned long>(frame.msg_number), frame.target_found,
        frame.confidence, frame.angle_error_deg10, frame.occupancy_permille,
        static_cast<unsigned long>(rasp.getLastFrameAgeMs()));
    if (length > 0 && static_cast<size_t>(length) < sizeof(line)) writeDebug(line);
}

void logCounter(const char* name, uint32_t value)
{
    char line[96];
    const int length = snprintf(
        line, sizeof(line), "$RASP_ERROR,type=%s,count=%lu\r\n",
        name, static_cast<unsigned long>(value));
    if (length > 0 && static_cast<size_t>(length) < sizeof(line)) writeDebug(line);
}

void logStatus(bool begin_ok, bool communication_confirmed, SystemState state)
{
    char line[288];
    const int length = snprintf(
        line, sizeof(line),
        "$RASP_STATUS,begin_ok=%u,comm_confirmed=%u,state=%d,state_name=%s,power=%s,link=%u,power_off_ack=%u,"
        "frame_age_ms=%lu,valid=%lu,decode_errors=%lu,overflows=%lu,dropped=%lu\r\n",
        begin_ok ? 1U : 0U, communication_confirmed ? 1U : 0U,
        static_cast<int>(state), systemStateName(state), powerStateName(rasp.getPowerState()),
        rasp.isCameraLinkValid() ? 1U : 0U,
        rasp.isPowerOffAckActive() ? 1U : 0U,
        static_cast<unsigned long>(rasp.getLastFrameAgeMs()),
        static_cast<unsigned long>(rasp.getValidFrameCount()),
        static_cast<unsigned long>(rasp.getDecodeErrorCount()),
        static_cast<unsigned long>(rasp.getOverflowCount()),
        static_cast<unsigned long>(rasp.getDroppedFrameCount()));
    if (length > 0 && static_cast<size_t>(length) < sizeof(line)) writeDebug(line);
}

bool shouldPowerRasp(SystemState state)
{
    return state == STATE_DEBUG ||
           state == STATE_GPS_NAV ||
           state == STATE_CAMERA_NAV;
}

void updatePowerPolicy(SystemState state, bool communication_confirmed)
{
    const SrvRasp::PowerState power_state = rasp.getPowerState();

    // 最初の通信成立までは状態に関係なくONを維持して、配線・UARTを確認可能にする。
    if (!communication_confirmed) {
        if (power_state == SrvRasp::PowerState::Off ||
            power_state == SrvRasp::PowerState::ForcedOff) {
            rasp.powerOn();
        }
        return;
    }

    if (shouldPowerRasp(state)) {
        // シャットダウンACK待ち中は電源を再投入しない。
        if (power_state == SrvRasp::PowerState::Off ||
            power_state == SrvRasp::PowerState::ForcedOff) {
            rasp.powerOn();
        }
    } else if (power_state == SrvRasp::PowerState::Starting ||
               power_state == SrvRasp::PowerState::Running) {
        rasp.requestShutdown();
    }
}

void processCameraNav(SystemState state, const RaspCamFrame& cam, int8_t& goal_count)
{
    if (state != STATE_CAMERA_NAV || !cam.target_found) {
        goal_count = 0;
        return;
    }

    JogData jog{};
    const float angle_error_rad =
        static_cast<float>(cam.angle_error_deg10) * 0.1f * (M_PI / 180.0f);
    jog.omega_rad_s = constrain(
        CAMERA_ANGULAR_KP * angle_error_rad,
        -CAMERA_MAX_ANGULAR_SPEED_RAD_S,
        CAMERA_MAX_ANGULAR_SPEED_RAD_S);
    if (abs(cam.angle_error_deg10) <= ERROR_ANGLE_THRESHOLD_DEG * 10) {
        jog.velocity_mm_s = cam.occupancy_permille > 500
            ? CAMERA_HIGH_SPEED_MM_S : CAMERA_LOW_SPEED_MM_S;
    }
    jog.duration_ms = 200;
    jog.timestamp_ms = millis();

    const bool goal = cam.occupancy_permille > GOAL_OCCUPANCY_THRESHOLD_PERMILLE &&
                      abs(cam.angle_error_deg10) < GOAL_ERROR_ANGLE_THRESHOLD_DEG * 10;
    goal_count = goal ? goal_count + 1 : 0;
    if (goal_count >= GOAL_COUNT_THRESHOLD) {
        StateCmd cmd{Goal};
        if (xQueueSend(fifo_system_cmd, &cmd, pdMS_TO_TICKS(50)) == pdTRUE) goal_count = 0;
    }
    xQueueOverwrite(mbx_can_jog_cmd, &jog);
}

} // namespace

void taskRasp(void *pvParameters)
{
    (void)pvParameters;
    const TickType_t period = pdMS_TO_TICKS(20);
    TickType_t last_wake = xTaskGetTickCount();
    int8_t goal_count = 0;

    logConfiguration();
    // begin()は一度だけ。成功時はライブラリ内部でpowerOn()される。
    const SrvRasp::PowerState power_before_begin = rasp.getPowerState();
    const bool begin_ok = rasp.begin();
    logBegin(begin_ok);
    if (rasp.getPowerState() != power_before_begin)
        logPowerState(power_before_begin, rasp.getPowerState());

    SrvRasp::PowerState previous_power_state = rasp.getPowerState();
    bool previous_link_state = rasp.isCameraLinkValid();
    uint32_t previous_decode_errors = rasp.getDecodeErrorCount();
    uint32_t previous_overflows = rasp.getOverflowCount();
    uint32_t last_diagnostic_ms = millis();
    bool communication_confirmed = false;
    SystemState previous_system_state = STATE_AWAIT_SEQ;
    logLink(previous_link_state);

    while (true) {
        vTaskDelayUntil(&last_wake, period);

        SystemState state{};
        xQueuePeek(mbx_system_state, &state, 0);

        if (state == STATE_CAMERA_NAV && previous_system_state != STATE_CAMERA_NAV) {
            goal_count = 0;
            // 新規カメラフレームを受けるまで、以前のJogを使用しない。
            xQueueReset(mbx_can_jog_cmd);
        }
        previous_system_state = state;

        if (begin_ok) updatePowerPolicy(state, communication_confirmed);

        // UART受信、リンク監視、電源状態機械を20msごとに必ず進める。
        rasp.update();

        if (!communication_confirmed && rasp.isCameraLinkValid()) {
            communication_confirmed = true;
            writeDebug("$RASP_COMM,result=CONFIRMED,power_policy=STATE_LINKED\r\n");
        }
        if (begin_ok) updatePowerPolicy(state, communication_confirmed);

        const SrvRasp::PowerState power_state = rasp.getPowerState();
        if (power_state != previous_power_state) {
            logPowerState(previous_power_state, power_state);
            previous_power_state = power_state;
        }

        const bool link_state = rasp.isCameraLinkValid();
        if (link_state != previous_link_state) {
            logLink(link_state);
            if (!link_state) {
                goal_count = 0;
                xQueueReset(mbx_can_jog_cmd);
            }
            previous_link_state = link_state;
        }

        if (state == STATE_CAMERA_NAV &&
            rasp.getLastFrameAgeMs() > RASP_CAM_PACKET_TIMEOUT_MS) {
            goal_count = 0;
            xQueueReset(mbx_can_jog_cmd);
        }

        const uint32_t decode_errors = rasp.getDecodeErrorCount();
        if (decode_errors != previous_decode_errors) {
            logCounter("DECODE", decode_errors);
            previous_decode_errors = decode_errors;
        }
        const uint32_t overflows = rasp.getOverflowCount();
        if (overflows != previous_overflows) {
            logCounter("OVERFLOW", overflows);
            previous_overflows = overflows;
        }

        // getCamFrame()により、同じフレームを制御へ複数回渡さない。
        RaspCamFrame cam{};
        if (rasp.getCamFrame(cam)) {
            logFrame(cam);
            processCameraNav(state, cam, goal_count);
        }

        const uint32_t now_ms = millis();
        if (static_cast<uint32_t>(now_ms - last_diagnostic_ms) >=
            RASP_DIAGNOSTIC_PERIOD_MS) {
            last_diagnostic_ms = now_ms;
            logStatus(begin_ok, communication_confirmed, state);
        }
    }
}
