#include "task.h"
#include "app_context.h"
#include "app_types.h"
#include <string.h>

static bool sendStateCommand(StateCmdType type) {
    StateCmd cmd{type};
    const bool sent = xQueueSend(fifo_system_cmd, &cmd, pdMS_TO_TICKS(50)) == pdTRUE;
    if (!sent) appSetFault(LOG_FAULT_QUEUE);
    return sent;
}

static bool sendTweEvent(uint8_t event_data) {
    char c = 0;
    static FlashRequest req{};
    bool can_cmd = false;
    bool flash_cmd = false;
    switch(event_data){
        case TWE_EVENT_DATA_RESET:
            c = 'r';
            can_cmd = true;
            break;
        case TWE_EVENT_DATA_START_SEQUENCE:
            c = 'k';
            can_cmd = true;
            break;
        case TWE_EVENT_DATA_GOAL:
            c = 'g';
            can_cmd = true;
            break;
        case TWE_EVENT_DATA_SEPARATION_REQ_UPRIGHT:
            c = 't';
            can_cmd = true;
            break;
        case TWE_EVENT_DATA_SEPARATION_REQ_INVERTED:
            c = 'T';
            can_cmd = true;
            break;
        case TWE_EVENT_DATA_STUCK_DETECTED:
            c = 's';
            can_cmd = true;
            break;
        case TWE_EVENT_DATA_SERVO_UNLOCK:
            c = 'b';
            can_cmd = true;
            break;
        case TWE_EVENT_DATA_SERVO_LOCK:
            c = 'd';
            can_cmd = true;
            break;
        case TWE_EVENT_DATA_FLASH_LOG_START:
            flash_cmd = true;
            break;
        case TWE_EVENT_DATA_FLASH_LOG_STOP:
            flash_cmd = true;
            break;
        default:
            break;
    }
    if(can_cmd){
        const bool sent = xQueueSend(fifo_can_char_cmd, &c, 0) == pdTRUE;
        if (!sent) appSetFault(LOG_FAULT_QUEUE);
        return sent;
    }
    if(flash_cmd){
        if(event_data == TWE_EVENT_DATA_FLASH_LOG_STOP){
            req.type = FlashReqType::EndFlashLog;
            const bool sent = xQueueSend(fifo_flash_req, &req, 0) == pdTRUE;
            if (!sent) appSetFault(LOG_FAULT_QUEUE);
            return sent;
        }else if(event_data == TWE_EVENT_DATA_FLASH_LOG_START){
            req.type = FlashReqType::StartFlashLog;
            const bool sent = xQueueSend(fifo_flash_req, &req, 0) == pdTRUE;
            if (!sent) appSetFault(LOG_FAULT_QUEUE);
            return sent;
        }
    }
    return false;
}

static uint8_t encodeState(SystemState state)
{
    return static_cast<uint8_t>(static_cast<int8_t>(state));
}

static void makeAutonomousTestResult(uint8_t command, uint8_t result,
                                     SystemState before, SystemState after,
                                     uint8_t output[TWE_DATA_LEN])
{
    output[0] = command;
    output[1] = result;
    output[2] = encodeState(before);
    output[3] = encodeState(after);
    output[4] = 0;
    output[5] = 0;
}

static void handleAutonomousTestCommand(uint8_t command, SystemState state,
                                        uint8_t result_data[TWE_DATA_LEN])
{
    StateCmdType state_command = TestStop;
    SystemState expected_state = state;
    bool known_command = true;
    bool valid_state = false;

    switch (command) {
        case TWE_DATA_TEST_GPS_NAV_START:
            state_command = TestGpsNavStart;
            expected_state = STATE_GPS_NAV;
            valid_state = state == STATE_DEBUG;
            break;
        case TWE_DATA_TEST_CAMERA_NAV_START:
            state_command = TestCameraNavStart;
            expected_state = STATE_CAMERA_NAV;
            valid_state = state == STATE_DEBUG;
            break;
        case TWE_DATA_TEST_ESCAPE_START:
            state_command = TestEscapeStart;
            expected_state = STATE_ESCAPE;
            valid_state = state == STATE_DEBUG;
            break;
        case TWE_DATA_TEST_STOP:
            state_command = TestStop;
            expected_state = STATE_DEBUG;
            valid_state = state == STATE_GPS_NAV || state == STATE_CAMERA_NAV ||
                          state == STATE_ESCAPE;
            break;
        default:
            known_command = false;
            break;
    }

    uint8_t result = TWE_TEST_RESULT_UNKNOWN_CMD;
    if (known_command && !valid_state) {
        result = TWE_TEST_RESULT_INVALID_STATE;
        expected_state = state;
    } else if (known_command) {
        result = sendStateCommand(state_command)
            ? TWE_TEST_RESULT_ACCEPTED : TWE_TEST_RESULT_QUEUE_ERROR;
        if (result != TWE_TEST_RESULT_ACCEPTED) expected_state = state;
    }
    makeAutonomousTestResult(command, result, state, expected_state, result_data);
}

void taskTwe(void *pvParameters){
    const TickType_t xDelay = pdMS_TO_TICKS(100);
    TickType_t xLastWakeTime = xTaskGetTickCount();

    bool twe_power_on = false;
    bool test_result_pending = false;
    uint8_t pending_test_result[TWE_DATA_LEN]{};
    twe.end();

    while(true){
        vTaskDelayUntil(&xLastWakeTime, xDelay);
        SystemState state;
        
        if(xQueuePeek(mbx_system_state, &state, 0) != pdTRUE) continue;
        
        bool should_power_on =
            state == STATE_DEBUG || state == STATE_SEPARATION ||
            state == STATE_GPS_NAV || state == STATE_ESCAPE ||
            state == STATE_CAMERA_NAV ||
            uxQueueMessagesWaiting(fifo_twe_gps_goal_event) != 0 ||
            test_result_pending;

        // TWEの電源管理
        if(should_power_on && !twe_power_on){
            if(twe.begin()){
                twe_power_on = true;
            }
        }else if(!should_power_on && twe_power_on){
            twe.end();
            twe_power_on = false;
        }

        if(!twe_power_on){
            continue;
        }

        twe.poll();
        uint8_t msg_data[TWE_DATA_LEN]{};
        uint8_t msg_type = TWE_TYPE_NONE;

        // ACK/NACK送信失敗時は結果を保持し、新しいテスト操作より先に再送する。
        if (test_result_pending) {
            if (twe.sendAutonomousTestResult(pending_test_result))
                test_result_pending = false;
        } else {
            msg_type = twe.readMsg(msg_data);
        }

        // 自律テスト停止はDEBUG外でも受け付けるため、通常のDEBUG分岐より先に処理する。
        if (msg_type == TWE_TYPE_AUTONOMOUS_TEST) {
            uint8_t result_data[TWE_DATA_LEN]{};
            handleAutonomousTestCommand(msg_data[0], state, result_data);
            if (!twe.sendAutonomousTestResult(result_data)) {
                memcpy(pending_test_result, result_data, sizeof(pending_test_result));
                test_result_pending = true;
            }
            msg_type = TWE_TYPE_NONE;
        }

        // デバッグモード以外では、デバッグ開始コマンドのみ受け付ける
        if(state != STATE_DEBUG){
            if(msg_type == TWE_TYPE_DEBUG_START){
                sendStateCommand(StateCmdType::DebugStart);
            }
        // デバッグモードでは、デバッグ停止コマンド、イベントコマンド、ジョグコマンドを受け付ける
        }else if(msg_type != TWE_TYPE_NONE){
            switch(msg_type){
                case TWE_TYPE_DEBUG_START:
                    do{
                        sendStateCommand(StateCmdType::DebugStart);
                    }while(0);
                    break;
                case TWE_TYPE_DEBUG_STOP:
                    do{
                        sendStateCommand(StateCmdType::DebugStop);
                    }while(0);
                    break;
                case TWE_TYPE_EVENT:
                    sendTweEvent(msg_data[0]);
                    break;
                case TWE_TYPE_JOG:
                    do{
                        float velocity_mm_s = static_cast<float>(static_cast<int16_t>((msg_data[0] << 8) | msg_data[1]));
                        float omega_rad_s = static_cast<float>(static_cast<int16_t>((msg_data[2] << 8) | msg_data[3])) / 100.0f;
                        uint16_t duration_ms = static_cast<uint16_t>((msg_data[4] << 8) | msg_data[5]);
                        JogData jog_data;
                        jog_data.velocity_mm_s = velocity_mm_s;
                        jog_data.omega_rad_s = omega_rad_s;
                        jog_data.duration_ms = duration_ms;
                        jog_data.timestamp_ms = millis();
                        xQueueOverwrite(mbx_can_jog_cmd, &jog_data);
                    }while(0);
                    break;
                case TWE_TYPE_SET_GPS_GOAL:
                    {
                        GpsCmd cmd{StartGoalAveraging};
                        if (xQueueSend(fifo_gps_cmd, &cmd, pdMS_TO_TICKS(50)) != pdTRUE)
                            appSetFault(LOG_FAULT_QUEUE);
                    }
                    break;
            }
        }
        // TWEログの送信
        // ログ送信は、デバッグモード、分離後、GPSナビゲーション、エスケープ、カメラナビゲーションの状態でのみ行う
        TweGpsGoalEvent goal_event{};
        if (xQueueReceive(fifo_twe_gps_goal_event, &goal_event, 0) == pdTRUE &&
            !twe.sendGpsGoalEvent(goal_event)) {
            if (xQueueSendToFront(fifo_twe_gps_goal_event, &goal_event, 0) != pdTRUE)
                appSetFault(LOG_FAULT_QUEUE);
        }

        if(state == STATE_DEBUG || state == STATE_SEPARATION ||
           state == STATE_GPS_NAV || state == STATE_ESCAPE ||
           state == STATE_CAMERA_NAV){
            TweLogPacket log;
            if(xQueuePeek(mbx_twe_log_packet, &log, 0) == pdTRUE){
                twe.sendlog(log);
            }
        }
    }
}
