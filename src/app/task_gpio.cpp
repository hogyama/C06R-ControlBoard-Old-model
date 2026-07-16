#include "task.h"
#include "app_context.h"
#include "app_types.h"

void taskGpio(void *pvParameters)
{
    const TickType_t xDelay = pdMS_TO_TICKS(100);
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    // sequenceスライドスイッチ
    bool prev_sequence_pressed = false;
    bool sequence_stable_pressed = false;
    bool sequence_last_raw_pressed = false;
    uint32_t sequence_last_change_ms = 0;
    constexpr uint32_t SEQUENCE_DEBOUNCE_MS = 200;

    // DEBUGタクトスイッチ
    bool prev_debug_button_pressed = false;

    pinMode(LED_MAP, OUTPUT);
    pinMode(LED_STATE, OUTPUT);

    pinMode(SEQUENCE, INPUT);
    pinMode(DEBUG_START, INPUT);

    digitalWrite(LED_MAP, LOW);
    digitalWrite(LED_STATE, LOW);

    uint32_t state_last_toggle_ms = 0;
    bool state_led_state = false;

    while (true)
    {
        vTaskDelayUntil(&xLastWakeTime, xDelay);

        const uint32_t now_ms = millis();

        SystemState state;
        if (xQueuePeek(mbx_system_state, &state, 0) != pdTRUE) {
            continue;
        }

        // sequenceスライドスイッチ
        const bool sequence_raw_pressed = (digitalRead(SEQUENCE) == LOW);
        if (sequence_raw_pressed != sequence_last_raw_pressed) {
            sequence_last_raw_pressed = sequence_raw_pressed;
            sequence_last_change_ms = now_ms;
        }
        if ((now_ms - sequence_last_change_ms) >= SEQUENCE_DEBOUNCE_MS) {
            sequence_stable_pressed = sequence_raw_pressed;
        }
        const bool sequence_pressed = sequence_stable_pressed;
        if (sequence_pressed && !prev_sequence_pressed) {
            if (state == STATE_AWAIT_SEQ) {
                StateCmd cmd = {};
                cmd.type = StateCmdType::SeqStart_button;
                if (xQueueSend(fifo_system_cmd, &cmd, portMAX_DELAY) != pdTRUE) continue;
            }
        }
        if (!sequence_pressed && prev_sequence_pressed) {
            if (state != STATE_AWAIT_SEQ) {
                StateCmd cmd = {};
                cmd.type = StateCmdType::SeqStop_button;
                if (xQueueSend(fifo_system_cmd, &cmd, portMAX_DELAY) != pdTRUE) continue;
            }
        }
        prev_sequence_pressed = sequence_pressed;

        // DEBUGタクトスイッチ
        const bool debug_button_pressed = (digitalRead(DEBUG_START) == LOW);
        if (debug_button_pressed && !prev_debug_button_pressed) {
            if (!sequence_pressed && state != STATE_DEBUG) {
                StateCmd cmd = {};
                cmd.type = StateCmdType::DebugStart;
                if (xQueueSend(fifo_system_cmd, &cmd, portMAX_DELAY) != pdTRUE) continue;
            }
        }
        prev_debug_button_pressed = debug_button_pressed;
        
        // LED_STATEの点滅制御
        switch (state)
        {
            case STATE_AWAIT_SEQ:
                if (now_ms - state_last_toggle_ms >= 1000) {
                    state_last_toggle_ms = now_ms;
                    state_led_state = !state_led_state;
                    digitalWrite(LED_STATE, state_led_state ? HIGH : LOW);
                }
                break;

            case STATE_DEBUG:
                if (now_ms - state_last_toggle_ms >= 250) {
                    state_last_toggle_ms = now_ms;
                    state_led_state = !state_led_state;
                    digitalWrite(LED_STATE, state_led_state ? HIGH : LOW);
                }
                break;

            case STATE_GOAL:
                digitalWrite(LED_STATE, HIGH);
                state_led_state = true;
                break;

            default:
                digitalWrite(LED_STATE, HIGH);
                state_led_state = true;
                break;
        }

        // LED_MAPの点灯制御
        LedCmd led_cmd;
        if (xQueuePeek(mbx_flash_led_state, &led_cmd, 0) == pdTRUE) {
            bool led_on = false; // 点灯させるかどうか
            switch (led_cmd.pattern)
            {
                case LedPattern::Off:
                    led_on = false;
                    break;

                case LedPattern::Solid:
                    led_on = true;
                    break;

                case LedPattern::BlinkSlow:
                    led_on = ((now_ms % 1000) < 500);
                    break;

                case LedPattern::BlinkFast:
                    led_on = ((now_ms % 250) < 125);
                    break;
                case LedPattern::BlinkDouble:
                    {
                        uint32_t t = now_ms % 1000;
                        led_on = (t < 100) || (t >= 200 && t < 300);
                    }
                    break;
                case LedPattern::Strobe:
                    // 容量満杯など継続不能なFlash異常を、通常失敗より目立たせる。
                    led_on = ((now_ms % 1000) < 50);
                    break;
            }
            digitalWrite(LED_MAP, led_on ? HIGH : LOW);
        }
    }
}
