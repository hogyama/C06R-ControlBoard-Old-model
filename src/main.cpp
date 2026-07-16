#include <Arduino.h>
#include <WiFi.h>

#include "app/app_context.h"
#include "app/app_types.h"
#include "app/app_parameters.h"
#include "app/task.h"

static void createTaskChecked(
    TaskFunction_t taskCode,
    const char* name,
    uint32_t stackBytes,
    UBaseType_t priority,
    BaseType_t core
)
{
    const BaseType_t result = xTaskCreatePinnedToCore(
        taskCode,
        name,
        stackBytes,
        nullptr,
        priority,
        nullptr,
        core
    );

    if (result != pdPASS) {
        Serial.print("Task create failed: ");
        Serial.println(name);

        while (true) {
            delay(1000);
        }
    }
}

void setup()
{
    Serial.begin(SERIAL_DEBUG_BAUD);
    delay(200);

    WiFi.mode(WIFI_OFF);
    btStop();

    if (!appInitQueues()) {
        Serial.println("Queue create failed");

        while (true) {
            delay(1000);
        }
    }

    /*
     * CANはtaskCanが使用する前に初期化する。
     * FlashとGPSは、それぞれtaskFlash/taskGpsで初期化する。
     */
    if (!can.begin()) {
        Serial.println("CAN init failed");

        while (true) {
            delay(1000);
        }
    }

    // ------------------------------------------------------------
    // Core 1: 状態管理・走行制御
    // ------------------------------------------------------------
    createTaskChecked(taskState,      "State",      4096,  4, 1);
    createTaskChecked(taskCan,        "CAN",        6144,  3, 1);
    createTaskChecked(taskCordinate,  "Cordinate",  6144,  3, 1);
    createTaskChecked(taskNav,        "Nav",       12288,  3, 1);
    createTaskChecked(taskStuck,      "Stuck",      4096,  2, 1);

    // ------------------------------------------------------------
    // Core 0: 通信・ログ・Flash・GPIO
    // ------------------------------------------------------------
    createTaskChecked(taskGps,         "GPS",       6144, 2, 0);
    createTaskChecked(taskRasp,        "Rasp",      8192, 2, 0);
    createTaskChecked(taskTwe,         "TWE",       6144, 2, 0);
    createTaskChecked(taskGpio,        "GPIO",      4096, 1, 0);
    createTaskChecked(taskSerialDebug, "SerialDbg", 4096, 1, 0);
    createTaskChecked(taskLog,         "Log",       8192, 1, 0);
    createTaskChecked(taskFlash,       "Flash",     8192, 1, 0);
}

void loop()
{
    vTaskDelete(nullptr);
}