#include "task.h"
#include "app_context.h"
#include "app_parameters.h"
#include <stdio.h>
#include <string.h>

namespace {

constexpr uint8_t MAX_LOG_BURST_PER_LOOP = 10;

enum class MapRequestResult : uint8_t {
    Ok,
    NoData,
    OriginMismatch,
    StaleRequest,
    MutexTimeout,
    Corrupt,
    ReadError,
    InvalidArgument
};

enum class SaveRequestResult : uint8_t {
    Ok,
    StaleRequest,
    MutexTimeout,
    WriteError,
    InvalidArgument
};

FlashDebugState debug_state{
    FlashDebugResult::NotInitialized, false, false, false, false, -1, 0, 0, 0, 0, 0};

bool takeFlash(uint32_t timeout_ms = 3000)
{
    return m_flash != nullptr && xSemaphoreTake(m_flash, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

const char* resultName(FlashDebugResult result)
{
    switch (result) {
        case FlashDebugResult::NotInitialized: return "NOT_INITIALIZED";
        case FlashDebugResult::Empty: return "EMPTY";
        case FlashDebugResult::Ready: return "READY";
        case FlashDebugResult::Logging: return "LOGGING";
        case FlashDebugResult::NoLogData: return "NO_LOG_DATA";
        case FlashDebugResult::NoMap: return "NO_MAP";
        case FlashDebugResult::OriginMismatch: return "ORIGIN_MISMATCH";
        case FlashDebugResult::StaleRequest: return "STALE_REQUEST";
        case FlashDebugResult::MutexTimeout: return "MUTEX_TIMEOUT";
        case FlashDebugResult::Corrupt: return "CRC_OR_HEADER_ERROR";
        case FlashDebugResult::ReadError: return "READ_ERROR";
        case FlashDebugResult::WriteError: return "WRITE_ERROR";
        case FlashDebugResult::StorageFull: return "STORAGE_FULL";
    }
    return "UNKNOWN";
}

void serialEvent(const char* operation, FlashDebugResult result)
{
#if SERIAL_DEBUG_OUTPUT_ENABLED
    if (!Serial) return;
    char line[224];
    const int length = snprintf(
        line, sizeof(line),
        "$FLASH,event=%s,result=%s,ready=%u,logging=%u,active=%d,used=0x%04X,"
        "session=%lu,saved=%lu,dropped=%lu\r\n",
        operation, resultName(result), debug_state.initialized ? 1U : 0U,
        debug_state.logging ? 1U : 0U, debug_state.active_file,
        debug_state.used_file_flags, static_cast<unsigned long>(debug_state.session_id),
        static_cast<unsigned long>(debug_state.saved_log_count),
        static_cast<unsigned long>(debug_state.discarded_while_stopped));
    if (length > 0) Serial.write(reinterpret_cast<const uint8_t*>(line),
                                 static_cast<size_t>(length));
#else
    (void)operation;
    (void)result;
#endif
}

void publishState(FlashDebugResult result, const char* operation = nullptr)
{
    debug_state.last_result = result;
    debug_state.timestamp_ms = millis();
    if (debug_state.initialized) {
        debug_state.active_file = flash.getActiveFileIndex();
        debug_state.used_file_flags = flash.getUsedFileBitFlag();
        debug_state.session_id = flash.getSessionId();
        debug_state.storage_full = flash.isStorageFull();
    }
    xQueueOverwrite(mbx_flash_debug_state, &debug_state);

    LedPattern pattern = LedPattern::BlinkFast; // 初期化またはI/O失敗
    if (debug_state.storage_full) pattern = LedPattern::Strobe;
    else if (result == FlashDebugResult::Corrupt ||
             result == FlashDebugResult::ReadError ||
             result == FlashDebugResult::WriteError ||
             result == FlashDebugResult::MutexTimeout ||
             result == FlashDebugResult::NotInitialized) pattern = LedPattern::BlinkFast;
    else if (debug_state.logging) pattern = LedPattern::BlinkDouble;
    else if (!debug_state.has_log_data) pattern = LedPattern::BlinkSlow;
    else pattern = LedPattern::Solid;
    const LedCmd led{pattern};
    xQueueOverwrite(mbx_flash_led_state, &led);
    if (operation != nullptr) serialEvent(operation, result);
}

void publishFlashError(FlashDebugResult result, const char* operation)
{
    appSetFault(LOG_FAULT_FLASH);
    publishState(result, operation);
}

bool initializeFlash()
{
    if (!takeFlash()) {
        publishFlashError(FlashDebugResult::MutexTimeout, "INIT");
        return false;
    }
    const bool initialized = flash.init();
    debug_state.initialized = initialized;
    app_flash_ready = initialized;
    xSemaphoreGive(m_flash);
    if (!initialized) {
        publishFlashError(FlashDebugResult::NotInitialized, "INIT");
        return false;
    }
    debug_state.has_log_data = flash.getUsedFileBitFlag() != 0;
    publishState(debug_state.has_log_data ? FlashDebugResult::Ready : FlashDebugResult::Empty,
                 "INIT");
    return true;
}

MapRequestResult loadMapLocked(uint8_t* destination, uint32_t request_origin_revision)
{
    if (destination == nullptr) return MapRequestResult::InvalidArgument;
    if (xSemaphoreTake(m_map, pdMS_TO_TICKS(3000)) != pdTRUE)
        return MapRequestResult::MutexTimeout;
    MapRequestResult result = MapRequestResult::MutexTimeout;
    // 複合取得の順序は常にm_map -> m_flash。
    if (takeFlash()) {
        if (request_origin_revision != coordinate_origin_revision) {
            result = MapRequestResult::StaleRequest;
        } else {
            switch (flash.loadLatestMapChecked(
                        destination, coordinate_origin_lat_1e7, coordinate_origin_lon_1e7)) {
                case SrvFlash::MapLoadResult::Valid: result = MapRequestResult::Ok; break;
                case SrvFlash::MapLoadResult::NotFound: result = MapRequestResult::NoData; break;
                case SrvFlash::MapLoadResult::OriginMismatch:
                    result = MapRequestResult::OriginMismatch; break;
                case SrvFlash::MapLoadResult::Corrupt: result = MapRequestResult::Corrupt; break;
                case SrvFlash::MapLoadResult::ReadError: result = MapRequestResult::ReadError; break;
                case SrvFlash::MapLoadResult::InvalidArgument:
                    result = MapRequestResult::InvalidArgument; break;
            }
        }
        xSemaphoreGive(m_flash);
    }
    if (result == MapRequestResult::Ok) grid_map_revision++;
    xSemaphoreGive(m_map);
    return result;
}

SaveRequestResult saveMapRequest(const FlashRequest& request)
{
    if (request.origin_revision != coordinate_origin_revision)
        return SaveRequestResult::StaleRequest;
    if (request.map_addr == nullptr) {
        if (!takeFlash()) return SaveRequestResult::MutexTimeout;
        const bool success = flash.saveMap(request.map_snapshot,
                                           coordinate_origin_lat_1e7,
                                           coordinate_origin_lon_1e7);
        xSemaphoreGive(m_flash);
        return success ? SaveRequestResult::Ok : SaveRequestResult::WriteError;
    }
    if (xSemaphoreTake(m_map, pdMS_TO_TICKS(3000)) != pdTRUE)
        return SaveRequestResult::MutexTimeout;
    SaveRequestResult result = SaveRequestResult::MutexTimeout;
    if (takeFlash()) {
        if (request.origin_revision != coordinate_origin_revision) {
            result = SaveRequestResult::StaleRequest;
        } else {
            result = flash.saveMap(static_cast<const uint8_t*>(request.map_addr),
                                   coordinate_origin_lat_1e7,
                                   coordinate_origin_lon_1e7)
                         ? SaveRequestResult::Ok : SaveRequestResult::WriteError;
        }
        xSemaphoreGive(m_flash);
    }
    xSemaphoreGive(m_map);
    return result;
}

FlashDebugResult mapDebugResult(MapRequestResult result)
{
    switch (result) {
        case MapRequestResult::Ok: return FlashDebugResult::Ready;
        case MapRequestResult::NoData: return FlashDebugResult::NoMap;
        case MapRequestResult::OriginMismatch: return FlashDebugResult::OriginMismatch;
        case MapRequestResult::StaleRequest: return FlashDebugResult::StaleRequest;
        case MapRequestResult::MutexTimeout: return FlashDebugResult::MutexTimeout;
        case MapRequestResult::Corrupt: return FlashDebugResult::Corrupt;
        case MapRequestResult::ReadError:
        case MapRequestResult::InvalidArgument: return FlashDebugResult::ReadError;
    }
    return FlashDebugResult::ReadError;
}

} // namespace

void taskFlash(void *pvParameters)
{
    (void)pvParameters;
    bool initialized = initializeFlash();
    bool end_logging_requested = false;
    uint32_t last_init_attempt_ms = millis();
    int8_t active_file = initialized ? flash.getActiveFileIndex() : -1;
    xQueueOverwrite(mbx_active_log_file_idx, &active_file);

    while (true) {
        if (!initialized && static_cast<uint32_t>(millis() - last_init_attempt_ms) >= 5000U) {
            last_init_attempt_ms = millis();
            initialized = initializeFlash();
            if (initialized) {
                active_file = flash.getActiveFileIndex();
                xQueueOverwrite(mbx_active_log_file_idx, &active_file);
            }
        }

        static FlashRequest request;
        while (xQueueReceive(fifo_flash_req, &request, 0) == pdTRUE) {
            if (!initialized) {
                publishFlashError(FlashDebugResult::NotInitialized, "REQUEST");
                continue;
            }

            switch (request.type) {
                case StartNewSequence: {
                    bool success = false;
                    if (takeFlash()) {
                        success = flash.startNewSequence(
                            coordinate_origin_lat_1e7, coordinate_origin_lon_1e7);
                        active_file = flash.getActiveFileIndex();
                        xSemaphoreGive(m_flash);
                        xQueueOverwrite(mbx_active_log_file_idx, &active_file);
                    }
                    if (!success) {
                        const FlashDebugResult error = flash.isStorageFull()
                            ? FlashDebugResult::StorageFull : FlashDebugResult::WriteError;
                        debug_state.storage_full = flash.isStorageFull();
                        publishFlashError(error, "NEW_SEQUENCE");
                    } else {
                        publishState(FlashDebugResult::Ready, "NEW_SEQUENCE");
                    }
                    break;
                }
                case StartFlashLog:
                    debug_state.logging = true;
                    end_logging_requested = false;
                    publishState(FlashDebugResult::Logging, "LOG_START");
                    break;
                case EndFlashLog:
                    end_logging_requested = true;
                    serialEvent("LOG_STOP_REQUEST", FlashDebugResult::Logging);
                    break;
                case LoadLatestMap: {
                    const MapRequestResult result = loadMapLocked(
                        static_cast<uint8_t*>(request.map_addr), request.origin_revision);
                    const FlashDebugResult debug_result = mapDebugResult(result);
                    if (result == MapRequestResult::Corrupt ||
                        result == MapRequestResult::ReadError ||
                        result == MapRequestResult::InvalidArgument ||
                        result == MapRequestResult::MutexTimeout) {
                        publishFlashError(debug_result, "MAP_LOAD");
                    } else {
                        publishState(debug_result, "MAP_LOAD");
                    }
                    break;
                }
                case SaveMap: {
                    const SaveRequestResult result = saveMapRequest(request);
                    if (result == SaveRequestResult::Ok) {
                        publishState(FlashDebugResult::Ready, "MAP_SAVE");
                    } else if (result == SaveRequestResult::StaleRequest) {
                        publishState(FlashDebugResult::StaleRequest, "MAP_SAVE");
                    } else {
                        publishFlashError(result == SaveRequestResult::MutexTimeout
                                              ? FlashDebugResult::MutexTimeout
                                              : FlashDebugResult::WriteError,
                                          "MAP_SAVE");
                    }
                    break;
                }
                default:
                    publishFlashError(FlashDebugResult::WriteError, "UNKNOWN_REQUEST");
                    break;
            }
        }

        EspLogPacket log{};
        uint8_t processed = 0;
        while (processed < MAX_LOG_BURST_PER_LOOP &&
               xQueueReceive(fifo_flash_log_packet, &log, 0) == pdTRUE) {
            processed++;
            if (!debug_state.logging) {
                debug_state.discarded_while_stopped++;
                if (log.event_flags != 0) {
                    const AppEvent event{log.event_flags};
                    if (xQueueSend(fifo_app_event, &event, pdMS_TO_TICKS(200)) != pdTRUE) {
                        appSetFault(LOG_FAULT_QUEUE);
                        if (xQueueSendToFront(fifo_flash_log_packet, &log, 0) != pdTRUE)
                            appSetFault(LOG_FAULT_QUEUE);
                        break;
                    }
                }
                if (debug_state.discarded_while_stopped == 1U ||
                    (debug_state.discarded_while_stopped % 100U) == 0U) {
                    // Serialのvコマンドに、停止中に保存されなかった件数を反映する。
                    debug_state.timestamp_ms = millis();
                    xQueueOverwrite(mbx_flash_debug_state, &debug_state);
                }
                continue;
            }
            if (!initialized || !takeFlash()) {
                publishFlashError(initialized ? FlashDebugResult::MutexTimeout
                                              : FlashDebugResult::NotInitialized,
                                  "LOG_WRITE");
                if (xQueueSendToFront(fifo_flash_log_packet, &log, 0) != pdTRUE)
                    appSetFault(LOG_FAULT_QUEUE);
                break;
            }
            const bool success = flash.saveLog(log);
            xSemaphoreGive(m_flash);
            if (!success) {
                debug_state.storage_full = flash.isStorageFull();
                publishFlashError(debug_state.storage_full ? FlashDebugResult::StorageFull
                                                           : FlashDebugResult::WriteError,
                                  "LOG_WRITE");
                break;
            }
            debug_state.saved_log_count++;
            debug_state.has_log_data = true;
            if (debug_state.saved_log_count == 1 ||
                (debug_state.saved_log_count % 100U) == 0U) {
                publishState(FlashDebugResult::Logging, "LOG_WRITE");
            }
        }
        if (end_logging_requested && uxQueueMessagesWaiting(fifo_flash_log_packet) == 0) {
            debug_state.logging = false;
            end_logging_requested = false;
            publishState(debug_state.has_log_data ? FlashDebugResult::Ready
                                                  : FlashDebugResult::Empty,
                         "LOG_STOP");
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
