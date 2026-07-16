#include "task.h"
#include "app_context.h"
#include <esp_rom_crc.h>
#include <stdio.h>
#include <string.h>

namespace {

struct LogCursor {
    int8_t file = -1;
    uint32_t next = 0;
    uint32_t last = 0;
    bool has_last = false;
    bool selecting = false;
    bool at_end = false;
};

bool serialConnected()
{
    return static_cast<bool>(Serial);
}

void writeBytes(const char* data, size_t length)
{
    if (!serialConnected() || data == nullptr) return;
    size_t offset = 0;
    while (offset < length && serialConnected()) {
        const size_t chunk = (length - offset > 64U) ? 64U : length - offset;
        offset += Serial.write(reinterpret_cast<const uint8_t*>(data + offset), chunk);
        delay(1);
    }
}

void writeText(const char* text)
{
    writeBytes(text, strlen(text));
}

void writeResult(const char* operation, bool success)
{
    char line[64];
    const int length = snprintf(line, sizeof(line), "$RESULT,op=%s,status=%s\r\n",
                                operation, success ? "OK" : "ERROR");
    if (length > 0) writeBytes(line, static_cast<size_t>(length));
}

bool takeFlash()
{
    return app_flash_ready && m_flash != nullptr &&
           xSemaphoreTake(m_flash, pdMS_TO_TICKS(5000)) == pdTRUE;
}

int8_t decodeFile(char c)
{
    if (c >= '0' && c <= '9') return static_cast<int8_t>(c - '0');
    if (c >= 'A' && c <= 'E') return static_cast<int8_t>(10 + c - 'A');
    return -1;
}

void writeHelp()
{
    writeText(
        "$HELP,v=flash_status,f=list_files,i=select_file_then_0-9/A-E,n=next_log,r=repeat_log,"
        "X=erase_selected_file,M=erase_all_maps,s=start,x=stop,R=reset,g=goal,p=separate,k=stuck,d=debug\r\n");
}

const char* flashResultName(FlashDebugResult result)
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

void writeFlashStatus()
{
    FlashDebugState state{};
    if (xQueuePeek(mbx_flash_debug_state, &state, 0) != pdTRUE) {
        writeText("$FLASH_STATUS,result=NO_STATUS,ready=0\r\n");
        return;
    }
    char line[256];
    const int length = snprintf(
        line, sizeof(line),
        "$FLASH_STATUS,result=%s,ready=%u,logging=%u,has_log=%u,storage_full=%u,"
        "active=%d,used=0x%04X,session=%lu,saved=%lu,dropped_while_stopped=%lu,age_ms=%lu\r\n",
        flashResultName(state.last_result), state.initialized ? 1U : 0U,
        state.logging ? 1U : 0U, state.has_log_data ? 1U : 0U,
        state.storage_full ? 1U : 0U, state.active_file, state.used_file_flags,
        static_cast<unsigned long>(state.session_id),
        static_cast<unsigned long>(state.saved_log_count),
        static_cast<unsigned long>(state.discarded_while_stopped),
        static_cast<unsigned long>(millis() - state.timestamp_ms));
    if (length > 0) writeBytes(line, static_cast<size_t>(length));
}

void publishFlashReadStatus(FlashDebugResult result)
{
    FlashDebugState state{};
    if (xQueuePeek(mbx_flash_debug_state, &state, 0) != pdTRUE) return;
    state.last_result = result;
    state.timestamp_ms = millis();
    if (result == FlashDebugResult::Ready) state.has_log_data = true;
    xQueueOverwrite(mbx_flash_debug_state, &state);

    LedPattern pattern;
    if (state.storage_full) pattern = LedPattern::Strobe;
    else if (result == FlashDebugResult::Corrupt ||
             result == FlashDebugResult::ReadError ||
             result == FlashDebugResult::MutexTimeout) pattern = LedPattern::BlinkFast;
    else if (state.logging) pattern = LedPattern::BlinkDouble;
    else if (result == FlashDebugResult::NoLogData || !state.has_log_data)
        pattern = LedPattern::BlinkSlow;
    else pattern = LedPattern::Solid;
    const LedCmd led{pattern};
    xQueueOverwrite(mbx_flash_led_state, &led);
}

void listFiles()
{
    if (!takeFlash()) { writeResult("list_files", false); return; }
    const uint16_t used = flash.getUsedFileBitFlag();
    const int8_t active = flash.getActiveFileIndex();
    xSemaphoreGive(m_flash);

    char line[160];
    const int length = snprintf(
        line, sizeof(line),
        "$FILES,used=0x%04X,active=%d,files=%u%u%u%u%u%u%u%u%u%u%u%u%u%u%u\r\n",
        used, active,
        (used >> 0) & 1U, (used >> 1) & 1U, (used >> 2) & 1U,
        (used >> 3) & 1U, (used >> 4) & 1U, (used >> 5) & 1U,
        (used >> 6) & 1U, (used >> 7) & 1U, (used >> 8) & 1U,
        (used >> 9) & 1U, (used >> 10) & 1U, (used >> 11) & 1U,
        (used >> 12) & 1U, (used >> 13) & 1U, (used >> 14) & 1U);
    if (length > 0) writeBytes(line, static_cast<size_t>(length));
}

void selectFile(LogCursor& cursor, int8_t file)
{
    cursor.selecting = false;
    if (file < 0 || file >= MAX_FILES) { writeResult("select_file", false); return; }
    cursor.file = file;
    cursor.next = 0;
    cursor.last = 0;
    cursor.has_last = false;
    cursor.at_end = false;
    char line[48];
    const int length = snprintf(line, sizeof(line), "$SELECT,file=%d,index=0\r\n", file);
    if (length > 0) writeBytes(line, static_cast<size_t>(length));
}

SrvFlash::LogReadResult outputLogAt(int8_t file, uint32_t index)
{
    EspLogPacket p{};
    if (!takeFlash()) {
        writeResult("read_log_busy", false);
        publishFlashReadStatus(FlashDebugResult::MutexTimeout);
        return SrvFlash::LogReadResult::ReadError;
    }
    const SrvFlash::LogReadResult result =
        flash.loadLogChecked(static_cast<uint8_t>(file), index, p);
    xSemaphoreGive(m_flash);

    if (result == SrvFlash::LogReadResult::EndOfFile ||
        result == SrvFlash::LogReadResult::InvalidArgument) {
        char end[64];
        const int length = snprintf(end, sizeof(end),
            "$LOG_END,file=%d,next_index=%lu\r\n",
            file, static_cast<unsigned long>(index));
        if (length > 0) writeBytes(end, static_cast<size_t>(length));
        publishFlashReadStatus(FlashDebugResult::NoLogData);
        return SrvFlash::LogReadResult::EndOfFile;
    }
    if (result != SrvFlash::LogReadResult::Valid) {
        char error[96];
        const int length = snprintf(error, sizeof(error),
            "$LOG_ERROR,file=%d,index=%lu,reason=%s\r\n",
            file, static_cast<unsigned long>(index),
            result == SrvFlash::LogReadResult::Corrupt ? "FLASH_CRC_OR_HEADER" : "FLASH_READ");
        if (length > 0) writeBytes(error, static_cast<size_t>(length));
        publishFlashReadStatus(result == SrvFlash::LogReadResult::Corrupt
                                   ? FlashDebugResult::Corrupt
                                   : FlashDebugResult::ReadError);
        appSetFault(LOG_FAULT_FLASH);
        return result;
    }
    if (p.log_version != ESP_LOG_VERSION) {
        char error[96];
        const int length = snprintf(error, sizeof(error),
            "$LOG_ERROR,file=%d,index=%lu,reason=UNSUPPORTED_VERSION,version=%u\r\n",
            file, static_cast<unsigned long>(index), p.log_version);
        if (length > 0) writeBytes(error, static_cast<size_t>(length));
        publishFlashReadStatus(FlashDebugResult::Corrupt);
        appSetFault(LOG_FAULT_FLASH);
        return SrvFlash::LogReadResult::Corrupt;
    }

    char payload[1024];
    const int payload_length = snprintf(
        payload, sizeof(payload),
        "$LOG,file=%d,index=%lu,version=%u,msg=%lu,time_ms=%lu,state=%u,"
        "attitude=%u,valid_flags=0x%04X,event_flags=0x%04X,fault_flags=0x%02X,"
        "jog_v_mm_s=%d,jog_w_x100=%d,jog_ms=%u,"
        "lat_1e7=%ld,lng_1e7=%ld,acc_x_1e3=%d,acc_y_1e3=%d,acc_z_1e3=%d,pressure_pa=%ld,"
        "enc_l_mm=%ld,enc_r_mm=%ld,heading_deg_x100=%u,gps_x_mm=%ld,gps_y_mm=%ld,"
        "x_mm=%ld,y_mm=%ld,target_x_mm=%ld,target_y_mm=%ld,"
        "goal_lat_1e7=%ld,goal_lon_1e7=%ld,origin_rev=%u,cell_x=%d,cell_y=%d,"
        "stuck_x=%u,stuck_y=%u,goal_dist_mm=%lu,goal_heading_deg_x100=%u,"
        "cam_found=%u,cam_occ_permille=%u,cam_angle_deg_x10=%d,"
        "stuck_reason=%u,stuck_duration_ms=%u,expected_linear_mm=%d,actual_linear_mm=%d,"
        "expected_rotation_mm=%d,actual_rotation_mm=%d,astar_result=%u,path_count=%u,"
        "current_path_index=%u,pp_heading_error_deg_x100=%d",
        file, static_cast<unsigned long>(index),
        p.log_version, static_cast<unsigned long>(p.message_number),
        static_cast<unsigned long>(p.timestamp_ms), p.system_state,
        p.attitude, p.valid_flags, p.event_flags, p.fault_flags,
        p.jog_velocity_mm_s, p.jog_omega_rad_s_x100, p.jog_duration_ms,
        static_cast<long>(p.lat_1e7), static_cast<long>(p.lng_1e7),
        p.acc_x_1e3, p.acc_y_1e3, p.acc_z_1e3, static_cast<long>(p.pressure_pa),
        static_cast<long>(p.encoder_left_mm), static_cast<long>(p.encoder_right_mm), p.heading_deg_1e2,
        static_cast<long>(p.gps_x_mm), static_cast<long>(p.gps_y_mm),
        static_cast<long>(p.x_mm), static_cast<long>(p.y_mm),
        static_cast<long>(p.target_x_mm), static_cast<long>(p.target_y_mm),
        static_cast<long>(p.goal_lat_1e7), static_cast<long>(p.goal_lon_1e7),
        p.coordinate_origin_revision,
        p.cell_x, p.cell_y, p.new_stuck_cell_x, p.new_stuck_cell_y,
        static_cast<unsigned long>(p.distance_to_goal_mm), p.heading_to_goal_deg_1e2,
        p.cam_target_found, p.cam_occupancy_permille, p.cam_angle_error_deg10,
        p.stuck_reason, p.stuck_duration_ms, p.expected_linear_mm, p.actual_linear_mm,
        p.expected_rotation_mm, p.actual_rotation_mm, p.astar_result, p.path_count,
        p.current_path_index, p.pp_heading_error_deg_1e2);
    if (payload_length <= 0 || static_cast<size_t>(payload_length) >= sizeof(payload)) {
        writeResult("format_log", false);
        return SrvFlash::LogReadResult::ReadError;
    }

    const uint32_t crc = esp_rom_crc32_le(
        0, reinterpret_cast<const uint8_t*>(payload), static_cast<uint32_t>(payload_length));
    char trailer[24];
    const int trailer_length = snprintf(trailer, sizeof(trailer), ",crc32=%08lX\r\n",
                                        static_cast<unsigned long>(crc));
    writeBytes(payload, static_cast<size_t>(payload_length));
    if (trailer_length > 0) writeBytes(trailer, static_cast<size_t>(trailer_length));
    publishFlashReadStatus(FlashDebugResult::Ready);
    return SrvFlash::LogReadResult::Valid;
}

void nextLog(LogCursor& cursor)
{
    if (cursor.file < 0) { writeResult("select_file_first", false); return; }
    if (cursor.at_end) {
        writeResult("log_already_at_end", false);
        return;
    }
    cursor.last = cursor.next;
    const SrvFlash::LogReadResult result = outputLogAt(cursor.file, cursor.next);
    if (result == SrvFlash::LogReadResult::EndOfFile) {
        cursor.at_end = true;
        return;
    }
    if (result == SrvFlash::LogReadResult::ReadError) return;
    cursor.has_last = true;
    cursor.next++;
}

void repeatLog(const LogCursor& cursor)
{
    if (cursor.file < 0 || !cursor.has_last) { writeResult("no_previous_log", false); return; }
    outputLogAt(cursor.file, cursor.last);
}

void eraseSelectedFile(LogCursor& cursor)
{
    if (cursor.file < 0) { writeResult("select_file_first", false); return; }
    if (!takeFlash()) { writeResult("erase_file_busy", false); return; }
    const bool success = flash.eraseFILE(static_cast<uint8_t>(cursor.file));
    xSemaphoreGive(m_flash);
    writeResult("erase_file", success);
    if (success) cursor = LogCursor{};
}

void eraseMaps()
{
    if (xSemaphoreTake(m_map, pdMS_TO_TICKS(5000)) != pdTRUE) {
        writeResult("erase_maps_busy", false);
        return;
    }
    // 複合取得の順序はtaskFlashと同じm_map -> m_flash。
    bool success = false;
    if (takeFlash()) {
        success = flash.resetAllMaps();
        xSemaphoreGive(m_flash);
    }
    if (success) grid_map_revision++;
    xSemaphoreGive(m_map);
    writeResult("erase_maps", success);
}

bool sendStateCommand(StateCmdType type)
{
    StateCmd cmd{type};
    return xQueueSend(fifo_system_cmd, &cmd, pdMS_TO_TICKS(50)) == pdTRUE;
}

} // namespace

void taskSerialDebug(void *pvParameters)
{
    (void)pvParameters;
    LogCursor cursor{};
    const TickType_t period = pdMS_TO_TICKS(20);
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        vTaskDelayUntil(&last_wake, period);
        if (!serialConnected()) continue;

        while (Serial.available() > 0) {
            const char command = static_cast<char>(Serial.read());
            if (command == '\r' || command == '\n' || command == ' ') continue;
            if (cursor.selecting) {
                selectFile(cursor, decodeFile(command));
                continue;
            }
            switch (command) {
                case '?': writeHelp(); break;
                case 'v': writeFlashStatus(); break;
                case 'f': listFiles(); break;
                case 'i': cursor.selecting = true; writeText("$SELECT,send=0-9/A-E\r\n"); break;
                case 'n': nextLog(cursor); break;
                case 'r': repeatLog(cursor); break;
                case 'X': eraseSelectedFile(cursor); break;
                case 'M': eraseMaps(); break;
                case 's': sendStateCommand(SeqStart_button); break;
                case 'x': sendStateCommand(SeqStop_button); break;
                case 'R': sendStateCommand(Reset); break;
                case 'g': sendStateCommand(Goal); break;
                case 'p': sendStateCommand(SeparationReq); break;
                case 'k': sendStateCommand(StuckDetected); break;
                case 'd': {
                    SystemState state{};
                    if (xQueuePeek(mbx_system_state, &state, 0) == pdTRUE)
                        sendStateCommand(state == STATE_DEBUG ? DebugStop : DebugStart);
                    break;
                }
                default: writeResult("unknown_command", false); break;
            }
        }
    }
}
