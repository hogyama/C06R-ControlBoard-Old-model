#include "srv_flash.h"

bool isAllFF(const uint8_t* data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (data[i] != 0xFF) {
            return false;
        }
    }
    return true;
}

SrvFlash::SrvFlash()
    : current_session_id(0),
      active_map_region(0),
      current_update_count(NO_MAP_UPDATE_COUNT),
      active_file_idx(-1),
      current_log_record_count(0),
      used_file_bit_flag(0)
{
    init();
}

SrvFlash::~SrvFlash()
{
    flash.end();
}


bool SrvFlash::init()
{
    HalS25FL128L::Config config{};
    config.sck = FLASH_SCLK;
    config.miso = FLASH_MISO;
    config.mosi = FLASH_MOSI;
    config.cs = FLASH_CS;
    config.clock_hz = 8000000;
    if (!flash.begin(config)) {
        return false;
    }
    scanSessionId();
    return true;
}

bool SrvFlash::startNewSequence(int32_t origin_lat_1e7, int32_t origin_lon_1e7,
                                uint8_t* inherited_map_buffer)
{
    uint8_t next_file_idx = MAX_FILES;
    for (uint8_t i = 0; i < MAX_FILES; i++) {
        if ((used_file_bit_flag & (1U << i)) == 0) {
            next_file_idx = i;
            break;
        }
    }
    if (next_file_idx >= MAX_FILES) {
        active_file_idx = -1;
        return false;
    }

    uint8_t temp_map_buffer[MAP_SIZE];
    bool has_previous_map = loadLatestMap(
        temp_map_buffer, origin_lat_1e7, origin_lon_1e7);

    const uint8_t next_map_region = (active_map_region == 0) ? 1 : 0;
    if (!eraseMap(next_map_region)) {
        return false;
    }
    if (!eraseFILE(next_file_idx)) {
        return false;
    }

    current_session_id++;
    active_map_region = next_map_region;
    current_update_count = NO_MAP_UPDATE_COUNT;
    active_file_idx = next_file_idx;
    current_log_record_count = 0;
    used_file_bit_flag |= (1U << next_file_idx);
    
    // もし前のMAPが存在していれば、それを新しいMAPにコピーする
    if (has_previous_map) {
        saveMap(temp_map_buffer, origin_lat_1e7, origin_lon_1e7);
        if (inherited_map_buffer != nullptr) {
            memcpy(inherited_map_buffer, temp_map_buffer, MAP_SIZE);
        }
    }
    return true;
}

bool SrvFlash::loadLatestMap(uint8_t* map_buffer_out,
                             int32_t origin_lat_1e7, int32_t origin_lon_1e7)
{
    return loadLatestMapChecked(map_buffer_out, origin_lat_1e7, origin_lon_1e7) ==
           MapLoadResult::Valid;
}

SrvFlash::MapLoadResult SrvFlash::loadLatestMapChecked(
    uint8_t* map_buffer_out, int32_t origin_lat_1e7, int32_t origin_lon_1e7)
{
    if (map_buffer_out == nullptr) return MapLoadResult::InvalidArgument;
    if (current_update_count == NO_MAP_UPDATE_COUNT) return MapLoadResult::NotFound;

    uint8_t record[MAP_RECORD_SIZE];
    const uint32_t addr = calculateMapAddress(active_map_region, current_update_count);
    if (!flash.read(addr, record, sizeof(record))) {
        return MapLoadResult::ReadError;
    }

    MapHeader* header = reinterpret_cast<MapHeader*>(record);
    if (header->data.magic != MAP_VALID_MAGIC) {
        return MapLoadResult::Corrupt;
    }
    if (header->data.crc32 != calculateMapCRC32(record)) {
        return MapLoadResult::Corrupt;
    }
    if (header->data.origin_lat_1e7 != origin_lat_1e7 ||
        header->data.origin_lon_1e7 != origin_lon_1e7) {
        return MapLoadResult::OriginMismatch;
    }

    memcpy(map_buffer_out, record + MAP_HEADER_SIZE, MAP_SIZE);
    return MapLoadResult::Valid;
}

bool SrvFlash::saveMap(const uint8_t* map_data,
                       int32_t origin_lat_1e7, int32_t origin_lon_1e7)
{
    if (map_data == nullptr) {
        return false;
    }

    const uint32_t next_update_count =
        (current_update_count == NO_MAP_UPDATE_COUNT) ? 0 : (current_update_count + 1);
    if (next_update_count >= MAX_MAPS) {
        return false;
    }

    uint8_t record[MAP_RECORD_SIZE];
    memset(record, 0xFF, sizeof(record));

    MapHeader* header = reinterpret_cast<MapHeader*>(record);
    header->data.magic = MAP_VALID_MAGIC;
    header->data.crc32 = 0xFFFFFFFFUL;
    header->data.session_id = current_session_id;
    header->data.update_count = next_update_count;
    header->data.origin_lat_1e7 = origin_lat_1e7;
    header->data.origin_lon_1e7 = origin_lon_1e7;
    memcpy(record + MAP_HEADER_SIZE, map_data, MAP_SIZE);
    header->data.crc32 = calculateMapCRC32(record);

    const uint32_t addr = calculateMapAddress(active_map_region, next_update_count);
    if ((next_update_count % MAPS_PER_SECTOR) == 0) {
        if (!flash.erase4K(addr)) {
            return false;
        }
    }

    if (!flash.program(addr + 8, record + 8, sizeof(record) - 8, true)) {
        return false;
    }
    if (!flash.program(addr + offsetof(MapHeader, data.crc32),
                       &header->data.crc32,
                       sizeof(header->data.crc32),
                       true)) {
        return false;
    }
    if (!flash.program(addr, &header->data.magic, sizeof(header->data.magic), true)) {
        return false;
    }

    current_update_count = next_update_count;
    return true;
}

bool SrvFlash::eraseMap(uint8_t map_region)
{
    if (map_region > 1) {
        return false;
    }

    const uint32_t start = (map_region == 0) ? MAP0_START_ADDRESS : MAP1_START_ADDRESS;
    for (uint32_t offset = 0; offset < MAP_REGION_SIZE; offset += SECTOR_SIZE) {
        if (!flash.erase4K(start + offset)) {
            return false;
        }
    }

    if (map_region == active_map_region) {
        current_update_count = NO_MAP_UPDATE_COUNT;
    }
    return true;
}

bool SrvFlash::resetAllMaps()
{
    bool res0 = eraseMap(0);
    bool res1 = eraseMap(1);

    active_map_region = 0;
    current_update_count = NO_MAP_UPDATE_COUNT;

    return (res0 && res1);
}

bool SrvFlash::saveLog(const EspLogPacket& packet)
{
    if (active_file_idx < 0 || current_log_record_count >= MAX_LOGS_PER_FILE) {
        return false;
    }

    LogRecord record;
    memset(record.raw, 0xFF, sizeof(record.raw));
    record.data.header.magic = LOG_VALID_MAGIC;
    record.data.header.crc32 = 0xFFFFFFFFUL;
    record.data.header.session_id = current_session_id;
    record.data.header.record_count = current_log_record_count;
    record.data.packet = packet;
    record.data.header.crc32 = calculateLogCRC32(record.raw);

    const uint32_t addr = calculateLogAddress(active_file_idx, current_log_record_count);
    if ((current_log_record_count % LOG_RECORDS_PER_SECTOR) == 0) {
        if (!flash.erase4K(addr)) {
            return false;
        }
    }

    if (!flash.program(addr + 8, record.raw + 8, LOG_RECORD_SIZE - 8, true)) {
        return false;
    }
    if (!flash.program(addr + offsetof(LogHeader, crc32),
                       &record.data.header.crc32,
                       sizeof(record.data.header.crc32),
                       true)) {
        return false;
    }
    if (!flash.program(addr, &record.data.header.magic, sizeof(record.data.header.magic), true)) {
        return false;
    }

    current_log_record_count++;
    used_file_bit_flag |= (1U << active_file_idx);
    if (current_log_record_count >= MAX_LOGS_PER_FILE) {
        active_file_idx = -1;
    }
    return true;
}

bool SrvFlash::loadLog(uint8_t file_idx, uint32_t log_index, EspLogPacket& packet_out)
{
    return loadLogChecked(file_idx, log_index, packet_out) == LogReadResult::Valid;
}

SrvFlash::LogReadResult SrvFlash::loadLogChecked(
    uint8_t file_idx,
    uint32_t log_index,
    EspLogPacket& packet_out)
{
    if (file_idx >= MAX_FILES || log_index >= MAX_LOGS_PER_FILE) {
        return LogReadResult::InvalidArgument;
    }

    LogRecord record;
    if (!flash.read(calculateLogAddress(file_idx, log_index), record.raw, LOG_RECORD_SIZE)) {
        return LogReadResult::ReadError;
    }
    if (isAllFF(record.raw, LOG_RECORD_SIZE)) {
        return LogReadResult::EndOfFile;
    }
    if (record.data.header.magic != LOG_VALID_MAGIC) {
        return LogReadResult::Corrupt;
    }
    if (record.data.header.crc32 != calculateLogCRC32(record.raw)) {
        return LogReadResult::Corrupt;
    }
    if (record.data.header.record_count != log_index) {
        return LogReadResult::Corrupt;
    }

    packet_out = record.data.packet;
    return LogReadResult::Valid;
}

bool SrvFlash::eraseFILE(uint8_t file_idx)
{
    if (file_idx >= MAX_FILES) {
        return false;
    }

    const uint32_t start = FILES_START_ADDRESS + static_cast<uint32_t>(file_idx) * FILE_SIZE;
    for (uint32_t offset = 0; offset < FILE_SIZE; offset += SECTOR_SIZE) {
        if (!flash.erase4K(start + offset)) {
            return false;
        }
    }

    used_file_bit_flag &= ~(1U << file_idx);
    if (active_file_idx == static_cast<int8_t>(file_idx)) {
        active_file_idx = -1;
        current_log_record_count = 0;
    }
    return true;
}

uint32_t SrvFlash::getSessionId() const
{
    return current_session_id;
}

int8_t SrvFlash::getActiveFileIndex() const
{
    return active_file_idx;
}

uint16_t SrvFlash::getUsedFileBitFlag() const
{
    return used_file_bit_flag;
}

bool SrvFlash::isStorageFull() const
{
    return active_file_idx < 0;
}

void SrvFlash::scanSessionId()
{
    current_session_id = 0;
    scanMap();
    scanFiles();
}

void SrvFlash::scanMap()
{
    active_map_region = 0;
    current_update_count = NO_MAP_UPDATE_COUNT;

    uint32_t best_session_id = 0;
    uint32_t best_update_count = NO_MAP_UPDATE_COUNT;
    uint8_t best_region = 0;

    for (uint8_t region = 0; region < 2; region++) {
        for (uint32_t record_index = 0; record_index < MAX_MAPS; record_index++) {
            uint8_t record[MAP_RECORD_SIZE];
            const uint32_t addr = calculateMapAddress(region, record_index);
            if (!flash.read(addr, record, sizeof(record))) {
                continue;
            }

            MapHeader* header = reinterpret_cast<MapHeader*>(record);
            if (header->data.magic != MAP_VALID_MAGIC) {
                continue;
            }
            if (header->data.crc32 != calculateMapCRC32(record)) {
                continue;
            }
            if (header->data.update_count != record_index) {
                continue;
            }

            const bool newer_session = header->data.session_id > best_session_id;
            const bool same_session_newer_update =
                header->data.session_id == best_session_id &&
                (best_update_count == NO_MAP_UPDATE_COUNT ||
                 header->data.update_count > best_update_count);
            const bool same_position_region1 =
                header->data.session_id == best_session_id &&
                header->data.update_count == best_update_count &&
                region == 1;

            if (newer_session || same_session_newer_update || same_position_region1) {
                best_session_id = header->data.session_id;
                best_update_count = header->data.update_count;
                best_region = region;
            }
        }
    }

    if (best_update_count != NO_MAP_UPDATE_COUNT) {
        current_session_id = best_session_id;
        current_update_count = best_update_count;
        active_map_region = best_region;
    }
}

void SrvFlash::scanFiles()
{
    used_file_bit_flag = 0;
    active_file_idx = -1;
    current_log_record_count = 0;

    for (uint8_t file_idx = 0; file_idx < MAX_FILES; file_idx++) {
        LogRecord record;
        const uint32_t addr = calculateLogAddress(file_idx, 0);
        if (!flash.read(addr, record.raw, LOG_RECORD_SIZE)) {
            continue;
        }
        if (isAllFF(record.raw, LOG_RECORD_SIZE)) {
            continue;
        }
        if (record.data.header.magic != LOG_VALID_MAGIC) {
            continue;
        }
        if (record.data.header.crc32 != calculateLogCRC32(record.raw)) {
            continue;
        }
        if (record.data.header.record_count != 0) {
            continue;
        }

        used_file_bit_flag |= (1U << file_idx);
        if (record.data.header.session_id > current_session_id) {
            current_session_id = record.data.header.session_id;
        }
    }

    for (uint8_t i = 0; i < MAX_FILES; i++) {
        if ((used_file_bit_flag & (1U << i)) == 0) {
            active_file_idx = i;
            current_log_record_count = 0;
            break;
        }
    }
}

uint32_t SrvFlash::calculateMapAddress(uint8_t region, uint32_t update_cnt)
{
    const uint32_t base = (region == 0) ? MAP0_START_ADDRESS : MAP1_START_ADDRESS;
    const uint32_t sector = update_cnt / MAPS_PER_SECTOR;
    const uint32_t pos = update_cnt % MAPS_PER_SECTOR;
    return base + sector * SECTOR_SIZE + pos * MAP_RECORD_SIZE;
}

uint32_t SrvFlash::calculateLogAddress(uint8_t file_idx, uint32_t record_cnt)
{
    return FILES_START_ADDRESS +
           static_cast<uint32_t>(file_idx) * FILE_SIZE +
           record_cnt * LOG_RECORD_SIZE;
}

uint32_t SrvFlash::calculateMapCRC32(const uint8_t* data)
{
    if (data == nullptr) {
        return 0;
    }
    return esp_rom_crc32_le(0, data + 8, MAP_RECORD_SIZE - 8);
}

uint32_t SrvFlash::calculateLogCRC32(const uint8_t* data)
{
    if (data == nullptr) {
        return 0;
    }
    return esp_rom_crc32_le(0, data + 8, LOG_RECORD_SIZE - 8);
}
