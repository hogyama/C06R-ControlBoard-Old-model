#pragma once
#include <Arduino.h>
#include <esp_rom_crc.h>
#include "hal_S25FL128L.h"
#include "../esp_config.h"
#include "../system_def.h"

// S25FL128Lは16MB = 16 * 1024 KB = 16 * 1024 * 1024 

// 1回のMAPは1024B = 1KB(64x64マップ、1セル2bit)
// MAP保存領域のセクタは header 256B x3 + MAP 1024B x3 + padding 256B = 4096B = 4KBとする
// 1回のログは256B

// MAP保存領域は128KB = 4KB * 32セクタより、96回のMAPを保存可能
// FILEは1024KB = 256 * 4KB = 1MBより、4096個のログを保存可能

// MAP保存領域 x 2 + FILE保存領域 x 15として運用する

// MAP0領域   0x000000 - 0x01FFFF
// MAP1領域   0x020000 - 0x03FFFF

// FILE0領域  0x040000 - 0x13FFFF
// FILE1領域  0x140000 - 0x23FFFF
// FILE2領域  0x240000 - 0x33FFFF
// FILE3領域  0x340000 - 0x43FFFF
// FILE4領域  0x440000 - 0x53FFFF
// FILE5領域  0x540000 - 0x63FFFF
// FILE6領域  0x640000 - 0x73FFFF
// FILE7領域  0x740000 - 0x83FFFF
// FILE8領域  0x840000 - 0x93FFFF
// FILE9領域  0x940000 - 0xA3FFFF
// FILE10領域 0xA40000 - 0xB3FFFF
// FILE11領域 0xB40000 - 0xC3FFFF
// FILE12領域 0xC40000 - 0xD3FFFF
// FILE13領域 0xD40000 - 0xE3FFFF
// FILE14領域 0xE40000 - 0xF3FFFF

/**
 * @brief S25FL128L ストレージ運用仕様
 *
 * [MAP領域]
 * - ロード/初期化
 *   - シーケンス開始時: 最新MAPを自動ロード後、別領域をクリアし新保存先とする
 *   - 手動リセット    : シーケンス開始前にSerialコマンドで実行
 * - 最新データの判定
 *   1. 領域: 2面のうち `session_id` が大きい方
 *   2. MAP : 選択領域内で `update_count` が最大のもの
 *
 * [FILE領域]
 * - 書き込み条件
 *   - 「シーケンス開始時」または「DEBUG中の保存命令」のみ開始
 *   - 常に最新のFILE領域に追記 
 * - 満杯時の保護 (STORAGE_FULL)
 *   - 既存データの破壊を防ぐため新規保存を停止
 *   - LEDを「2回点滅して休む」パターンで通知
 * - 削除ルール
 *   - シーケンス開始前にSerialコマンドで「ID指定削除」のみ許可
 *   - ※誤操作防止のため、DEBUGモード中は削除不可
 * 
 * [header変数]
 *  session_idはMAPとFILEで共通のカウンタを使用する
 *  update_countはMAP領域内での更新回数。毎回0からカウントアップする
 *  record_countはFILE領域内の位置を示すカウンタ。0からカウントアップする
 */

#define MAP0_START_ADDRESS 0x000000
#define MAP0_END_ADDRESS 0x01FFFF

#define MAP1_START_ADDRESS 0x020000
#define MAP1_END_ADDRESS 0x03FFFF

#define FILES_START_ADDRESS 0x040000
#define FILES_END_ADDRESS 0xF1FFFF

#define FILE_SIZE 0x100000      // FILEのサイズ
#define LOG_RECORD_SIZE 256     // 1回のログのサイズ
#define MAX_LOGS_PER_FILE 4096  // 1FILEあたりの最大ログ数
#define MAX_FILES 15            // FLASHに保存可能なFILEの最大数

#define MAP_SIZE 1024                                   // 1回のMAPのサイズ
#define MAP_HEADER_SIZE 256                             // 1回のMAPのヘッダサイズ
#define MAP_RECORD_SIZE (MAP_HEADER_SIZE + MAP_SIZE)    // 1回のMAPのサイズ
#define MAPS_PER_SECTOR 3                               // 1セクタあたりのMAP保存数
#define MAP_SECTOR_PADDING 256                          // 1セクタあたりのpaddingサイズ    
#define MAX_MAPS 96                                     // FLASHに保存可能なMAPの最大数

#define MAP_VALID_MAGIC 0x5F50414D // asciiでMAP_ 

#define LOG_VALID_MAGIC 0x5F474F4C // asciiでLOG_

#define NO_MAP_UPDATE_COUNT 0xFFFFFFFFUL
#define SECTOR_SIZE 4096UL
#define MAP_REGION_SIZE (MAP1_START_ADDRESS - MAP0_START_ADDRESS)
#define LOG_RECORDS_PER_SECTOR (SECTOR_SIZE / LOG_RECORD_SIZE)

union MapHeader{
    struct {
        uint32_t magic;       // MAP_VALID_MAGIC
        uint32_t crc32;
        uint32_t session_id;
        uint32_t update_count;
        int32_t origin_lat_1e7;
        int32_t origin_lon_1e7;
    } __attribute__((packed)) data;
    uint8_t raw[MAP_HEADER_SIZE];
};

struct LogHeader{
    uint32_t magic; // LOG_VALID_MAGIC
    uint32_t crc32;
    uint32_t session_id;
    uint32_t record_count;
} __attribute__((packed));

union LogRecord{
    struct {
        LogHeader header;
        EspLogPacket packet;
    } __attribute__((packed)) data;
    uint8_t raw[LOG_RECORD_SIZE];
};

static_assert(sizeof(MapHeader) == MAP_HEADER_SIZE, "MapHeader size mismatch");
static_assert(sizeof(EspLogPacket) <= LOG_RECORD_SIZE - sizeof(LogHeader),
              "EspLogPacket does not fit in the fixed Flash record");
static_assert(sizeof(LogRecord) == LOG_RECORD_SIZE, "LogRecord size mismatch");

class SrvFlash
{
public:
    enum class LogReadResult : uint8_t {
        Valid,
        EndOfFile,
        Corrupt,
        ReadError,
        InvalidArgument
    };

    enum class MapLoadResult : uint8_t {
        Valid,
        NotFound,
        OriginMismatch,
        Corrupt,
        ReadError,
        InvalidArgument
    };

    SrvFlash();
    ~SrvFlash();
    
    bool init(); 

    // FLASHの初期化を行い、最新MAPをロードする
    bool startNewSequence(int32_t origin_lat_1e7, int32_t origin_lon_1e7,
                          uint8_t* inherited_map_buffer = nullptr);
    /**
     * MAP操作
     */
    // 最新のMAPをmemoryにloadする
    bool loadLatestMap(uint8_t* map_buffer_out,
                       int32_t origin_lat_1e7, int32_t origin_lon_1e7);
    MapLoadResult loadLatestMapChecked(uint8_t* map_buffer_out,
                                       int32_t origin_lat_1e7,
                                       int32_t origin_lon_1e7);
    
    // MAPを保存し、update_countをインクリメントする
    bool saveMap(const uint8_t* map_data,
                 int32_t origin_lat_1e7, int32_t origin_lon_1e7);
    
    // MAP[region]を削除する
    bool eraseMap(uint8_t map_region);

    // MAP領域を全て削除する
    bool resetAllMaps(); 
    
    /**
     * FILE操作
     */

    //LogをFILEに追記する
    bool saveLog(const EspLogPacket& packet);
    
    // FILE[file_idx]のLog[index]を読み込む
    bool loadLog(uint8_t file_idx, uint32_t log_index, EspLogPacket& packet_out);

    // 終端と破損を区別してログを読み込む。
    LogReadResult loadLogChecked(uint8_t file_idx, uint32_t log_index,
                                 EspLogPacket& packet_out);

    // FILE[file_idx]を削除する
    bool eraseFILE(uint8_t file_idx);

    /**
     * 状態管理
     */

    // 現在のsession_idを取得する
    uint32_t getSessionId() const;

    int8_t getActiveFileIndex() const; // 0-14, -1: STORAGE_FULL

    // FILEの状態を示すbit flagを取得する i番目のbitが0ならFILE[i]がused状態
    uint16_t getUsedFileBitFlag() const;

    // FILE領域がfullかどうかを判定する
    bool isStorageFull() const;
private:

    //object
    HalS25FL128L flash;
    // scan
    void scanSessionId();
    void scanMap();
    void scanFiles();
    
    // MAP,FILE共通
    uint32_t current_session_id;
    
    //MAP管理
    uint8_t active_map_region;
    uint32_t current_update_count;

    //FILE管理
    int8_t active_file_idx; // -1: 満杯
    uint32_t current_log_record_count;
    uint16_t used_file_bit_flag; // FILEのused状態を示すbit flag

    uint32_t calculateMapAddress(uint8_t region, uint32_t update_cnt);
    uint32_t calculateLogAddress(uint8_t file_idx, uint32_t record_cnt);
    uint32_t calculateMapCRC32(const uint8_t* data);
    uint32_t calculateLogCRC32(const uint8_t* data);
};
