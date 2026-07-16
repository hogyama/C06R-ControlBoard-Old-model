#include "srv_can.h"
SrvCan::SrvCan() {
    heading_head = 0;
    sensor_head = 0;
    encoder_head = 0;
    event_head = 0;

    heading_tail = 0;
    sensor_tail = 0;
    encoder_tail = 0;
    event_tail = 0;

    heading_count = 0;
    sensor_count = 0;
    encoder_count = 0;
    event_count = 0;
}

bool SrvCan::begin() {
    can_setting_t setting;
    setting.baudRate = (long)100E3; 
    setting.multiData_send  = true;
    setting.filter_config = TWAI_FILTER_CONFIG_ACCEPT_ALL(); 
    if(can_create.begin(setting, CAN_RX, CAN_TX))
    {
        return false;
    }
    return true;
}

bool SrvCan::send(float velocity_mm_s, float omega_rad_s) {
    uint32_t id = MAKE_CAN_ID(CAN_PRIO_HIGH, CAN_ADDR_MOTOR, CAN_SRC_CONTROL, CAN_TYPE_NORMAL);
    uint8_t data[8];
    // CAN仕様: 並進速度はm/s×100、旋回角速度はrad/s×100で格納する。
    int32_t velocity_m_s_1e2 = (int32_t)((velocity_mm_s / 1000.0f) * 100.0f);
    int32_t omega_rad_s_1e2 = (int32_t)(omega_rad_s * 100.0f);
    memcpy(data, &velocity_m_s_1e2, sizeof(int32_t));
    memcpy(data + sizeof(int32_t), &omega_rad_s_1e2, sizeof(int32_t));
    if(can_create.sendData(id, data, sizeof(data))) {
        return false;
    }
    return true;
}

bool SrvCan::send(char c) {
    if(c == 'r' || c == 'k' || c == 'g') {
        uint32_t id = MAKE_CAN_ID(CAN_PRIO_CRITICAL, CAN_ADDR_BROADCAST, CAN_SRC_CONTROL, CAN_TYPE_NORMAL);
        uint8_t data[2];
        data[0] = (uint8_t)0x01;
        data[1] = (uint8_t)c;
        if(!can_create.sendData(id, data, sizeof(data))) {
            return true;
        }
    }else if(c == 't' || c == 'T'|| c == 'b' || c == 'd' || c == 's'){
        uint32_t id = MAKE_CAN_ID(CAN_PRIO_CRITICAL, CAN_ADDR_MOTOR, CAN_SRC_CONTROL, CAN_TYPE_NORMAL);
        uint8_t data[2];
        data[0] = (uint8_t)0x01;
        data[1] = (uint8_t)c;
        if(!can_create.sendData(id, data, sizeof(data))) {
            return true;
        }
    }
    return false;
}

void SrvCan::poll() {
    can_return_t ret;
    while(can_create.available()){
        if(!can_create.readWithDetail(&ret)){
            uint8_t prio, addr, src, type;
            PARSE_CAN_ID(ret.id, prio, addr, src, type);
            //センサー基板からの受信
            if(addr == CAN_ADDR_CONTROL && src == CAN_SRC_SENSOR){
                static bool is_ready_sensor1 = false;
                static bool is_ready_sensor2 = false;
                static float acc_x = 0.0f;
                static float acc_y = 0.0f;
                static float acc_z = 0.0f;
                static int32_t atm = 0;
                switch(type){
                    case CAN_TYPE_HEADING:
                        if(ret.size == sizeof(float)){
                            if(heading_count >= HEADING_BUFFER_SIZE){
                                heading_head = (heading_head + 1) % HEADING_BUFFER_SIZE;
                                heading_count--;
                            }
                            float heading_theta;
                            memcpy(&heading_theta, ret.data, sizeof(float));
                            // ICMのX軸基準なので、Y軸基準に変換するために90度回転させる
                            heading_theta -= 90.0f;
                            //正規化
                            if(heading_theta < 0){
                                heading_theta += 360.0f;
                            }
                            if(heading_theta >= 360.0f){
                                heading_theta -= 360.0f;
                            }
                            //東0度、反時計回り正の角度に変換
                            heading_theta = 90.0f - heading_theta;
                            if(heading_theta < 0){
                                heading_theta += 360.0f;
                            }
                            //radに変換
                            heading_theta = heading_theta * M_PI / 180.0f;
                            heading_buffer[heading_tail].heading = heading_theta;
                            heading_buffer[heading_tail].ts_ms = millis();
                            heading_tail = (heading_tail + 1) % HEADING_BUFFER_SIZE;
                            heading_count++;
                        }
                        break;
                    case CAN_TYPE_SENSOR1:
                        if(ret.size == sizeof(float) * 2){
                            if(is_ready_sensor2){
                                if(sensor_count >= SENSOR_BUFFER_SIZE){
                                    sensor_head = (sensor_head + 1) % SENSOR_BUFFER_SIZE;
                                    sensor_count--;
                                }
                                memcpy(&acc_x, ret.data, sizeof(float));
                                memcpy(&acc_y, ret.data + sizeof(float), sizeof(float));
                                sensor_buffer[sensor_tail].acc_x = acc_x;
                                sensor_buffer[sensor_tail].acc_y = acc_y;
                                sensor_buffer[sensor_tail].acc_z = acc_z;
                                sensor_buffer[sensor_tail].atm = atm;
                                sensor_buffer[sensor_tail].ts_ms = millis();
                                sensor_tail = (sensor_tail + 1) % SENSOR_BUFFER_SIZE;
                                sensor_count++;
                                is_ready_sensor2 = false;
                            }else{
                                memcpy(&acc_x, ret.data, sizeof(float));
                                memcpy(&acc_y, ret.data + sizeof(float), sizeof(float));
                                is_ready_sensor1 = true;
                            }
                        }
                        break;
                    case CAN_TYPE_SENSOR2:
                        if(ret.size == sizeof(float) + sizeof(int32_t)){
                            if(is_ready_sensor1){
                                if(sensor_count >= SENSOR_BUFFER_SIZE){
                                    sensor_head = (sensor_head + 1) % SENSOR_BUFFER_SIZE;
                                    sensor_count--;
                                }
                                memcpy(&acc_z, ret.data, sizeof(float));
                                memcpy(&atm, ret.data + sizeof(float), sizeof(int32_t));
                                sensor_buffer[sensor_tail].acc_x = acc_x;
                                sensor_buffer[sensor_tail].acc_y = acc_y;
                                sensor_buffer[sensor_tail].acc_z = acc_z;
                                sensor_buffer[sensor_tail].atm = atm;
                                sensor_buffer[sensor_tail].ts_ms = millis();
                                sensor_tail = (sensor_tail + 1) % SENSOR_BUFFER_SIZE;
                                sensor_count++;
                                is_ready_sensor1 = false;
                            }else{
                                memcpy(&acc_z, ret.data, sizeof(float));
                                memcpy(&atm, ret.data + sizeof(float), sizeof(int32_t));
                                is_ready_sensor2 = true;
                            }
                        }
                        break;
                    case CAN_TYPE_NORMAL:
                        if(ret.size == sizeof(uint8_t)){
                            uint8_t event_flags = 0;
                            if (ret.data[0] == CAN_EVENT_DATA_ASCENT_DETECTED)
                                event_flags = CAN_EVENT_ASCENT_DETECTED;
                            else if (ret.data[0] == CAN_EVENT_DATA_LANDING_DETECTED)
                                event_flags = CAN_EVENT_LANDING_DETECTED;
                            if (event_flags == 0) break;
                            if(event_count >= EVENT_BUFFER_SIZE){
                                event_head = (event_head + 1) % EVENT_BUFFER_SIZE;
                                event_count--;
                            }
                            event_buffer[event_tail] = event_flags;
                            event_tail = (event_tail + 1) % EVENT_BUFFER_SIZE;
                            event_count++;
                        }
                        break;
                }
            // モーター基板からの受信
            }else if(addr == CAN_ADDR_CONTROL && src == CAN_SRC_MOTOR){
                switch(type){
                    case CAN_TYPE_ENCODER:
                        if(ret.size == sizeof(int32_t) * 2){
                            if(encoder_count >= ENCODER_BUFFER_SIZE){
                                encoder_head = (encoder_head + 1) % ENCODER_BUFFER_SIZE;
                                encoder_count--;
                            }
                            memcpy(&encoder_buffer[encoder_tail].left_mm, ret.data, sizeof(int32_t));
                            memcpy(&encoder_buffer[encoder_tail].right_mm, ret.data + sizeof(int32_t), sizeof(int32_t));
                            encoder_buffer[encoder_tail].ts_ms = millis();
                            encoder_tail = (encoder_tail + 1) % ENCODER_BUFFER_SIZE;
                            encoder_count++;
                        }
                        break;
                    case CAN_TYPE_NORMAL:
                        if(ret.size == sizeof(uint8_t)){
                            uint8_t event_flags = 0;
                            if (ret.data[0] == CAN_EVENT_DATA_STUCK_RESOLVED)
                                event_flags = CAN_EVENT_STUCK_RESOLVED;
                            else if (ret.data[0] == CAN_EVENT_DATA_SEPARATION_FINISHED)
                                event_flags = CAN_EVENT_SEPARATION_FINISHED;
                            if (event_flags == 0) break;
                            if(event_count >= EVENT_BUFFER_SIZE){
                                event_head = (event_head + 1) % EVENT_BUFFER_SIZE;
                                event_count--;
                            }
                            event_buffer[event_tail] = event_flags;
                            event_tail = (event_tail + 1) % EVENT_BUFFER_SIZE;
                            event_count++;
                        }
                        break;
                }
            }
        }
    }
}

uint32_t SrvCan::readHeading(float *heading) {
    if(heading_count == 0){
        return 0;
    }
    float heading_theta = heading_buffer[heading_head].heading;
    uint32_t ts_ms = heading_buffer[heading_head].ts_ms;
    heading_head = (heading_head + 1) % HEADING_BUFFER_SIZE;
    heading_count--;
    *heading = heading_theta;
    return ts_ms;
}

uint32_t SrvCan::readSensor(float *acc_x, float *acc_y, float *acc_z, int32_t *atm) {
    if(sensor_count == 0){
        return 0;
    }
    *acc_x = sensor_buffer[sensor_head].acc_x;
    *acc_y = sensor_buffer[sensor_head].acc_y;
    *acc_z = sensor_buffer[sensor_head].acc_z;
    *atm = sensor_buffer[sensor_head].atm;
    uint32_t ts_ms = sensor_buffer[sensor_head].ts_ms;
    sensor_head = (sensor_head + 1) % SENSOR_BUFFER_SIZE;
    sensor_count--;
    return ts_ms;
}

uint32_t SrvCan::readEncoder(int32_t *left_mm, int32_t *right_mm) {
    if(encoder_count == 0){
        return 0;
    }
    *left_mm = encoder_buffer[encoder_head].left_mm;
    *right_mm = encoder_buffer[encoder_head].right_mm;
    uint32_t ts_ms = encoder_buffer[encoder_head].ts_ms;
    encoder_head = (encoder_head + 1) % ENCODER_BUFFER_SIZE;
    encoder_count--;
    return ts_ms;
}

uint8_t SrvCan::readEvent() {
    if(event_count == 0){
        return 0;
    }
    uint8_t event = event_buffer[event_head];
    event_head = (event_head + 1) % EVENT_BUFFER_SIZE;
    event_count--;
    return event;
}
