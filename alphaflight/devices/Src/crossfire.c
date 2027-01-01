#include "crossfire.h"
#include "stm32h723xx.h"
#include "stm32h7xx_hal_uart.h"
#include "timer.h"
#include <string.h>

#include "lsm6dso.h"
#include "bmp390.h"
#include "gps.h"
#include "power_measurement.h"
#include "flight_state.h"

static UART_HandleTypeDef* crsf_uart;

static volatile struct{
    uint16_t head;
    uint16_t tail;
} crsf_parser = {0};

#define DMA_BUFFER_SIZE 256
#define DMA_IDX(i) ((i) & (DMA_BUFFER_SIZE - 1))

__attribute__((section(".dma_rx"))) static uint8_t crsf_dma_buffer[DMA_BUFFER_SIZE] = {0};
__attribute__((section(".dma_tx"))) static uint8_t telemetry_data[64] = {0};
static uint8_t crsf_packet[64] = {0};

static CRSF_LINK_T crsf_fc_link_statistics = {0};
static CRSF_CHANNELS_T crsf_fc_channels = {0};

static uint8_t telemetry_counter = 0;


static uint8_t crc8(const uint8_t * ptr, uint8_t len);
static void CRSF_SEND_TELEMETRY(uint8_t telemetry_type);


CRSF_RETURN_TYPE CRSF_INIT(UART_HandleTypeDef* uart){   // Assumes UART already initialized with correct settings
    if(uart == NULL) return CRSF_FAIL;
    crsf_uart = uart;

    __HAL_UART_ENABLE_IT(crsf_uart, UART_IT_IDLE);

    HAL_UART_Receive_DMA(crsf_uart, crsf_dma_buffer, DMA_BUFFER_SIZE);

    return CRSF_OKAY;
}

CRSF_CHANNELS_T CRSF_GET_CHANNELS_DATA(void){
    return crsf_fc_channels;
}

CRSF_LINK_T CRSF_GET_LINK_DATA(void){
    return crsf_fc_link_statistics;
}

#define RAW_CHANNEL_TO_SERVO (1000.0f / 1639.0f)
uint32_t CRSF_PARSE_DMA(const task_info_t* task){
    uint16_t tail = crsf_parser.tail;
    uint16_t head = crsf_parser.head;
    uint16_t available = (head - tail) & (DMA_BUFFER_SIZE - 1);
    uint16_t counter = 0;

    while(available >= 2 && counter < DMA_BUFFER_SIZE){
        if(crsf_dma_buffer[tail] == 0xC8){  // search for 0xC8 (start byte)
            uint8_t payload_len = crsf_dma_buffer[DMA_IDX(tail + 1)];    // next byte should be len byte
            uint8_t frame_len = payload_len + 2;
            if(frame_len < 4 || frame_len > 64) goto continue_parsing;  // sanity checks
            if(frame_len > available) break;    // not enough data available yet

            for(uint8_t i = 0; i < payload_len; i++){   // copy data to local buffer
                crsf_packet[i] = crsf_dma_buffer[DMA_IDX(i + tail + 2)];
            }

            if(crsf_packet[payload_len - 1] != crc8(crsf_packet, payload_len - 1)) goto continue_parsing;

            uint8_t type = crsf_packet[0];

            if(type == 0x16){   // channels
                if(payload_len != 24) goto continue_parsing;
                crsf_fc_channels.channel_raw[0]  = (crsf_packet[1]       | crsf_packet[2] << 8) & 0x07FF;
                crsf_fc_channels.channel_raw[1]  = (crsf_packet[2] >> 3  | crsf_packet[3] << 5) & 0x07FF;
                crsf_fc_channels.channel_raw[2]  = (crsf_packet[3] >> 6  | crsf_packet[4] << 2 | crsf_packet[5] << 10) & 0x07FF;
                crsf_fc_channels.channel_raw[3]  = (crsf_packet[5] >> 1  | crsf_packet[6] << 7) & 0x07FF;
                crsf_fc_channels.channel_raw[4]  = (crsf_packet[6] >> 4  | crsf_packet[7] << 4) & 0x07FF;
                crsf_fc_channels.channel_raw[5]  = (crsf_packet[7] >> 7  | crsf_packet[8] << 1 | crsf_packet[9] << 9) & 0x07FF;
                crsf_fc_channels.channel_raw[6]  = (crsf_packet[9] >> 2  | crsf_packet[10] << 6) & 0x07FF;
                crsf_fc_channels.channel_raw[7]  = (crsf_packet[10] >> 5 | crsf_packet[11] << 3) & 0x07FF;

                crsf_fc_channels.channel_raw[8]  = (crsf_packet[12]      | crsf_packet[13] << 8) & 0x07FF;
                crsf_fc_channels.channel_raw[9]  = (crsf_packet[13] >> 3 | crsf_packet[14] << 5) & 0x07FF;
                crsf_fc_channels.channel_raw[10] = (crsf_packet[14] >> 6 | crsf_packet[15] << 2 | crsf_packet[16] << 10) & 0x07FF;
                crsf_fc_channels.channel_raw[11] = (crsf_packet[16] >> 1 | crsf_packet[17] << 7) & 0x07FF;
                crsf_fc_channels.channel_raw[12] = (crsf_packet[17] >> 4 | crsf_packet[18] << 4) & 0x07FF;
                crsf_fc_channels.channel_raw[13] = (crsf_packet[18] >> 7 | crsf_packet[19] << 1 | crsf_packet[20] << 9) & 0x07FF;
                crsf_fc_channels.channel_raw[14] = (crsf_packet[20] >> 2 | crsf_packet[21] << 6) & 0x07FF;
                crsf_fc_channels.channel_raw[15] = (crsf_packet[21] >> 5 | crsf_packet[22] << 3) & 0x07FF;

                for(int i = 0; i < CRSF_NUM_CHANNELS; i++){
                    crsf_fc_channels.channel[i] = UTILS_MIN_MAX_UI((crsf_fc_channels.channel_raw[i] - 173) * RAW_CHANNEL_TO_SERVO + 1000, 1000, 2000);
                }

                crsf_fc_channels.timestamp = MICROS32();
            }

            if(type == 0x14){   // link stats
                if(payload_len != 12) goto continue_parsing;
                uint8_t *dst = (uint8_t*)&crsf_fc_link_statistics;
                for(uint8_t i = 0; i < payload_len - 2; i++){
                    dst[i] = crsf_packet[i + 1];
                }
                crsf_fc_link_statistics.timestamp = MICROS32();
            }
            
            tail = DMA_IDX(tail + frame_len);
            available -= frame_len;
            crsf_parser.tail = tail;
            continue;
        }

        continue_parsing:
            tail = (tail + 1) % DMA_BUFFER_SIZE;
            available--;
            counter++;
    }

    crsf_parser.tail = tail;
    return 0;
}

CRSF_RETURN_TYPE CRSF_UART_IDLE_CALLBACK(){
    crsf_parser.head = DMA_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(crsf_uart->hdmarx);
    SCHEDULER_REGISTER_THROWAWAY_TASK(CRSF_PARSE_DMA, 100, "CRSF Parsing");
    return CRSF_OKAY;
}

static uint8_t crc8tab[256] = {
    0x00, 0xD5, 0x7F, 0xAA, 0xFE, 0x2B, 0x81, 0x54, 0x29, 0xFC, 0x56, 0x83, 0xD7, 0x02, 0xA8, 0x7D,
    0x52, 0x87, 0x2D, 0xF8, 0xAC, 0x79, 0xD3, 0x06, 0x7B, 0xAE, 0x04, 0xD1, 0x85, 0x50, 0xFA, 0x2F,
    0xA4, 0x71, 0xDB, 0x0E, 0x5A, 0x8F, 0x25, 0xF0, 0x8D, 0x58, 0xF2, 0x27, 0x73, 0xA6, 0x0C, 0xD9,
    0xF6, 0x23, 0x89, 0x5C, 0x08, 0xDD, 0x77, 0xA2, 0xDF, 0x0A, 0xA0, 0x75, 0x21, 0xF4, 0x5E, 0x8B,
    0x9D, 0x48, 0xE2, 0x37, 0x63, 0xB6, 0x1C, 0xC9, 0xB4, 0x61, 0xCB, 0x1E, 0x4A, 0x9F, 0x35, 0xE0,
    0xCF, 0x1A, 0xB0, 0x65, 0x31, 0xE4, 0x4E, 0x9B, 0xE6, 0x33, 0x99, 0x4C, 0x18, 0xCD, 0x67, 0xB2,
    0x39, 0xEC, 0x46, 0x93, 0xC7, 0x12, 0xB8, 0x6D, 0x10, 0xC5, 0x6F, 0xBA, 0xEE, 0x3B, 0x91, 0x44,
    0x6B, 0xBE, 0x14, 0xC1, 0x95, 0x40, 0xEA, 0x3F, 0x42, 0x97, 0x3D, 0xE8, 0xBC, 0x69, 0xC3, 0x16,
    0xEF, 0x3A, 0x90, 0x45, 0x11, 0xC4, 0x6E, 0xBB, 0xC6, 0x13, 0xB9, 0x6C, 0x38, 0xED, 0x47, 0x92,
    0xBD, 0x68, 0xC2, 0x17, 0x43, 0x96, 0x3C, 0xE9, 0x94, 0x41, 0xEB, 0x3E, 0x6A, 0xBF, 0x15, 0xC0,
    0x4B, 0x9E, 0x34, 0xE1, 0xB5, 0x60, 0xCA, 0x1F, 0x62, 0xB7, 0x1D, 0xC8, 0x9C, 0x49, 0xE3, 0x36,
    0x19, 0xCC, 0x66, 0xB3, 0xE7, 0x32, 0x98, 0x4D, 0x30, 0xE5, 0x4F, 0x9A, 0xCE, 0x1B, 0xB1, 0x64,
    0x72, 0xA7, 0x0D, 0xD8, 0x8C, 0x59, 0xF3, 0x26, 0x5B, 0x8E, 0x24, 0xF1, 0xA5, 0x70, 0xDA, 0x0F,
    0x20, 0xF5, 0x5F, 0x8A, 0xDE, 0x0B, 0xA1, 0x74, 0x09, 0xDC, 0x76, 0xA3, 0xF7, 0x22, 0x88, 0x5D,
    0xD6, 0x03, 0xA9, 0x7C, 0x28, 0xFD, 0x57, 0x82, 0xFF, 0x2A, 0x80, 0x55, 0x01, 0xD4, 0x7E, 0xAB,
    0x84, 0x51, 0xFB, 0x2E, 0x7A, 0xAF, 0x05, 0xD0, 0xAD, 0x78, 0xD2, 0x07, 0x53, 0x86, 0x2C, 0xF9
};

static uint8_t crc8(const uint8_t * ptr, uint8_t len){
    uint8_t crc = 0;
    for (uint8_t i=0; i<len; i++)
        crc = crc8tab[crc ^ *ptr++];
    return crc;
}


uint32_t CRSF_TELEMETRY(const task_info_t* task){
    if((telemetry_counter & 0x03) == 0){
        CRSF_SEND_TELEMETRY(0x21);
    } else if((telemetry_counter & 0x03) == 1){
        CRSF_SEND_TELEMETRY(0x08);
    } else if((telemetry_counter & 0x03) == 2){
        CRSF_SEND_TELEMETRY(0x02);
    } else if((telemetry_counter & 0x03) == 3){
        CRSF_SEND_TELEMETRY(0x23);
    }
    telemetry_counter++;
    return 0;
}

#define FC_BROADCAST_BYTE 0xC8

static void CRSF_SEND_TELEMETRY(uint8_t telemetry_type){

    switch(telemetry_type){/*
        case 0x07:  // vario
            #define payload_length_vario 3
            int16_t vertical_speed = (int16_t)ONBOARD_SENSORS.barometer.vertical_speed_cm_s;
            uint8_t payload_data[payload_length_vario] = {0};

            payload_data[0] = telemetry_type;

            payload_data[1] = (vertical_speed >> 8) & 0xFF;
            payload_data[2] = vertical_speed & 0xFF;

            uint8_t crc = crc8(payload_data, payload_length_vario);

            telemetry_data[0] = 0xC8;
            telemetry_data[1] = payload_length_vario + 1;

            telemetry_data[2] = payload_data[0];

            telemetry_data[3] = payload_data[1];
            telemetry_data[4] = payload_data[2];
            telemetry_data[5] = crc;

            HAL_UART_Transmit_DMA(crsf_uart, telemetry_data, payload_length_vario + 3);
        break;*/

        case 0x09: {		// Baro / vertical speed
            #define payload_length_baro 4
            BARO_PROCESSED_T baro_data = BARO_GET_DATA();

            uint16_t baro_height = (uint16_t)(baro_data.height * 10 + 10000) & 0x7FFF;

            uint8_t payload_data[payload_length_baro] = {0};
            payload_data[0] = telemetry_type;
            payload_data[1] = (baro_height >> 8) & 0xFF;
            payload_data[2] = baro_height & 0xFF;
            payload_data[3] = 0;

            uint8_t crc = crc8(payload_data, payload_length_baro);

            telemetry_data[0] = 0xC8;
            telemetry_data[1] = payload_length_baro + 1;

            telemetry_data[2] = payload_data[0];

            telemetry_data[3] = payload_data[1];
            telemetry_data[4] = payload_data[2];
            telemetry_data[5] = payload_data[3];
            telemetry_data[6] = crc;

            HAL_UART_Transmit_DMA(crsf_uart, telemetry_data, payload_length_baro + 3);
        break;
        }

        /*case 0x1E: {	// attitude
            #define payload_length_attitude 7
            uint8_t payload_data[payload_length_attitude] = {0};
            int16_t pitch = (int16_t)(ONBOARD_SENSORS.gyro.pitch_angle * 10000.0f);
            int16_t roll = (int16_t)(ONBOARD_SENSORS.gyro.roll_angle * 10000.0f);
            int16_t yaw = (int16_t)(0);

            payload_data[0] = telemetry_type;

            payload_data[1] = (pitch >> 8) & 0xFF;
            payload_data[2] = pitch & 0xFF;

            payload_data[3] = (roll >> 8) & 0xFF;
            payload_data[4] = roll & 0xFF;

            payload_data[5] = (yaw >> 8) & 0xFF;
            payload_data[6] = yaw & 0xFF;

            uint8_t crc = crc8(payload_data, payload_length_attitude);
            telemetry_data[0] = 0xC8;
            telemetry_data[1] = payload_length_attitude + 1;
            telemetry_data[2] = payload_data[0];

            telemetry_data[3] = payload_data[1];
            telemetry_data[4] = payload_data[2];

            telemetry_data[5] = payload_data[3];
            telemetry_data[6] = payload_data[4];

            telemetry_data[7] = payload_data[5];
            telemetry_data[8] = payload_data[6];

            telemetry_data[9] = crc;
            HAL_UART_Transmit_DMA(crsf_uart, telemetry_data, payload_length_attitude + 3);
        break;
        }*/

        case 0x21: {		// flight state
            const uint8_t* message = FLIGHT_STATE_GET_MODE_NAME();
            uint8_t length_counter = 0;
            while(*(message + length_counter) != '\0'){
                length_counter ++;
                if(length_counter > 60) return;
            }
            uint8_t string_length = length_counter + 1;

            uint8_t payload_data[string_length + 1];
            payload_data[0] = telemetry_type;

            for(int i = 0; i <= length_counter; i++){
                payload_data[i + 1] = *(message + i);
            }
            uint8_t crc = crc8(payload_data, string_length + 1);

            telemetry_data[0] = FC_BROADCAST_BYTE;
            telemetry_data[1] = string_length + 2;
            memcpy(&telemetry_data[2], payload_data, string_length + 1);
            telemetry_data[string_length + 3] = crc;
            HAL_UART_Transmit_DMA(crsf_uart, telemetry_data, string_length + 4);
        break;
        }

        case 0x02: {		// GPS standard
            #define payload_length_gps_simple 16
            GPS_PROCESSED_T gps_data = GPS_GET_DATA();

            int32_t latitude = gps_data.pos.lat;       // degree / 10`000`000
            int32_t longitude = gps_data.pos.lon;      // degree / 10`000`000
            uint16_t groundspeed = (uint16_t)(gps_data.movement.gspeed * 0.000036f);   // km/h / 100
            uint16_t heading = (uint16_t)(gps_data.movement.course_over_ground / 1000.0f);       // degree / 100
            uint16_t altitude = (uint16_t)((gps_data.movement.heightMSL / 1000) + 1000);      // meter - 1000m offset
            uint8_t satellites = gps_data.status.num_sv;     // # of sats in view
            uint8_t payload_data[payload_length_gps_simple] = {0};

            payload_data[0] = telemetry_type;

            payload_data[1] = (latitude >> 24) & 0xFF;
            payload_data[2] = (latitude >> 16) & 0xFF;
            payload_data[3] = (latitude >> 8) & 0xFF;
            payload_data[4] = latitude & 0xFF;

            payload_data[5] = (longitude >> 24) & 0xFF;
            payload_data[6] = (longitude >> 16) & 0xFF;
            payload_data[7] = (longitude >> 8) & 0xFF;
            payload_data[8] = longitude & 0xFF;

            payload_data[9] = (groundspeed >> 8) & 0xFF;
            payload_data[10] = groundspeed & 0xFF;

            payload_data[11] = (heading >> 8) & 0xFF;
            payload_data[12] = heading & 0xFF;

            payload_data[13] = (altitude >> 8) & 0xFF;
            payload_data[14] = altitude & 0xFF;

            payload_data[15] = satellites;

            uint8_t crc = crc8(payload_data, payload_length_gps_simple);

            telemetry_data[0] = FC_BROADCAST_BYTE;
            telemetry_data[1] = payload_length_gps_simple + 1;		// payload with telemetry type included length byte with CRC bit added

            memcpy(&telemetry_data[2], payload_data, payload_length_gps_simple);
            telemetry_data[payload_length_gps_simple + 2] = crc;
            HAL_UART_Transmit_DMA(crsf_uart, telemetry_data, payload_length_gps_simple + 3);
        break;
        }

        case 0x23: {		// GPS home
            #define payload_length_gps_simple_rth 11
            FLIGHT_STATE_GPS_HOME_POINT gps_home = FLIGHT_STATE_GET_GPS_HOME();
            if(!gps_home.home_point_set) break;
            GPS_PROCESSED_T gps_data = gps_home.gps_home_point;

            int32_t latitude = gps_data.pos.lat;       // degree / 10`000`000
            int32_t longitude = gps_data.pos.lon;      // degree / 10`000`000
            uint16_t altitude = (uint16_t)((gps_data.movement.heightMSL / 1000) + 1000);      // meter - 1000m offset
            uint8_t payload_data[payload_length_gps_simple_rth] = {0};

            payload_data[0] = telemetry_type;

            payload_data[1] = (latitude >> 24) & 0xFF;
            payload_data[2] = (latitude >> 16) & 0xFF;
            payload_data[3] = (latitude >> 8) & 0xFF;
            payload_data[4] = latitude & 0xFF;

            payload_data[5] = (longitude >> 24) & 0xFF;
            payload_data[6] = (longitude >> 16) & 0xFF;
            payload_data[7] = (longitude >> 8) & 0xFF;
            payload_data[8] = longitude & 0xFF;

            payload_data[9] = (altitude >> 8) & 0xFF;
            payload_data[10] = altitude & 0xFF;

            uint8_t crc = crc8(payload_data, payload_length_gps_simple_rth);

            telemetry_data[0] = FC_BROADCAST_BYTE;
            telemetry_data[1] = payload_length_gps_simple_rth + 1;		// payload with telemetry type included length byte with CRC bit added

            memcpy(&telemetry_data[2], payload_data, payload_length_gps_simple_rth);
            telemetry_data[payload_length_gps_simple_rth + 2] = crc;
            HAL_UART_Transmit_DMA(crsf_uart, telemetry_data, payload_length_gps_simple_rth + 3);
        break;
        }

        case 0x0A: {		// Airspeed
            uint8_t payload_data[3] = {telemetry_type, 0x00, 0x64};
            uint8_t crc = crc8(payload_data, 3);
            telemetry_data[0] = 0xC8;
            telemetry_data[1] = 4;
            telemetry_data[2] = payload_data[0];
            telemetry_data[3] = payload_data[1];
            telemetry_data[4] = payload_data[2];
            telemetry_data[5] = crc;
            HAL_UART_Transmit_DMA(crsf_uart, telemetry_data, 6);
        break;
        }

        case 0x08: {		//Batt Info
            POWER_DATA_T power = POWER_GET_DATA();
            power_config_t power_conf = POWER_MEASUREMENT_GET_CONFIG();
            int16_t vbat = (int16_t)(power.voltage / 100);
            int16_t curr = (int16_t)(power.current / 100);
            uint32_t cap_used_mAh = power.capacity_used_mAh;

            uint8_t payload_data[9] = {0};

            payload_data[0] = telemetry_type;

            payload_data[1] = (vbat >> 8) & 0xFF;   // voltage
            payload_data[2] = vbat & 0xFF;

            payload_data[3] = (curr >> 8) & 0xFF;    // current
            payload_data[4] = curr & 0xFF;

            payload_data[5] = (cap_used_mAh >> 16) & 0xFF;    // capayity used
            payload_data[6] = (cap_used_mAh >> 8) & 0xFF;
            payload_data[7] = cap_used_mAh & 0xFF;

            payload_data[8] = (100 * cap_used_mAh) / power_conf.battery_capacity_mAh;    // battery used in %
            uint8_t crc = crc8(payload_data, 9);
            telemetry_data[0] = 0xC8;
            telemetry_data[1] = 10;
            telemetry_data[2] = payload_data[0];
            telemetry_data[3] = payload_data[1];
            telemetry_data[4] = payload_data[2];
            telemetry_data[5] = payload_data[3];
            telemetry_data[6] = payload_data[4];
            telemetry_data[7] = payload_data[5];
            telemetry_data[8] = payload_data[6];
            telemetry_data[9] = payload_data[7];
            telemetry_data[10] = payload_data[8];
            telemetry_data[11] = crc;

            HAL_UART_Transmit_DMA(crsf_uart, telemetry_data, 12);
        break;
        }
        
        default:
        break;
    }
}