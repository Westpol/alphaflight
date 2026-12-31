#include "gps.h"

#include <stdint.h>
#include <string.h>
#include <time.h>

#include "stm32h7xx_hal_uart.h"
#include "timer.h"
#include "usb.h"

#define DMA_IDX(i) ((i) & (DMA_BUFFER_SIZE - 1))

static UART_HandleTypeDef* gps_uart;

static volatile struct{
    uint16_t head;
    uint16_t tail;
} gps_parser = {0};

//mktime(struct tm *_timeptr)
typedef struct __attribute__((packed)){
    uint32_t iTOW;
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t min;
    uint8_t sec;
    uint8_t valid;
    uint32_t tAcc;
    int32_t nano;
    uint8_t fixType;
    uint8_t flags;
    uint8_t flags2;
    uint8_t numSV;
    int32_t lon;    // 1e-7 deg
    int32_t lat;    // 1e-7 deg
    int32_t height; // mm
    int32_t hMSL;   // mm
    uint32_t hAcc;  // mm
    uint32_t vAcc;  // mm
    int32_t velN;   // mm/s
    int32_t velE;   // mm/s
    int32_t velD;   // mm/s
    int32_t gSpeed; // mm/s
    int32_t headMot; // 1e-5 deg
    uint32_t sAcc;  // mm/s
    uint32_t headAcc; // 1e-5 deg
    uint16_t pDOP;  // 0.01
    uint16_t flags3;
    uint8_t reserved[4];
    int32_t headVeh; // 1e-5 deg
    int16_t magDec; // 1e-2 deg
    uint16_t magAcc; // 1e-2 deg
} gps_nav_pvt_t;

static struct __attribute__((packed)){
    uint8_t header_1;
    uint8_t header_2;
    uint8_t class;
    uint8_t id;
    uint16_t len;
    gps_nav_pvt_t data;
    uint8_t checksum_a;
    uint8_t checksum_b;
} gps_nav_pvt;

#define DMA_BUFFER_SIZE 512
__attribute__((section(".dma_rx"))) static uint8_t gps_dma_buffer[DMA_BUFFER_SIZE] = {0};

static GPS_PROCESSED_T gps_processed = {0};

static bool validate_ubx_crc(uint16_t buffer_index_start, uint16_t len, uint8_t checksum_a, uint8_t checksum_b){
    uint8_t ck_a = 0, ck_b = 0;

    for(uint16_t i = 0; i < len; i++){
        ck_a = ck_a + gps_dma_buffer[DMA_IDX(i + buffer_index_start)];
        ck_b = ck_b + ck_a;
    }

    return (ck_a == checksum_a && ck_b == checksum_b);
}

static uint32_t GPS_DATETIME_TO_UNIX(uint16_t year, uint8_t month, uint8_t day,
                                     uint8_t hour, uint8_t min, uint8_t sec) {
    if (year < 2025) return 0;

    // Days per month, non-leap year
    static const uint8_t days_in_month[] = { 31,28,31,30,31,30,31,31,30,31,30,31 };

    uint32_t days = 0;

    // Add days for years since 1970
    for (uint16_t y = 1970; y < year; y++) {
        days += (y % 4 == 0 && (y % 100 != 0 || y % 400 == 0)) ? 366 : 365;
    }

    // Add days for months in current year
    for (uint8_t m = 1; m < month; m++) {
        days += days_in_month[m - 1];
        if (m == 2 && (year % 4 == 0 && (year % 100 != 0 || year % 400 == 0))) {
            days += 1; // Leap day
        }
    }

    // Add days in current month
    days += day - 1;

    return days * 86400 + hour * 3600 + min * 60 + sec;
}

static GPS_RETURN_TYPE gps_convert_data(void){

    gps_processed.pos.lat = gps_nav_pvt.data.lat;
    gps_processed.pos.lon = gps_nav_pvt.data.lon;

    gps_processed.movement.course_over_ground = gps_nav_pvt.data.headMot;
    gps_processed.movement.gspeed = gps_nav_pvt.data.gSpeed;
    gps_processed.movement.heightMSL = gps_nav_pvt.data.hMSL;
    gps_processed.movement.velD = gps_nav_pvt.data.velD;
    gps_processed.movement.velE = gps_nav_pvt.data.velE;
    gps_processed.movement.velN = gps_nav_pvt.data.velN;

    gps_processed.status.fix_type = gps_nav_pvt.data.fixType;
    gps_processed.status.num_sv = gps_nav_pvt.data.numSV;

    gps_processed.acc.heading_acc = gps_nav_pvt.data.headAcc;
    gps_processed.acc.horizontal_acc = gps_nav_pvt.data.hAcc;
    gps_processed.acc.speed_acc = gps_nav_pvt.data.sAcc;
    gps_processed.acc.vertical_acc = gps_nav_pvt.data.vAcc;

    gps_processed.timestamp = GPS_DATETIME_TO_UNIX(gps_nav_pvt.data.year, gps_nav_pvt.data.month, gps_nav_pvt.data.day, gps_nav_pvt.data.hour, gps_nav_pvt.data.min, gps_nav_pvt.data.sec);

    return GPS_OKAY;
}

GPS_RETURN_TYPE GPS_INIT(UART_HandleTypeDef* uart){   // Assumes UART already initialized with correct settings
    if(uart == NULL) return GPS_FAIL;
    gps_uart = uart;

    HAL_UART_Receive_DMA(gps_uart, gps_dma_buffer, DMA_BUFFER_SIZE);
    __HAL_UART_ENABLE_IT(gps_uart, UART_IT_IDLE);

    return GPS_OKAY;
}


uint32_t GPS_PARSE_DMA(const task_info_t* task){
    uint16_t tail = gps_parser.tail;
    uint16_t head = gps_parser.head;
    uint16_t available = (head - tail) & (DMA_BUFFER_SIZE - 1);
    uint16_t counter = 0;   // to prevent lockups

    while(available >= 6 && counter < DMA_BUFFER_SIZE){

        if(0xB5 == gps_dma_buffer[DMA_IDX(tail)] && 0x62 == gps_dma_buffer[DMA_IDX(tail + 1)]){   // check for header, if not correct move forward one
            uint8_t class = gps_dma_buffer[DMA_IDX(tail + 2)];
            uint8_t id = gps_dma_buffer[DMA_IDX(tail + 3)];
            if(class == 0x01 && id == 0x07){ // nav pvt
                uint16_t payload_len = ((uint16_t) gps_dma_buffer[DMA_IDX(tail + 5)] << 8) | gps_dma_buffer[DMA_IDX(tail + 4)];
                uint16_t packet_len = payload_len + 8;

                if(payload_len != sizeof(gps_nav_pvt_t)) goto continue_parsing; // continue parsing, length doesn't macht, so something is fucked :)

                if(packet_len > available){    // return if not enough bytes available yet
                    gps_parser.tail = tail; // save current tail
                    return 0;
                }
                if(!validate_ubx_crc(DMA_IDX(tail + 2), payload_len + 4, gps_dma_buffer[DMA_IDX(tail + payload_len + 6)], gps_dma_buffer[DMA_IDX(tail + payload_len + 7)])) goto continue_parsing;
                uint8_t *dst = (uint8_t*)&gps_nav_pvt;
                for(uint16_t i = 0; i < sizeof(gps_nav_pvt); i++){
                    dst[i] = gps_dma_buffer[DMA_IDX(tail + i)];
                }
                tail = DMA_IDX(tail + packet_len);
                available -= packet_len;
                gps_parser.tail = tail;
                gps_convert_data();
                continue;
            }
            else if(class == 0x01 && id == 0x12){   // velned, discard for now
                uint16_t payload_len = ((uint16_t) gps_dma_buffer[DMA_IDX(tail + 5)] << 8) | gps_dma_buffer[DMA_IDX(tail + 4)];
                uint16_t packet_len = payload_len + 8;

                if (payload_len != 36) goto continue_parsing;

                if(packet_len > available){    // return if not enough bytes available yet
                    gps_parser.tail = tail; // save current tail
                    return 0;
                }

                if(!validate_ubx_crc(DMA_IDX(tail + 2), payload_len + 4, gps_dma_buffer[DMA_IDX(tail + payload_len + 6)], gps_dma_buffer[DMA_IDX(tail + payload_len + 7)])) goto continue_parsing;

                tail = DMA_IDX(tail + packet_len);
                available -= packet_len;
                gps_parser.tail = tail;
                continue;
            }
        }

        continue_parsing:
            tail = (tail + 1) & (DMA_BUFFER_SIZE - 1);
            available--;
            counter++;
    }
    gps_parser.tail = tail;
    return 0;
}


GPS_RETURN_TYPE GPS_UART_IDLE_CALLBACK(){
    gps_parser.head = DMA_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(gps_uart->hdmarx);
    SCHEDULER_REGISTER_THROWAWAY_TASK(GPS_PARSE_DMA, 50, "GPS Parsing");
    return GPS_CALLBACK_OKAY;
}

GPS_PROCESSED_T GPS_GET_DATA(){
    return gps_processed;
}

GPS_RETURN_TYPE GPS_PRINT_DATA(void){
    GPS_PROCESSED_T g = gps_processed;
    gps_nav_pvt_t n = gps_nav_pvt.data;
    USB_PRINTLN("Time: %02d.%02d.%d %02d:%02d:%02d\nSats: %d\nLat/Lon: %f,%f\nSpeed: %f\nHeading: %f\n", n.day, n.month, n.year, n.hour, n.min, n.sec, g.status.num_sv, g.pos.lat * 1e-7, g.pos.lon * 1e-7, g.movement.gspeed * 1e-3, g.movement.course_over_ground * 1e-5);
    return GPS_OKAY;
}

UART_HandleTypeDef* GPS_GET_UART(void){
    return gps_uart;
}