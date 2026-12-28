#include "emergency_mode.h"

#include "main.h"
#include "stm32h723xx.h"
#include "stm32h7xx_hal.h"


extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;

extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi4;
extern DMA_HandleTypeDef hdma_spi1_rx;
extern DMA_HandleTypeDef hdma_spi1_tx;

extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart8;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_uart8_rx;
extern DMA_HandleTypeDef hdma_uart8_tx;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;
extern DMA_HandleTypeDef hdma_usart3_rx;

__attribute__((section(".noinit"), aligned(32), used)) EMERGENCY_MODE_NOINIT_DATA emergency_mode_data;


static inline uint32_t HZ_TO_US(float hz);
static void update_emergency_mode_crc(void);
static bool validate_emergency_mode_data(void);
static uint32_t generate_crc32_hw(uint8_t* buffer_pointer, uint32_t size);

void EMERGENCY_MODE_NORMAL_BOOT_INIT(void){
    emergency_mode_data.magic = EMERGENCY_MODE_DATA_MAGIC;
    emergency_mode_data.valid_snapshot = EMERGENCY_MODE_INVALID_SNAPSHOT;
    emergency_mode_data.crc = 0;
}

void EMERGENCY_MODE_TAKE_DATA_SNAPSHOT(void){
    emergency_mode_data.magic = EMERGENCY_MODE_DATA_MAGIC;
    emergency_mode_data.servo_config = SERVO_GET_CONFIG();
    emergency_mode_data.dshot_config = DSHOT_GET_CONFIG();
    emergency_mode_data.valid_snapshot = EMERGENCY_MODE_VALID_SNAPSHOT;
    emergency_mode_data.crc = generate_crc32_hw((uint8_t*)&emergency_mode_data, offsetof(EMERGENCY_MODE_NOINIT_DATA, crc));     // minus 4 to not CRC the CRC value
}

void EMERGENCY_MODE_RUN(void){
    IWDG_INIT(IWDG1, TIM17);
    IWDG_DISABLE();
    if(!validate_emergency_mode_data()){
        DSHOT_SET_CONFIG(DSHOT_GET_CONFIG());   // emergency init with hardcoded default values
        SERVO_SET_CONFIG(SERVO_GET_DEFAULT_CONFIG());
    }
    else{
        DSHOT_SET_CONFIG(emergency_mode_data.dshot_config);
        SERVO_SET_CONFIG(emergency_mode_data.servo_config);
    }

    STATUS_LED_INIT();

    TIMER_INIT(TIM23, TIM24);
    TIMER_START();

    SPI_INIT(SPI_DEVICE_IMU, &hspi1, GPIOC, LL_GPIO_PIN_4);   // initialize SPI devices
    SPI_INIT(SPI_DEVICE_MAGNETO, &hspi4, GPIOC, LL_GPIO_PIN_13);

    int32_t imu_task_index = SCHEDULER_REGISTER_TASK(IMU_READ_DATA, 600, false, 500, 800, 25, "Gyro Read");  // init IMU and register task in case of DRDY mode
    IMU_INIT(SPI_DEVICE_IMU, imu_task_index, &hdma_spi1_rx);

    MAGNETO_INIT(SPI_DEVICE_MAGNETO);

    DSHOT_INIT();

    SERVO_INIT(TIM2, TIM3);

    SCHEDULER_REGISTER_TASK(DSHOT_TRANSMIT, HZ_TO_US(1000), false, 0, 0, 20, "DSHOT TX");
    CRSF_SET_PARSER_TASK_PID(SCHEDULER_REGISTER_TASK(CRSF_PARSE_DMA, 100, false, 50, 150, 50, "CRSF Parsing"));
    GPS_SET_PARSER_TASK_PID(SCHEDULER_REGISTER_TASK(GPS_PARSE_DMA, 100, false, 50, 150, 50, "GPS Parsing"));
    SCHEDULER_REGISTER_TASK(FC_DIRECT_LAW, HZ_TO_US(200), false, 0, 0, 10, "FC Dir Law");
    SCHEDULER_REGISTER_TASK(IWDG_RESET_COUNTER, HZ_TO_US(10), false, 0, 0, 1000, "Watchdog bumper");
    SCHEDULER_REGISTER_TASK(POWER_MEASUREMENT_START_DMA_READ, HZ_TO_US(100), false, 100, 100, 100, "ADC DMA start");

    GPS_INIT(&huart3);
    CRSF_INIT(&huart2);
    OSD_INIT(&huart8);
    POWER_MEASUREMENT_INIT(&hadc1);
    // add minimal config here

    STATUS_LED_SET_R(500);  // show emergency mode

    IWDG_ENABLE();


    SCHEDULER_LOOP();
    
    while(1){}
}

void EMERGENCY_MODE_SET_GPS_HOME(GPS_PROCESSED_T gps){
    emergency_mode_data.gps_home_point.gps_home_point = gps;
    emergency_mode_data.gps_home_point.home_point_set = 1;
    update_emergency_mode_crc();
}

static void update_emergency_mode_crc(void){
    emergency_mode_data.crc = generate_crc32_hw((uint8_t*)&emergency_mode_data, offsetof(EMERGENCY_MODE_NOINIT_DATA, crc));     // minus 4 to not CRC the CRC value
}

static bool validate_emergency_mode_data(void){
    if(emergency_mode_data.magic != EMERGENCY_MODE_DATA_MAGIC) return false;
    if(emergency_mode_data.valid_snapshot != EMERGENCY_MODE_VALID_SNAPSHOT) return false;
    uint32_t calculated_crc = generate_crc32_hw((uint8_t*)&emergency_mode_data, offsetof(EMERGENCY_MODE_NOINIT_DATA, crc));
    if(emergency_mode_data.crc != calculated_crc) return false;
    return true;
}

static uint32_t generate_crc32_hw(uint8_t* buffer_pointer, uint32_t size){      // buffer pointer MUST BE pointing at first byte of block
    CRC->CR |= CRC_CR_RESET;    // reset crc engine
    uint32_t* p = (uint32_t*)buffer_pointer;
    for(size_t i = 0; i < size / 4; i++){       // sd_usable_block_size_bytes / 4 comes from 4092 byte block size divided by 4 bytes (32 bit words used for CRC engine)
        CRC->DR = p[i];
    }
    return CRC->DR ^0xFFFFFFFF;
}

static inline uint32_t HZ_TO_US(float hz){
    if (hz <= 0.0f) return 0xFFFFFFFF; // avoid div by zero
    float period = 1.0f / hz * 1e6f;
    if (period > 0xFFFFFFFF) return 0xFFFFFFFF; // clamp to max uint32
    return (uint32_t)period;
}