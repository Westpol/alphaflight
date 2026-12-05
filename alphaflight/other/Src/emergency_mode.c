#include "emergency_mode.h"

#include "scheduler.h"
#include "independent_watchdog.h"
#include "status_led.h"
#include "servo.h"
#include "spi.h"
#include "stm32h7xx_ll_gpio.h"
#include "lsm6dso.h"
#include "bmp390.h"
#include "mmc5983ma.h"
#include "dshot.h"
#include "crossfire.h"
#include "gps.h"
#include "osd.h"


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

void EMERGENCY_MODE_RUN(void){
    IWDG_INIT(IWDG1, TIM17);
    IWDG_DISABLE();

    STATUS_LED_INIT();

    TIMER_INIT(TIM23, TIM24);
    TIMER_START();

    SPI_INIT(SPI_DEVICE_IMU, &hspi1, GPIOC, LL_GPIO_PIN_4);   // initialize SPI devices
    SPI_INIT(SPI_DEVICE_BARO, &hspi4, GPIOE, LL_GPIO_PIN_4);
    SPI_INIT(SPI_DEVICE_MAGNETO, &hspi4, GPIOC, LL_GPIO_PIN_13);

    int32_t imu_task_index = SCHEDULER_REGISTER_TASK(IMU_READ_DATA, 600, false, 500, 800, 25, "Gyro Read");  // init IMU and register task in case of DRDY mode
    IMU_INIT(SPI_DEVICE_IMU, imu_task_index, &hdma_spi1_rx);

    BARO_INIT(SPI_DEVICE_BARO);

    MAGNETO_INIT(SPI_DEVICE_MAGNETO);

    DSHOT_INIT();

    SERVO_INIT(TIM2, TIM3);

    GPS_INIT(&huart3);
    CRSF_INIT(&huart2);
    OSD_INIT(&huart8);
    POWER_MEASUREMENT_INIT(&hadc1);
    // add minimal config here

    IWDG_ENABLE();
    while(1){
        SCHEDULER_LOOP();
    }
}