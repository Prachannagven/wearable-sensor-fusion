#include "periph-drivers/rcc.h"
#include "periph-drivers/gpio.h"
#include "periph-drivers/i2c.h"
#include "periph-drivers/spi.h"
#include "periph-drivers/uart.h"
#include "sensor-drivers/mpu6050.h"
#include "sensor-drivers/bmp280.h"
#include "sensor-drivers/max30100.h"
#include "sensor-drivers/neo6m.h"
#include "sensor-drivers/ssd1306.h"
#include "app/alert_io.h"
#include "app/telemetry.h"

#include <stdio.h>

static I2C_Bus_t     g_i2c2;     /* MPU-92/65 + HW-611 (BMP280) */
static I2C_Bus_t     g_i2c3;     /* MAX30100 / MAX30102 */
static SPI_Bus_t     g_spi2;     /* NFP1315-51A OLED */
static UART_Port_t   g_uart2;    /* GY-GPS6MV2 (9600 baud) */
static UART_Port_t   g_uart3;    /* Laptop debug/telemetry console (115200 baud) */

static MPU9265_Handle_t g_mpu;
static BMP280_Handle_t  g_bmp;
static MAX3010X_Handle_t g_max;
static GPS_Handle_t     g_gps;
static OLED_Handle_t    g_oled;
static AlertIO_Handle_t g_io;
static Telemetry_Handle_t g_telem;

/* Discovery onboard LEDs: PD12=Green, PD13=Orange, PD14=Red, PD15=Blue */
#define LED_GREEN_PIN  (1U << 12)
#define LED_RED_PIN    (1U << 14)
#define BUZZER_PIN     (1U << 8)   /* PE8 */
#define BTN_USER_PIN   (1U << 0)   /* PA0 */

void SysTick_Handler(void) {
    SysTick_1ms_Handler();
    AlertIO_Tick_1ms(&g_io);
}

void USART2_IRQHandler(void) {
    GPS_UART_IdleCallback(&g_gps);
}

/* DMA1 Stream 6 = USART2_TX, Stream 5 = USART2_RX, Stream 3 = USART3_TX, Stream 4 = SPI2_TX */
void DMA1_Stream3_IRQHandler(void) {
    if ((DMA1->LISR & DMA_LISR_TCIF3) != 0U) {
        DMA1->LIFCR = DMA_LIFCR_CTCIF3;
        Telemetry_TxCpltCallback(&g_telem);
    }
}

void DMA1_Stream4_IRQHandler(void) {
    if ((DMA1->HISR & DMA_HISR_TCIF4) != 0U) {
        DMA1->HIFCR = DMA_HIFCR_CTCIF4;
        OLED_DMA_TxCpltCallback(&g_oled);
    }
}

void EXTI0_IRQHandler(void) {
    if ((EXTI->PR & BTN_USER_PIN) != 0U) {
        EXTI->PR = BTN_USER_PIN;
        Button_EXTI_Callback(&g_io, GetTick_ms());
    }
}

static void discovery_board_io_init(void) {
    GPIO_PinCfg_t led_g = {GPIOD, LED_GREEN_PIN, GPIO_MODE_OUTPUT, GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    GPIO_PinCfg_t led_r = {GPIOD, LED_RED_PIN,   GPIO_MODE_OUTPUT, GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    GPIO_PinCfg_t buz   = {GPIOE, BUZZER_PIN,    GPIO_MODE_OUTPUT, GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    GPIO_PinCfg_t btn   = {GPIOA, BTN_USER_PIN,  GPIO_MODE_INPUT,  GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_RISING};
    (void)GPIO_InitPin(&led_g);
    (void)GPIO_InitPin(&led_r);
    (void)GPIO_InitPin(&buz);
    (void)GPIO_InitPin(&btn);
    NVIC_EnableIRQ(EXTI0_IRQn);
    AlertIO_Init(&g_io, GPIOE, BUZZER_PIN, GPIOA, BTN_USER_PIN);
}

static void log_line(const char *msg) {
    (void)UART_SendString_Blocking(&g_uart3, msg);
}

int main(void) {
    char report[256];

    (void)SystemClock_168MHz_Init();
    SysTick_1ms_Init();
    discovery_board_io_init();

    UART_PortCfg_t u3_cfg = {USART3, 115200U, MCU_APB1_HZ, 100U};
    (void)UART_Port_Init(&g_uart3, &u3_cfg);
    (void)Telemetry_Init(&g_telem, &g_uart3, DMA1_Stream3, 4U, TELEM_MODE_CSV);

    log_line("\r\n=== STM32F407 Bare-Metal Wearable Bring-Up ===\r\n");

    I2C_BusCfg_t i2c2_cfg = {I2C2, 400000U, 50U};
    I2C_BusCfg_t i2c3_cfg = {I2C3, 400000U, 50U};
    (void)I2C_Bus_Init(&g_i2c2, &i2c2_cfg);
    (void)I2C_Bus_Init(&g_i2c3, &i2c3_cfg);

    SPI_BusCfg_t spi2_cfg = {SPI2, SPI_CR1_BR_2, 50U}; /* 42 MHz / 8 = 5.25 MHz */
    (void)SPI_Bus_Init(&g_spi2, &spi2_cfg);

    /* 1. OLED NFP1315-51A on SPI2: CS=PB12, DC=PD10, RES=PD11 */
    Sensor_Status_t st_oled = OLED_Init(&g_oled, &g_spi2, GPIOB, (1U << 12), GPIOD, (1U << 10), GPIOD, (1U << 11));
    snprintf(report, sizeof(report), "[OLED] status=%d\r\n", (int)st_oled);
    log_line(report);
    if (st_oled == SENSOR_OK) {
        OLED_ShowBootScreen(&g_oled);
        (void)OLED_Flush_Blocking(&g_oled);
    }

    /* 2. MPU-92/65 on I2C2 (0x68) */
    MPU9265_Config_t mpu_cfg = {MPU_ACCEL_8G, MPU_GYRO_500DPS, MPU_DLPF_20HZ, 9U, false};
    Sensor_Status_t st_mpu = MPU_Init(&g_mpu, &g_i2c2, MPU9265_I2C_ADDR_LOW, &mpu_cfg);
    uint8_t mpu_id = 0U;
    (void)MPU_WhoAmI(&g_mpu, &mpu_id);
    snprintf(report, sizeof(report), "[MPU]  status=%d WHO_AM_I=0x%02X\r\n", (int)st_mpu, (unsigned)mpu_id);
    log_line(report);

    /* 3. HW-611 (BMP280) on I2C2 (0x76; try 0x77 if not found) */
    BMP280_Config_t bmp_cfg = {BMP280_MODE_NORMAL, BMP280_OSRS_X2, BMP280_OSRS_X4, BMP280_FILTER_X4, BMP280_STANDBY_62_5MS};
    uint16_t bmp_addr = BMP280_I2C_ADDR_LOW;
    Sensor_Status_t st_bmp = BMP280_Init(&g_bmp, &g_i2c2, bmp_addr, &bmp_cfg);
    if (st_bmp == SENSOR_ERR_BUS || st_bmp == SENSOR_ERR_TIMEOUT) {
        bmp_addr = BMP280_I2C_ADDR_HIGH;
        st_bmp = BMP280_Init(&g_bmp, &g_i2c2, bmp_addr, &bmp_cfg);
    }
    uint8_t bmp_id = 0U;
    (void)BMP280_ReadChipID(&g_bmp, &bmp_id);
    snprintf(report, sizeof(report), "[BMP]  status=%d addr=0x%02X chip_id=0x%02X\r\n",
             (int)st_bmp, (unsigned)(bmp_addr >> 1), (unsigned)bmp_id);
    log_line(report);

    /* 4. MAX30100 / MAX30102 on I2C3 (0x57) — try 30102 first, fallback to 30100 */
    MAX3010X_Config_t max_cfg = {
        MAX_VARIANT_30102, MAX_MODE_SPO2, 0x1FU, 0x1FU,
        MAX_SR_100HZ, MAX_PW_411US, MAX_ADC_4096NA, MAX_AVG_4, true
    };
    Sensor_Status_t st_max = MAX_Init(&g_max, &g_i2c3, &max_cfg);
    if (st_max == SENSOR_ERR_ID) {
        max_cfg.variant = MAX_VARIANT_30100;
        st_max = MAX_Init(&g_max, &g_i2c3, &max_cfg);
    }
    uint8_t part_id = 0U;
    (void)MAX_ReadPartID(&g_max, &part_id);
    snprintf(report, sizeof(report), "[MAX]  status=%d variant=%d part_id=0x%02X\r\n",
             (int)st_max, (int)max_cfg.variant, (unsigned)part_id);
    log_line(report);

    /* 5. GY-GPS6MV2 on USART2 (9600 baud, DMA1 Stream 5 Channel 4) */
    UART_PortCfg_t u2_cfg = {USART2, 9600U, MCU_APB1_HZ, 100U};
    (void)UART_Port_Init(&g_uart2, &u2_cfg);
    Sensor_Status_t st_gps = GPS_Init(&g_gps, &g_uart2, DMA1_Stream5, 4U);
    NVIC_EnableIRQ(USART2_IRQn);
    snprintf(report, sizeof(report), "[GPS]  status=%d (USART2 9600 baud circular DMA)\r\n", (int)st_gps);
    log_line(report);

    if (st_mpu == SENSOR_OK && st_bmp == SENSOR_OK && st_max == SENSOR_OK) {
        GPIO_WritePin(GPIOD, LED_GREEN_PIN, GPIO_PIN_SET);
        Buzzer_BeepPattern(&g_io, BUZZER_PATTERN_SINGLE_BEEP);
    } else {
        GPIO_WritePin(GPIOD, LED_RED_PIN, GPIO_PIN_SET);
    }

    uint32_t last_print = 0U;
    while (1) {
        uint32_t now = GetTick_ms();
        GPS_ProcessBuffer(&g_gps, now);

        if ((now - last_print) >= 500U) {
            last_print = now;

            if (st_mpu == SENSOR_OK && MPU_ReadRaw_Blocking(&g_mpu) == SENSOR_OK) {
                MPU_ParseRawToSI(&g_mpu, now);
            }
            if (st_bmp == SENSOR_OK && BMP280_ReadRaw_Blocking(&g_bmp) == SENSOR_OK) {
                (void)BMP280_CompensateTemp(&g_bmp, g_bmp.raw.adc_t);
                (void)BMP280_CompensatePressure(&g_bmp, g_bmp.raw.adc_p);
            }
            MAX3010X_Sample_t ppg = {0};
            bool got_ppg = (st_max == SENSOR_OK) && (MAX_ReadFIFOSample_Blocking(&g_max, &ppg) == SENSOR_OK);

            snprintf(report, sizeof(report),
                     "t=%lums | Acc=(%.2f,%.2f,%.2f)g Gyro=(%.1f,%.1f,%.1f)dps | P=%.1fPa T=%.1fC | PPG_IR=%lu (cnt=%u) | GPS=%s (sats=%u)\r\n",
                     (unsigned long)now,
                     g_mpu.data.accel_g.x, g_mpu.data.accel_g.y, g_mpu.data.accel_g.z,
                     g_mpu.data.gyro_dps.x, g_mpu.data.gyro_dps.y, g_mpu.data.gyro_dps.z,
                     g_bmp.data.pressure_pa, g_bmp.data.temp_c,
                     got_ppg ? (unsigned long)ppg.ir : 0UL,
                     g_max.finger_detected ? 1U : 0U,
                     g_gps.fix.is_valid ? "FIX" : "NOFIX",
                     (unsigned)g_gps.fix.num_satellites);
            log_line(report);

            if (st_oled == SENSOR_OK && !OLED_IsBusy(&g_oled)) {
                OLED_DashboardData_t dash = {
                    .bpm = 0U, .hr_valid = false, .step_count = 0U,
                    .activity = ACT_STANDING_STILL, .gps_fix = g_gps.fix.is_valid
                };
                OLED_ShowDashboard(&g_oled, &dash);
                (void)OLED_Flush_Blocking(&g_oled);
            }
        }
    }
}
