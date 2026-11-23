#include "board_config.h"
#include "periph-drivers/rcc.h"
#include "periph-drivers/gpio.h"
#include "periph-drivers/i2c.h"
#include "periph-drivers/spi.h"
#include "periph-drivers/uart.h"
#include "sensor-drivers/mpu9250.h"
#include "sensor-drivers/ak8963.h"
#include "sensor-drivers/bmp280.h"
#include "sensor-drivers/max30100.h"
#include "sensor-drivers/neo6m.h"
#include "sensor-drivers/ssd1306.h"
#include "app/alert_io.h"
#include "app/telemetry.h"

#include <stdio.h>
#include <string.h>

/* ============================================================================
 * Select ONE mode at a time to test individual drivers/sensors:
 *   0 = All sensors & peripherals together
 *   1 = GPIO, SysTick, LEDs, Buzzer (PE8) & User Button (PA0)
 *   2 = UART3 console TX & UART2 GPS circular DMA test
 *   3 = I2C3 & OLED NFP1315-51A display test
 *   4 = SPI2 MPU-9250 IMU and AK8963 diagnostic
 *   5 = I2C2 & HW-611 (BMP280) barometer test
 *   6 = I2C3 & MAX30100/30102 PPG sensor test
 * ============================================================================ */
#ifndef TEST_MODE
#define TEST_MODE  3
#endif

/* Discovery onboard LEDs & external I/O */
#define LED_GREEN_PIN   (1U << 12)  /* PD12 */
#define LED_ORANGE_PIN  (1U << 13)  /* PD13 */
#define LED_RED_PIN     (1U << 14)  /* PD14 */
#define LED_BLUE_PIN    (1U << 15)  /* PD15 */
#define BUZZER_PIN      (1U << 8)   /* PE8  */
#define BTN_USER_PIN    (1U << 0)   /* PA0  */

static I2C_Bus_t          g_i2c2;
static I2C_Bus_t          g_i2c3;
static SPI_Bus_t          g_spi2;
static UART_Port_t        g_uart2;
static UART_Port_t        g_uart3;

static MPU9250_Handle_t   g_mpu;
static BMP280_Handle_t    g_bmp;
static MAX3010X_Handle_t  g_max;
static GPS_Handle_t       g_gps;
static OLED_Handle_t      g_oled;
static AlertIO_Handle_t   g_io;
static Telemetry_Handle_t g_telem;

static char g_msg[256];

/* ==================== Interrupt Handlers ==================== */

void SysTick_Handler(void) {
    SysTick_1ms_Handler();
    AlertIO_Tick_1ms(&g_io);
}

void USART2_IRQHandler(void) {
    GPS_UART_IdleCallback(&g_gps);
}

void DMA1_Stream3_IRQHandler(void) {
    if ((DMA1->LISR & DMA_LISR_TCIF3) != 0U) {
        DMA1->LIFCR = DMA_LIFCR_CTCIF3;
        Telemetry_TxCpltCallback(&g_telem);
    }
}



void EXTI0_IRQHandler(void) {
    if ((EXTI->PR & BTN_USER_PIN) != 0U) {
        EXTI->PR = BTN_USER_PIN;
        Button_EXTI_Callback(&g_io, GetTick_ms());
    }
}

/* ==================== Helpers ==================== */

static void log_str(const char *s) {
    (void)UART_SendString_Blocking(&g_uart3, s);
}

static void init_board_gpio_and_console(void) {
    GPIO_PinCfg_t led_g = {GPIOD, LED_GREEN_PIN,  GPIO_MODE_OUTPUT, GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    GPIO_PinCfg_t led_o = {GPIOD, LED_ORANGE_PIN, GPIO_MODE_OUTPUT, GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    GPIO_PinCfg_t led_r = {GPIOD, LED_RED_PIN,    GPIO_MODE_OUTPUT, GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    GPIO_PinCfg_t led_b = {GPIOD, LED_BLUE_PIN,   GPIO_MODE_OUTPUT, GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    GPIO_PinCfg_t buz   = {GPIOE, BUZZER_PIN,     GPIO_MODE_OUTPUT, GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    GPIO_PinCfg_t btn   = {GPIOA, BTN_USER_PIN,   GPIO_MODE_INPUT,  GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_RISING};

    (void)GPIO_InitPin(&led_g);
    (void)GPIO_InitPin(&led_o);
    (void)GPIO_InitPin(&led_r);
    (void)GPIO_InitPin(&led_b);
    (void)GPIO_InitPin(&buz);
    (void)GPIO_InitPin(&btn);

    NVIC_EnableIRQ(EXTI0_IRQn);
    AlertIO_Init(&g_io, GPIOE, BUZZER_PIN, GPIOA, BTN_USER_PIN);

    UART_PortCfg_t u3_cfg = {BOARD_CONSOLE_UART, 115200U, MCU_APB1_HZ, 100U};
    (void)UART_Port_Init(&g_uart3, &u3_cfg);
    (void)Telemetry_Init(&g_telem, &g_uart3, DMA1_Stream3, 4U, TELEM_MODE_CSV);

    NVIC_EnableIRQ(DMA1_Stream3_IRQn);

    /* Sensor power-up settle. The modules' onboard regulators and the sensors' own power-on reset need a few
     * ms; the MCU reaches the first I2C transfer long before that. */
    Delay_ms(100U);
}

static Sensor_Status_t setup_oled(void) {
    I2C_BusCfg_t i2c3_cfg = {BOARD_PPG_DISPLAY_I2C, 100000U, 50U};
    (void)I2C_Bus_Init(&g_i2c3, &i2c3_cfg);

    Sensor_Status_t st = OLED_Init(&g_oled, &g_i2c3, OLED_I2C_ADDR_3C, NULL, 0U);
    if (st != SENSOR_OK) {
        st = OLED_Init(&g_oled, &g_i2c3, OLED_I2C_ADDR_3D, NULL, 0U);
    }
    return st;
}

static Sensor_Status_t setup_mpu(void) {
    SPI_BusCfg_t spi_cfg = {BOARD_IMU_SPI, BOARD_IMU_SPI_BAUD, 50U};
    if (SPI_Bus_Init(&g_spi2, &spi_cfg) != DRV_OK) return SENSOR_ERR_BUS;
    MPU9250_Config_t cfg = {MPU_ACCEL_8G, MPU_GYRO_500DPS, MPU_DLPF_20HZ, 9U, false};
    return MPU_Init(&g_mpu, &g_spi2, BOARD_IMU_CS_GPIO, BOARD_IMU_CS_PIN, &cfg);
}

static Sensor_Status_t setup_bmp(uint16_t *found_addr) {
    I2C_BusCfg_t i2c2_cfg = {BOARD_BAROMETER_I2C, 400000U, 50U};
    (void)I2C_Bus_Init(&g_i2c2, &i2c2_cfg);
    BMP280_Config_t cfg = {BMP280_MODE_NORMAL, BMP280_OSRS_X2, BMP280_OSRS_X4, BMP280_FILTER_X4, BMP280_STANDBY_62_5MS};

    uint16_t addr = BMP280_I2C_ADDR_LOW;
    Sensor_Status_t st = BMP280_Init(&g_bmp, &g_i2c2, addr, &cfg);
    if (st != SENSOR_OK && st != SENSOR_ERR_ID) {
        addr = BMP280_I2C_ADDR_HIGH;
        st = BMP280_Init(&g_bmp, &g_i2c2, addr, &cfg);
    }
    if (found_addr != NULL) *found_addr = addr;
    return st;
}

static Sensor_Status_t setup_max(MAX3010X_Variant_t *active_variant) {
    I2C_BusCfg_t i2c3_cfg = {BOARD_PPG_DISPLAY_I2C, 400000U, 50U};
    (void)I2C_Bus_Init(&g_i2c3, &i2c3_cfg);

    MAX3010X_Config_t cfg = {
        MAX_VARIANT_30102, MAX_MODE_SPO2, 0x1FU, 0x1FU,
        MAX_SR_100HZ, MAX_PW_411US, MAX_ADC_4096NA, MAX_AVG_4, true
    };
    Sensor_Status_t st = MAX_Init(&g_max, &g_i2c3, &cfg);
    if (st == SENSOR_ERR_ID) {
        cfg.variant = MAX_VARIANT_30100;
        /* The MAX30100 LED current field is only 4 bits wide (0x0..0xF, 0 .. 50 mA). Re-using the MAX30102
         * value 0x1F (6.2 mA there) would be masked to 0xF = 50 mA. 0x2 is ~7.6 mA, the closest equivalent. */
        cfg.red_led_pa = 0x02U;
        cfg.ir_led_pa  = 0x02U;
        st = MAX_Init(&g_max, &g_i2c3, &cfg);
    }
    if (active_variant != NULL) *active_variant = cfg.variant;
    return st;
}

static Sensor_Status_t setup_gps(void) {
    UART_PortCfg_t u2_cfg = {BOARD_GPS_UART, 9600U, MCU_APB1_HZ, 100U};
    (void)UART_Port_Init(&g_uart2, &u2_cfg);
    Sensor_Status_t st = GPS_Init(&g_gps, &g_uart2, DMA1_Stream5, 4U);
    NVIC_EnableIRQ(USART2_IRQn);
    return st;
}

/* ==================== Individual Test Runners ==================== */

#if (TEST_MODE == 1)
static void run_test_mode(void) {
    log_str("[TEST 1] GPIO + SysTick + Buzzer (PE8) + Button (PA0)\r\n");
    Buzzer_BeepPattern(&g_io, BUZZER_PATTERN_DOUBLE_BEEP);
    uint32_t last = 0U;
    while (1) {
        uint32_t now = GetTick_ms();
        if ((now - last) >= 500U) {
            last = now;
            GPIO_TogglePin(GPIOD, LED_BLUE_PIN);
            snprintf(g_msg, sizeof(g_msg), "tick=%lu ms | btn_pressed=%u\r\n",
                     (unsigned long)now, Button_IsDismissPressed(&g_io) ? 1U : 0U);
            log_str(g_msg);
        }
        if (Button_IsDismissPressed(&g_io)) {
            Button_ClearDismissFlag(&g_io);
            Buzzer_BeepPattern(&g_io, BUZZER_PATTERN_SINGLE_BEEP);
            log_str("Button press detected -> cleared & beeped\r\n");
        }
    }
}

#elif (TEST_MODE == 2)
static void run_test_mode(void) {
    Sensor_Status_t st = setup_gps();
    snprintf(g_msg, sizeof(g_msg), "[TEST 2] UART2 GPS Init status=%d\r\n", (int)st);
    log_str(g_msg);
    uint32_t last = 0U;
    while (1) {
        uint32_t now = GetTick_ms();
        GPS_ProcessBuffer(&g_gps, now);
        if ((now - last) >= 1000U) {
            last = now;
            snprintf(g_msg, sizeof(g_msg), "parsed=%lu err=%lu valid=%u sats=%u lat=%.6f lon=%.6f\r\n",
                     (unsigned long)g_gps.sentences_parsed,
                     (unsigned long)g_gps.checksum_errors,
                     g_gps.fix.is_valid ? 1U : 0U,
                     (unsigned)g_gps.fix.num_satellites,
                     g_gps.fix.latitude, g_gps.fix.longitude);
            log_str(g_msg);
        }
    }
}

#elif (TEST_MODE == 3)
static void run_test_mode(void) {
    Sensor_Status_t st = setup_oled();
    snprintf(g_msg, sizeof(g_msg), "[TEST 3] I2C3 OLED Init status=%d\r\n", (int)st);
    log_str(g_msg);
    uint32_t last = 0U;
    uint8_t pct = 0U;
    while (1) {
        uint32_t now = GetTick_ms();
        if ((now - last) >= 500U) {
            last = now;
            pct = (uint8_t)((pct + 20U) % 120U);
            if (pct <= 100U) {
                OLED_ShowCalibrationProgress(&g_oled, pct);
            } else {
                OLED_DashboardData_t d = {72U, true, 123U, ACT_WALKING, true};
                OLED_ShowDashboard(&g_oled, &d);
            }
            Sensor_Status_t fst = OLED_Flush_Blocking(&g_oled);
            snprintf(g_msg, sizeof(g_msg), "t=%lu ms | oled_flush=%d\r\n", (unsigned long)now, (int)fst);
            log_str(g_msg);
        }
    }
}

#elif (TEST_MODE == 4)
static void run_test_mode(void) {
    uint8_t who = 0U;
    Sensor_Status_t st = setup_mpu();
    if (g_mpu.bus != NULL) (void)MPU_WhoAmI(&g_mpu, &who);
    snprintf(g_msg, sizeof(g_msg), "[TEST 4] MPU-9250 Init status=%d WHO_AM_I=0x%02X\r\n", (int)st, (unsigned)who);
    log_str(g_msg);
    if (st != SENSOR_OK) return;
    AK8963_Handle_t mag;
    Sensor_Status_t mag_status = AK8963_Init(&mag, &g_mpu);
    snprintf(g_msg, sizeof(g_msg), "[TEST 4] AK8963 init status=%d\r\n", (int)mag_status);
    log_str(g_msg);
    uint32_t last = 0U;
    while (1) {
        uint32_t now = GetTick_ms();
        if ((now - last) >= 200U) {
            last = now;
            if (MPU_ReadRaw_Blocking(&g_mpu) == SENSOR_OK) {
                MPU_ParseRawToSI(&g_mpu, now);
                snprintf(g_msg, sizeof(g_msg), "Acc=(%.2f,%.2f,%.2f)g Gyro=(%.1f,%.1f,%.1f)dps Temp=%.1fC\r\n",
                         g_mpu.data.accel_g.x, g_mpu.data.accel_g.y, g_mpu.data.accel_g.z,
                         g_mpu.data.gyro_dps.x, g_mpu.data.gyro_dps.y, g_mpu.data.gyro_dps.z,
                         g_mpu.data.temp_c);
                log_str(g_msg);
            }
            if (mag_status == SENSOR_OK && AK8963_ReadSample(&mag) == SENSOR_OK) {
                snprintf(g_msg, sizeof(g_msg), "Mag=(%.1f,%.1f,%.1f)uT at %lu ms\r\n",
                         g_mpu.data.mag_uT.x, g_mpu.data.mag_uT.y, g_mpu.data.mag_uT.z,
                         (unsigned long)g_mpu.data.mag_timestamp_ms);
                log_str(g_msg);
            }
        }
    }
}

#elif (TEST_MODE == 5)
static void run_test_mode(void) {
    uint16_t addr = 0U;
    uint8_t id = 0U;
    Sensor_Status_t st = setup_bmp(&addr);
    (void)BMP280_ReadChipID(&g_bmp, &id);
    snprintf(g_msg, sizeof(g_msg), "[TEST 5] BMP280 Init status=%d addr=0x%02X id=0x%02X\r\n",
             (int)st, (unsigned)(addr >> 1), (unsigned)id);
    log_str(g_msg);
    if (st == SENSOR_OK) {
        (void)BMP280_SetReferencePressure(&g_bmp, 10U);
    }
    uint32_t last = 0U;
    while (1) {
        uint32_t now = GetTick_ms();
        if ((now - last) >= 500U) {
            last = now;
            if (BMP280_ReadRaw_Blocking(&g_bmp) == SENSOR_OK) {
                (void)BMP280_CompensateTemp(&g_bmp, g_bmp.raw.adc_t);
                float p = BMP280_CompensatePressure(&g_bmp, g_bmp.raw.adc_p);
                float alt = BMP280_GetRelativeAltitude(&g_bmp, p);
                snprintf(g_msg, sizeof(g_msg), "P=%.1f Pa | T=%.1f C | RelAlt=%.2f m\r\n",
                         p, g_bmp.data.temp_c, alt);
                log_str(g_msg);
            }
        }
    }
}

#elif (TEST_MODE == 6)
static void run_test_mode(void) {
    MAX3010X_Variant_t var = MAX_VARIANT_30102;
    uint8_t part = 0U;
    Sensor_Status_t st = setup_max(&var);
    (void)MAX_ReadPartID(&g_max, &part);
    snprintf(g_msg, sizeof(g_msg), "[TEST 6] MAX3010x Init status=%d var=%d part=0x%02X step=%u\r\n",
             (int)st, (int)var, (unsigned)part, (unsigned)g_max.init_step);
    log_str(g_msg);
    snprintf(g_msg, sizeof(g_msg), "[TEST 6] i2c3 last_err: sr1=0x%04lX waiting=0x%08lX\r\n",
             (unsigned long)g_i2c3.err_sr1, (unsigned long)g_i2c3.err_wait);
    log_str(g_msg);
    uint32_t last = 0U;
    while (1) {
        uint32_t now = GetTick_ms();
        if ((now - last) >= 200U) {
            last = now;
            MAX3010X_Sample_t s = {0};
            /* Latest-sample read: the sensor produces ~25 samples/s, we poll at 5 Hz */
            if (MAX_ReadLatestSample_Blocking(&g_max, &s) == SENSOR_OK) {
                snprintf(g_msg, sizeof(g_msg), "IR=%lu RED=%lu contact=%u qual=%.1f\r\n",
                         (unsigned long)s.ir, (unsigned long)s.red,
                         g_max.finger_detected ? 1U : 0U,
                         MAX_GetSignalQuality(&g_max));
                log_str(g_msg);
            }
        }
    }
}

#else /* TEST_MODE == 0: All sensors & peripherals together */
static void run_test_mode(void) {
    uint16_t bmp_addr = 0U;
    MAX3010X_Variant_t max_var = MAX_VARIANT_30102;

    Sensor_Status_t st_oled = setup_oled();
    Sensor_Status_t st_mpu  = setup_mpu();
    Sensor_Status_t st_bmp  = setup_bmp(&bmp_addr);
    Sensor_Status_t st_max  = setup_max(&max_var);
    Sensor_Status_t st_gps  = setup_gps();

    uint8_t mpu_id = 0U, bmp_id = 0U, max_id = 0U;
    if (g_mpu.bus != NULL) (void)MPU_WhoAmI(&g_mpu, &mpu_id);
    (void)BMP280_ReadChipID(&g_bmp, &bmp_id);
    (void)MAX_ReadPartID(&g_max, &max_id);

    snprintf(g_msg, sizeof(g_msg),
             "[ALL INIT] OLED=%d MPU=%d(0x%02X) BMP=%d(0x%02X@0x%02X) MAX=%d(0x%02X,v%d,s%u) GPS=%d\r\n",
             (int)st_oled, (int)st_mpu, (unsigned)mpu_id,
             (int)st_bmp, (unsigned)bmp_id, (unsigned)(bmp_addr >> 1),
             (int)st_max, (unsigned)max_id, (int)max_var, (unsigned)g_max.init_step, (int)st_gps);
    log_str(g_msg);
    snprintf(g_msg, sizeof(g_msg), "[ALL INIT] i2c2 err: sr1=0x%04lX wait=0x%08lX | i2c3 err: sr1=0x%04lX wait=0x%08lX\r\n",
             (unsigned long)g_i2c2.err_sr1, (unsigned long)g_i2c2.err_wait,
             (unsigned long)g_i2c3.err_sr1, (unsigned long)g_i2c3.err_wait);
    log_str(g_msg);

    if (st_mpu == SENSOR_OK && st_bmp == SENSOR_OK && st_max == SENSOR_OK) {
        GPIO_WritePin(GPIOD, LED_GREEN_PIN, GPIO_PIN_SET);
        Buzzer_BeepPattern(&g_io, BUZZER_PATTERN_SINGLE_BEEP);
    } else {
        GPIO_WritePin(GPIOD, LED_RED_PIN, GPIO_PIN_SET);
    }

    if (st_oled == SENSOR_OK) {
        OLED_ShowBootScreen(&g_oled);
        (void)OLED_Flush_Blocking(&g_oled);
    }

    uint32_t last_print = 0U;
    while (1) {
        uint32_t now = GetTick_ms();
        GPS_ProcessBuffer(&g_gps, now);

        if (Button_IsDismissPressed(&g_io)) {
            Button_ClearDismissFlag(&g_io);
            Buzzer_BeepPattern(&g_io, BUZZER_PATTERN_OFF);
        }

        if ((now - last_print) >= 500U) {
            last_print = now;

            if (st_mpu == SENSOR_OK && MPU_ReadRaw_Blocking(&g_mpu) == SENSOR_OK) {
                MPU_ParseRawToSI(&g_mpu, now);
            }
            if (st_bmp == SENSOR_OK) (void)BMP280_ReadSample(&g_bmp);
            MAX3010X_Sample_t ppg = {0};
            bool got_ppg = (st_max == SENSOR_OK) && (MAX_ReadLatestSample_Blocking(&g_max, &ppg) == SENSOR_OK);

            snprintf(g_msg, sizeof(g_msg),
                     "t=%lums | Acc=(%.2f,%.2f,%.2f)g Gyro=(%.1f,%.1f,%.1f)dps | P=%.1fPa T=%.1fC | IR=%lu (c=%u) | GPS=%s (%u)\r\n",
                     (unsigned long)now,
                     g_mpu.data.accel_g.x, g_mpu.data.accel_g.y, g_mpu.data.accel_g.z,
                     g_mpu.data.gyro_dps.x, g_mpu.data.gyro_dps.y, g_mpu.data.gyro_dps.z,
                     g_bmp.data.pressure_pa, g_bmp.data.temp_c,
                     got_ppg ? (unsigned long)ppg.ir : 0UL,
                     g_max.finger_detected ? 1U : 0U,
                     g_gps.fix.is_valid ? "FIX" : "NOFIX",
                     (unsigned)g_gps.fix.num_satellites);
            log_str(g_msg);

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
#endif

int main(void) {
    /* Enable the FPU (CP10/CP11 full access) BEFORE any float code runs. Without this, a hard-float build
     * hard-faults on the first float instruction unless the startup/SystemInit already did it. Harmless if it did. */
    SCB->CPACR |= (0xFU << 20);
    __DSB();
    __ISB();

    (void)SystemClock_168MHz_Init();
    SysTick_1ms_Init();
    init_board_gpio_and_console();
    run_test_mode();
    while (1) {}
}
