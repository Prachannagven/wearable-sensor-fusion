#include "app_config.h"
#include "app/scheduler.h"
#include "board_config.h"
#include "periph-drivers/gpio.h"

volatile Drv_Status_t g_clock_status;

#if APP_MODE == APP_MODE_BLINKY

void SysTick_Handler(void) { SysTick_1ms_Handler(); }

int main(void) {
    g_clock_status = SystemClock_168MHz_Init();
    SysTick_1ms_Init();
    const GPIO_PinCfg_t led = {GPIOD, BOARD_LED_GREEN, GPIO_MODE_OUTPUT,
        GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    (void)GPIO_InitPin(&led);
    ScheduledTask_t blink;
    Scheduler_Init(&blink, GetTick_ms(), 500U);
    for (;;) {
        if (Scheduler_Due(&blink, GetTick_ms())) GPIO_TogglePin(GPIOD, BOARD_LED_GREEN);
        __WFI();
    }
}

#else

#include "app/alert_io.h"
#include "app/display_manager.h"
#include "app/sensor_manager.h"
#include "app/telemetry.h"
#include "thresholds.h"
#include <stdio.h>
#include <string.h>

static SensorManager_t sensors;
static StateManager_t state;
static AlertIO_Handle_t alert;
static UART_Port_t console;
static bool console_ready;
volatile uint32_t g_reset_flags; /* RCC reset flags captured at boot for Keil Watch. */

void SysTick_Handler(void) {
    SysTick_1ms_Handler();
    AlertIO_Tick_1ms(&alert);
}
void USART2_IRQHandler(void) { UART_ServiceIRQ(&sensors.gps_uart); }
void USART3_IRQHandler(void) { UART_ServiceIRQ(&console); }
void EXTI0_IRQHandler(void) {
    if ((EXTI->PR & BOARD_BUTTON) != 0U) {
        EXTI->PR = BOARD_BUTTON;
        Button_EXTI_Callback(&alert, GetTick_ms());
    }
}

static void board_io_init(void) {
    GPIO_PinCfg_t pin = {GPIOD, BOARD_LED_GREEN, GPIO_MODE_OUTPUT,
        GPIO_OTYPE_PP, GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    (void)GPIO_InitPin(&pin);
    pin.pin = BOARD_LED_RED;
    (void)GPIO_InitPin(&pin);
    pin.port = GPIOE;
    pin.pin = BOARD_BUZZER;
    (void)GPIO_InitPin(&pin);
    pin = (GPIO_PinCfg_t){GPIOA, BOARD_BUTTON, GPIO_MODE_INPUT, GPIO_OTYPE_PP,
                         GPIO_SPEED_LOW, GPIO_NOPULL, 0U, GPIO_EXTI_RISING};
    (void)GPIO_InitPin(&pin);
    AlertIO_Init(&alert, GPIOE, BOARD_BUZZER, GPIOA, BOARD_BUTTON);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

static void console_write(const char *buffer, int length, size_t capacity) {
    if (!console_ready || length <= 0 || (size_t)length >= capacity ||
        UART_QueueTx(&console, (const uint8_t *)buffer, (uint16_t)length) != DRV_OK)
        ++state.state.telemetry_drops;
}

#if APP_MODE == APP_MODE_SENSOR_TEST
static void report_sensors(void) {
    char line[320];
    const int n = snprintf(line, sizeof(line),
        "clock=%d MPU=%02X/%d AK=%02X/%d BMP=%02X/%d MAX=%02X/%d OLED=%d GPS=%d NMEA=%lu bad=%lu imu=%lu bmp=%lu ppg=%lu "
        "ppg_status=%d ppg_lost=%lu ir=%lu red=%lu contact=%u\r\n",
        (int)g_clock_status, (unsigned)g_sensor_debug.mpu_id, (int)g_sensor_debug.mpu,
        (unsigned)g_sensor_debug.mag_id, (int)g_sensor_debug.mag,
        (unsigned)g_sensor_debug.bmp_id, (int)g_sensor_debug.bmp,
        (unsigned)g_sensor_debug.max_id, (int)g_sensor_debug.max,
        (int)g_sensor_debug.oled, (int)state.state.gps_status,
        (unsigned long)g_sensor_debug.gps_sentences, (unsigned long)g_sensor_debug.gps_checksum_errors,
        (unsigned long)g_sensor_debug.imu_samples, (unsigned long)g_sensor_debug.baro_samples,
        (unsigned long)g_sensor_debug.ppg_samples, (int)state.state.ppg_status,
        (unsigned long)sensors.max.fifo_overflows, (unsigned long)g_sensor_debug.ppg_ir,
        (unsigned long)g_sensor_debug.ppg_red, (unsigned)sensors.max.finger_detected);
    console_write(line, n, sizeof(line));
}
#else
static bool take_acknowledgment(void) {
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    bool acknowledge = Button_IsDismissPressed(&alert);
    Button_ClearDismissFlag(&alert);
    __set_PRIMASK(irq);
    uint8_t byte;
    for (unsigned i = 0; i < 16U && UART_ReadByte(&console, &byte); ++i)
        if (byte == 'd' || byte == 'D') acknowledge = true;
    return acknowledge;
}

static void update_alarm(void) {
    static bool was_active;
    const bool active = state.fall.current_state == FALL_STATE_ALERT_ACTIVE;
    if (active != was_active) {
        const uint32_t irq = __get_PRIMASK();
        __disable_irq();
        Buzzer_BeepPattern(&alert, active ? BUZZER_PATTERN_FALL_ALARM : BUZZER_PATTERN_OFF);
        __set_PRIMASK(irq);
        GPIO_WritePin(GPIOD, BOARD_LED_RED, active ? GPIO_PIN_SET : GPIO_PIN_RESET);
        was_active = active;
    }
}
#endif

int main(void) {
    g_reset_flags = RCC->CSR & (0x7FU << RCC_CSR_BORRSTF_Pos);
    RCC->CSR |= RCC_CSR_RMVF;
    g_clock_status = SystemClock_168MHz_Init();
    board_io_init();
    SysTick_1ms_Init();
    const UART_PortCfg_t config = {BOARD_CONSOLE_UART, 115200U, 0U, 10U};
    console_ready = UART_Port_Init(&console, &config) == DRV_OK;
    if (console_ready) {
        UART_EnableRxIRQ(&console);
        NVIC_EnableIRQ(USART3_IRQn);
    }
    StateManager_Init(&state);
    SensorManager_Init(&sensors);
    GPIO_WritePin(GPIOD, BOARD_LED_GREEN,
                  sensors.imu_ready ? GPIO_PIN_SET : GPIO_PIN_RESET);

    const uint32_t start = GetTick_ms();
    ScheduledTask_t imu, baro, ppg, telemetry;
    Scheduler_Init(&imu, start, APP_IMU_POLL_MS);
    Scheduler_Init(&baro, start, APP_BARO_PERIOD_MS);
    Scheduler_Init(&ppg, start, APP_PPG_PERIOD_MS);
#if APP_MODE == APP_MODE_SENSOR_TEST
    Scheduler_Init(&telemetry, start, 1000U);
    report_sensors();
    if (sensors.oled_ready) {
        OLED_ShowBootScreen(&sensors.oled);
        (void)OLED_BeginFlush(&sensors.oled);
    }
#else
    ScheduledTask_t features, activity, display;
    Scheduler_Init(&features, start, APP_FEATURE_PERIOD_MS);
    Scheduler_Init(&activity, start, APP_CLASS_PERIOD_MS);
    Scheduler_Init(&display, start, APP_DISPLAY_PERIOD_MS);
    Scheduler_Init(&telemetry, start, APP_TELEMETRY_PERIOD_MS);
    const char *header = Telemetry_CsvHeader();
    const size_t header_len = strlen(header);
    console_write(header, (int)header_len, header_len + 1U);
#endif

    for (;;) {
        if (Scheduler_Due(&imu, GetTick_ms())) (void)SensorManager_Imu(&sensors, &state);
        if (Scheduler_Due(&ppg, GetTick_ms())) SensorManager_Ppg(&sensors, &state);
        if (Scheduler_Due(&baro, GetTick_ms())) SensorManager_Baro(&sensors, &state);
        const uint32_t now = GetTick_ms();
        SensorManager_Gps(&sensors, &state, now);
#if APP_MODE == APP_MODE_SENSOR_TEST
        if (Scheduler_Due(&telemetry, now)) report_sensors();
#else
        const bool ack = take_acknowledgment();
        if (ack || now - state.state.orientation.timestamp_ms > IMU_STALE_MS) {
            if (ack || state.fall.current_state != FALL_STATE_MONITORING)
                StateManager_FallIdle(&state, now, ack);
        }
        update_alarm();
        if (Scheduler_Due(&features, now)) StateManager_Features(&state, now);
        if (Scheduler_Due(&activity, now)) StateManager_Classify(&state, now);
        if (Scheduler_Due(&telemetry, now)) {
            char line[TELEMETRY_TX_BUF_SIZE];
            state.state.missed_releases = imu.missed + baro.missed + ppg.missed +
                                          features.missed + activity.missed + telemetry.missed + display.missed;
            state.state.uart_rx_errors = console.rx_errors + console.rx_dropped +
                                          sensors.gps_uart.rx_errors + sensors.gps_uart.rx_dropped;
            SystemState_t snapshot = StateManager_Snapshot(&state, now);
            SensorManager_SetHealth(&sensors, &snapshot);
            const int length = Telemetry_FormatCsv(line, sizeof(line), &snapshot);
            console_write(line, length, sizeof(line));
        }
        if (sensors.oled_ready && Scheduler_Due(&display, now)) {
            const SystemState_t snapshot = StateManager_Snapshot(&state, now);
            const Sensor_Status_t status = DisplayManager_Render(&sensors.oled, &snapshot);
            if (status != SENSOR_OK && status != SENSOR_BUSY) sensors.oled_status = status;
        }
#endif
        if (sensors.oled_ready && OLED_IsBusy(&sensors.oled)) {
            const Sensor_Status_t status = DisplayManager_Service(&sensors.oled);
            if (!OLED_IsBusy(&sensors.oled)) sensors.oled_status = status;
        }
        __WFI();
    }
}
#endif
