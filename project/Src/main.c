#include "app_config.h"
#include "board_config.h"
#include "app/scheduler.h"
#include "periph-drivers/gpio.h"
#include "periph-drivers/rcc.h"
#include "periph-drivers/timer.h"
#if APP_MODE != APP_MODE_BLINKY
#include "app/sensor_manager.h"
#include "app/telemetry.h"
#include "thresholds.h"
#endif
#if APP_MODE == APP_MODE_FULL_SYSTEM
#include "app/state_manager.h"
#endif

volatile uint8_t debug_clock_status;
volatile uint32_t debug_core_hz, debug_scheduler_missed;

#if APP_MODE != APP_MODE_BLINKY
volatile uint8_t debug_mpu_id, debug_bmp_id, debug_max30100_id;
volatile uint8_t debug_i2c_status, debug_spi_status, debug_uart_status;
volatile uint8_t debug_mpu_status, debug_bmp_status, debug_max30100_status, debug_oled_status;
volatile uint32_t debug_i2c_error_count, debug_spi_error_count, debug_gps_sentences;
volatile uint32_t debug_uart_dropped, debug_gps_dropped;
static SensorManager sensors;

static bool transmit(void *context, const char *data, size_t n)
{
    return uart_write(context, data, n);
}

static const Telemetry link = {&sensors.telemetry, transmit};

static void sync_bus_debug(void)
{
    debug_i2c_error_count = sensors.i2c.errors;
    debug_spi_error_count = sensors.spi.errors;
    debug_gps_sentences = sensors.gps.good_sentences;
    debug_uart_dropped = sensors.telemetry.tx_lost;
    debug_gps_dropped = sensors.gps_uart.rx_lost;
}

static void probe_ids(void)
{
    uint8_t mpu = 0u, bmp = 0u, max = 0u;
    debug_mpu_status = sensors.i2c_init_status == BUS_INVALID ? BUS_INVALID : mpu6050_id(&sensors.imu, &mpu);
    debug_bmp_status = sensors.spi_init_status == BUS_OK ? bmp280_id(&sensors.baro, &bmp) : sensors.spi_init_status;
    debug_max30100_status = sensors.i2c_init_status == BUS_INVALID ? BUS_INVALID : max30100_id(&sensors.ppg, &max);
    debug_mpu_id = mpu;
    debug_bmp_id = bmp;
    debug_max30100_id = max;
}

static bool oled_present;
static void oled_probe(void)
{
    if (!oled_present && sensors.i2c_init_status != BUS_INVALID) {
        debug_oled_status = ssd1306_init(&sensors.oled);
        oled_present = debug_oled_status == BUS_OK;
    }
}

static void oled_chunk(uint32_t now)
{
    static uint32_t last_ms;
    if (oled_present && sensors.oled.refreshing && now != last_ms) {
        last_ms = now;
        debug_oled_status = ssd1306_service(&sensors.oled);
        oled_present = debug_oled_status == BUS_OK;
    }
}
#endif

#if APP_MODE == APP_MODE_SENSOR_TEST
volatile uint16_t debug_ppg_ir, debug_ppg_red;
volatile uint32_t debug_ppg_sample_ms;
volatile uint8_t debug_ppg_raw_status, debug_ppg_raw_valid;
static bool test_ppg_present;

static void sensor_test_ppg(uint32_t now)
{
    if (!test_ppg_present) {
        debug_ppg_raw_valid = 0u;
        return;
    }
    uint8_t pending;
    BusStatus result = max30100_pending(&sensors.ppg, &pending);
    PpgSample sample;
    for (uint8_t i = 0; result == BUS_OK && i < pending && i < 4u; ++i) {
        result = max30100_sample(&sensors.ppg, now - (pending - i - 1u) * APP_PPG_MS, &sample);
        if (result == BUS_OK) {
            debug_ppg_ir = sample.ir;
            debug_ppg_red = sample.red;
            debug_ppg_sample_ms = sample.time.ms;
            debug_ppg_raw_valid = 1u;
        }
    }
    debug_ppg_raw_status = result;
    if (result != BUS_OK || now - debug_ppg_sample_ms >= PPG_STALE_MS) debug_ppg_raw_valid = 0u;
    if (result != BUS_OK && result != BUS_OVERRUN) test_ppg_present = false;
}

static const char probe_header[] =
    "timestamp_ms,mpu_id,mpu_status,bmp_id,bmp_status,max_id,max_status,"
    "oled_status,gps_sentences,i2c_init,spi_init,uart_status,clock_status\r\n";

static void sensor_test(uint32_t now)
{
    probe_ids();
    if (debug_max30100_status != BUS_OK) test_ppg_present = false;
    else if (!test_ppg_present) {
        debug_ppg_raw_status = max30100_init(&sensors.ppg, APP_PPG_RED_CURRENT, APP_PPG_IR_CURRENT);
        test_ppg_present = debug_ppg_raw_status == BUS_OK;
    }
    oled_probe();
    if (oled_present && !sensors.oled.refreshing) {
        ssd1306_clear(&sensors.oled);
        ssd1306_text(&sensors.oled, 0, 0, "F103 SENSOR TEST");
        ssd1306_text(&sensors.oled, 1, 0, "MPU ID");
        ssd1306_uint(&sensors.oled, 1, 7, debug_mpu_id);
        ssd1306_text(&sensors.oled, 2, 0, "BMP ID");
        ssd1306_uint(&sensors.oled, 2, 7, debug_bmp_id);
        ssd1306_text(&sensors.oled, 3, 0, "MAX ID");
        ssd1306_uint(&sensors.oled, 3, 7, debug_max30100_id);
        ssd1306_refresh(&sensors.oled);
    }
    const unsigned values[] = {
        debug_mpu_id, debug_mpu_status, debug_bmp_id, debug_bmp_status,
        debug_max30100_id, debug_max30100_status, debug_oled_status, sensors.gps.good_sentences,
        debug_i2c_status, debug_spi_status, debug_uart_status, debug_clock_status
    };
    (void)telemetry_probe(link, now, values, sizeof values / sizeof values[0]);
}
#endif

#if APP_MODE == APP_MODE_FULL_SYSTEM
volatile uint32_t debug_step_count, debug_sensor_status, debug_ppg_lost;
volatile uint8_t debug_movement_state, debug_emergency_state;
static StateManager state;
static bool imu_present, baro_present, ppg_present;

static void configure_sensors(void)
{
    if (!imu_present) {
        debug_mpu_status = mpu6050_init(&sensors.imu, APP_ACCEL_RANGE, APP_GYRO_RANGE, APP_MPU_DLPF, 9u);
        imu_present = debug_mpu_status == BUS_OK;
    }
    if (!baro_present) {
        debug_bmp_status = bmp280_init(&sensors.baro, 1u, 3u, 2u);
        baro_present = debug_bmp_status == BUS_OK;
    }
    if (!ppg_present) {
        debug_max30100_status = max30100_init(&sensors.ppg, APP_PPG_RED_CURRENT, APP_PPG_IR_CURRENT);
        ppg_present = debug_max30100_status == BUS_OK;
    }
    oled_probe();
}

static void acquire_imu(uint32_t now)
{
    ImuSample sample;
    BusStatus result = mpu6050_sample(&sensors.imu, now, &sample);
    debug_mpu_status = result;
    if (result == BUS_OK) state_imu(&state, &sample);
    else if (result != BUS_NOT_READY) imu_present = false;
}

static void acquire_baro(uint32_t now)
{
    BaroSample sample;
    BusStatus result = bmp280_sample(&sensors.baro, now, &sample);
    debug_bmp_status = result;
    if (result == BUS_OK) state_baro(&state, &sample);
    else if (result != BUS_NOT_READY) baro_present = false;
}

static void acquire_ppg(uint32_t now)
{
    uint8_t pending;
    BusStatus result = max30100_pending(&sensors.ppg, &pending);
    if (result == BUS_OVERRUN) state.heart = (HeartRate){0};
    for (uint8_t i = 0; result == BUS_OK && i < pending && i < 4u; ++i) {
        PpgSample sample;
        result = max30100_sample(&sensors.ppg, now - (pending - i - 1u) * APP_PPG_MS, &sample);
        if (result == BUS_OK) state_ppg(&state, &sample);
    }
    if (result != BUS_OK && result != BUS_OVERRUN) ppg_present = false;
    debug_max30100_status = result;
    debug_ppg_lost = sensors.ppg.lost;
}

static void render(const SystemState *s)
{
    static const char *const movement[] = {
        "UNKNOWN", "STILL", "WALKING", "RUNNING", "STAIRS UP", "STAIRS DOWN"
    };
    static const char *const emergency[] = {"NORMAL", "POSSIBLE FALL", "FALL CONFIRMED"};
    ssd1306_clear(&sensors.oled);
    ssd1306_text(&sensors.oled, 0, 0, "BPM");
    if (s->heart_valid) ssd1306_uint(&sensors.oled, 0, 4, (uint32_t)(s->bpm + 0.5f));
    else ssd1306_text(&sensors.oled, 0, 4, "--");
    ssd1306_text(&sensors.oled, 1, 0, "STEPS");
    ssd1306_uint(&sensors.oled, 1, 6, s->steps);
    ssd1306_text(&sensors.oled, 2, 0, movement[s->movement]);
    ssd1306_text(&sensors.oled, 3, 0, emergency[s->emergency]);
    ssd1306_refresh(&sensors.oled);
}
#endif

int main(void)
{
    ClockRates rates;
    debug_clock_status = rcc_init(&rates) ? 0u : 1u;
    debug_core_hz = rates.core;
    rcc_enable(RCC_APB1ENR_TIM2EN, BOARD_LED_CLOCK);
    if (!timer_init(rates.tim_apb1)) {
        debug_clock_status = 2u;
        for (;;) __WFI();
    }

    const GpioPin led = {BOARD_LED_PORT, BOARD_LED_PIN};
    gpio_write(led, !BOARD_LED_ACTIVE_HIGH);
    gpio_config(led, GPIO_OUTPUT, GPIO_2MHZ, false);
    uint32_t now = timer_ms();
    PeriodicTask blink;
    scheduler_start(&blink, now + APP_LED_MS, APP_LED_MS);

#if APP_MODE != APP_MODE_BLINKY
    sensor_manager_init(&sensors, &rates);
    debug_i2c_status = sensors.i2c_init_status;
    debug_spi_status = sensors.spi_init_status;
    debug_uart_status = sensors.uart_status;
    PeriodicTask probe;
    scheduler_start(&probe, now + APP_STARTUP_MS, APP_PROBE_MS);
#endif
#if APP_MODE == APP_MODE_SENSOR_TEST
    PeriodicTask raw_ppg;
    scheduler_start(&raw_ppg, now + APP_STARTUP_MS, APP_PPG_MS);
    (void)uart_write(&sensors.telemetry, probe_header, sizeof probe_header - 1u);
#elif APP_MODE == APP_MODE_FULL_SYSTEM
    PeriodicTask imu, ppg, baro, classify, display, telemetry;
    scheduler_start(&imu, now, APP_IMU_MS);
    scheduler_start(&ppg, now + APP_PPG_MS / 2u, APP_PPG_MS);
    scheduler_start(&baro, now + 3u, APP_BARO_MS);
    scheduler_start(&classify, now, APP_CLASSIFY_MS);
    scheduler_start(&display, now, APP_DISPLAY_MS);
    scheduler_start(&telemetry, now + APP_TELEMETRY_MS, APP_TELEMETRY_MS);
    (void)telemetry_header(link);
#endif

    for (;;) {
        now = timer_ms();
        if (scheduler_due(&blink, now)) gpio_toggle(led);
        debug_scheduler_missed = blink.missed;
#if APP_MODE != APP_MODE_BLINKY
        sensor_gps_service(&sensors, now);
        debug_scheduler_missed += probe.missed;
#endif
#if APP_MODE == APP_MODE_SENSOR_TEST
        if (scheduler_due(&probe, now)) sensor_test(now);
        if (scheduler_due(&raw_ppg, now)) sensor_test_ppg(timer_ms());
        debug_scheduler_missed += raw_ppg.missed;
#elif APP_MODE == APP_MODE_FULL_SYSTEM
        if (scheduler_due(&imu, now) && imu_present) acquire_imu(now);
        if (scheduler_due(&ppg, now) && ppg_present) acquire_ppg(timer_ms());
        if (scheduler_due(&baro, now) && baro_present) acquire_baro(timer_ms());
        if (scheduler_due(&probe, now)) {
            probe_ids();
            if (debug_mpu_status != BUS_OK) imu_present = false;
            if (debug_bmp_status != BUS_OK) baro_present = false;
            if (debug_max30100_status != BUS_OK) ppg_present = false;
            if (sensors.i2c_init_status != BUS_INVALID && sensors.spi_init_status == BUS_OK) configure_sensors();
        }
        uint8_t command;
        for (unsigned i = 0; i < 16u && uart_read(&sensors.telemetry, &command); ++i) {
            if (command == 'A') fall_acknowledge(&state.fall);
        }
        state_update(&state, &sensors.gps.fix, oled_present, timer_ms(), scheduler_due(&classify, now));
        if (scheduler_due(&display, now) && oled_present && !sensors.oled.refreshing) render(&state.state);

        debug_step_count = state.state.steps;
        debug_movement_state = state.state.movement;
        debug_emergency_state = state.state.emergency;
        debug_sensor_status = state.state.sensor_status;
        debug_scheduler_missed += imu.missed + ppg.missed + baro.missed + classify.missed +
                                  display.missed + telemetry.missed;
        state.state.i2c_errors = sensors.i2c.errors;
        state.state.spi_errors = sensors.spi.errors;
        state.state.uart_dropped = sensors.telemetry.tx_lost;
        state.state.gps_dropped = sensors.gps_uart.rx_lost;
        state.state.ppg_dropped = sensors.ppg.lost;
        state.state.missed_periods = debug_scheduler_missed;
        if (scheduler_due(&telemetry, now)) (void)telemetry_state(link, &state.state);
#endif
#if APP_MODE != APP_MODE_BLINKY
        oled_chunk(timer_ms());
        sync_bus_debug();
#endif
        __WFI();
    }
}
