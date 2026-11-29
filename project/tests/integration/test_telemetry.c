#include "app/telemetry.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* Legacy transport references in telemetry.c. The formatter needs no transport. */
Drv_Status_t UART_Send_Blocking(UART_Port_t *u, const uint8_t *data, uint16_t len) {
    (void)u; (void)data; (void)len;
    return DRV_ERR;
}
Drv_Status_t UART_SendString_Blocking(UART_Port_t *u, const char *text) {
    (void)u; (void)text;
    return DRV_ERR;
}
Drv_Status_t UART_Send_DMA_Start(UART_Port_t *u, DMA_Stream_TypeDef *stream,
                                  uint32_t channel, const uint8_t *data, uint16_t len) {
    (void)u; (void)stream; (void)channel; (void)data; (void)len;
    return DRV_ERR;
}
void UART_DMA_TxComplete(UART_Port_t *u) { (void)u; }

static unsigned columns(const char *line) {
    unsigned n = 1U;
    while (*line != '\0') if (*line++ == ',') ++n;
    return n;
}

int main(void) {
    SystemState_t state = {
        .timestamp_ms = 123U,
        .motion = {.steps_valid = true, .step_count = 18U, .cadence_spm = 93.0f},
        .gps = {.latitude = -20.05, .longitude = 70.3, .fix_valid = true, .satellites_in_view = 7U},
        .classification = {.activity = ACT_WALKING, .direction = DIR_BACKWARD,
                           .fall_state = FALL_STATE_ALERT_ACTIVE},
        .heart_rate = {.bpm = 72U, .valid = true},
        .imu_status = SENSOR_ERR_BUS,
        .sensor_health = {SENSOR_HEALTH_FAULT, SENSOR_HEALTH_WAITING, SENSOR_HEALTH_READY,
                          SENSOR_HEALTH_READY, SENSOR_HEALTH_READY, SENSOR_HEALTH_UNKNOWN}
    };
    char row[TELEMETRY_TX_BUF_SIZE];
    const int n = Telemetry_FormatCsv(row, sizeof(row), &state);
    assert(n > 0 && n == (int)strlen(row));
    assert(columns(row) == columns(Telemetry_CsvHeader()));
    assert(strstr(row, "123,2,2,3,18,93.0,") == row);
    assert(strstr(row, ",72,-20.050000,70.300000,52,1,") != NULL);
    assert(strstr(Telemetry_CsvHeader(), "imu_health,mag_health,baro_health,ppg_health,gps_health,oled_health,satellites_in_view\r\n"));
    assert(strcmp(row + n - (sizeof(",3,1,2,2,2,0,7\r\n") - 1U), ",3,1,2,2,2,0,7\r\n") == 0);
    assert(Telemetry_FormatCsv(row, 4U, &state) > 4);
    assert(Telemetry_FormatCsv(NULL, 0U, &state) < 0);
    puts("Full-system CSV format passed.");
}
