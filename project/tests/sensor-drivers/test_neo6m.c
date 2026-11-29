#include "sensor-drivers/neo6m.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *rx;

void UART_EnableRxIRQ(UART_Port_t *u) { (void)u; }
bool UART_ReadByte(UART_Port_t *u, uint8_t *value) {
    (void)u;
    if (*rx == '\0') return false;
    *value = (uint8_t)*rx++;
    return true;
}
Drv_Status_t UART_StartCircularDMA_RX(UART_Port_t *u, DMA_Stream_TypeDef *stream,
                                      uint32_t channel, uint8_t *buffer, uint16_t size) {
    (void)u; (void)stream; (void)channel; (void)buffer; (void)size;
    return DRV_ERR;
}
uint16_t UART_GetCircularDMA_WritePos(const UART_Port_t *u, const DMA_Stream_TypeDef *stream) {
    (void)u; (void)stream;
    return 0U;
}
void UART_IRQ_IdleHandler(UART_Port_t *u) { (void)u; }
void UART_RecoverErrors(UART_Port_t *u) { (void)u; }
Drv_Status_t UART_Send_Blocking(UART_Port_t *u, const uint8_t *bytes, uint16_t size) {
    (void)u; (void)bytes; (void)size;
    return DRV_ERR;
}
void Delay_ms(uint32_t ms) { (void)ms; }

static void feed(GPS_Handle_t *gps, const char *body, uint32_t now) {
    static char line[96];
    uint8_t checksum = 0U;
    for (const char *p = body; *p != '\0'; ++p) checksum ^= (uint8_t)*p;
    assert(snprintf(line, sizeof(line), "$%s*%02X\r\n", body, (unsigned)checksum) < (int)sizeof(line));
    rx = line;
    while (*rx != '\0') GPS_ProcessBuffer(gps, now);
}

int main(void) {
    UART_Port_t uart = {0};
    GPS_Handle_t gps;
    GPS_Data_t data;
    assert(GPS_Init(&gps, &uart, NULL, 0U) == SENSOR_OK);
    assert(GPS_ValidateChecksum("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A"));
    assert(!GPS_ValidateChecksum("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6Z"));
    feed(&gps, "GNRMC,123519,A,4807.038,S,01131.000,W,022.4,084.4,230394", 1000U);
    GPS_GetLatestData(&gps, &data);
    assert(data.fix_valid && data.speed_valid && gps.sentences_parsed == 1U);
    assert(fabs(data.latitude + 48.1173) < 1e-6 && fabs(data.longitude + 11.51666667) < 1e-6);
    assert(fabsf(data.speed_kmh - 41.4848f) < 0.01f);
    assert(GPS_IsFixStale(&gps, 4100U, 3000U));
    feed(&gps, "GPGGA,123520,4807.038,S,01131.000,W,1,08,0.9,545.4,M,46.9,M,,", 2000U);
    GPS_GetLatestData(&gps, &data);
    assert(data.fix_valid && data.timestamp_ms == 2000U && data.speed_timestamp_ms == 1000U);
    feed(&gps, "GPRMC,123521,A,4861.000,S,01131.000,W,022.4,084.4,230394", 3000U);
    GPS_GetLatestData(&gps, &data);
    assert(!data.fix_valid && !data.speed_valid);
    feed(&gps, "GPRMC,123522,V,,,,,,,230394", 4000U);
    assert(!GPS_HasValidFix(&gps));
    feed(&gps, "GPGSV,1,1,02,01,30,120,20,03,20,180,19", 4100U);
    GPS_GetLatestData(&gps, &data);
    assert(!data.fix_valid && data.satellites_in_view == 2U && data.satellites_timestamp_ms == 4100U);
    feed(&gps, "GPGSV,1,1,00", 5100U);
    GPS_GetLatestData(&gps, &data);
    assert(data.satellites_in_view == 0U && data.satellites_timestamp_ms == 5100U);
}
