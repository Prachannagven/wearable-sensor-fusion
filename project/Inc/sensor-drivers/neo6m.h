#ifndef NEO6M_H
#define NEO6M_H

#ifdef __cplusplus
extern "C" {
#endif

#include "app_types.h"
#include "periph-drivers/uart.h"

#define GPS_DMA_RX_BUF_SIZE  512U
#define GPS_NMEA_MAX_LEN     128U

typedef struct {
    uint8_t  hours;
    uint8_t  minutes;
    uint8_t  seconds;
    uint16_t ms;
    uint8_t  day;
    uint8_t  month;
    uint16_t year;
} GPS_Time_t;

typedef struct {
    double     latitude;
    double     longitude;
    float      altitude_m;
    float      speed_kmh;
    float      course_deg;
    uint8_t    fix_quality;
    uint8_t    num_satellites;
    float      hdop;
    GPS_Time_t utc;
    bool       is_valid;
    uint32_t   last_fix_tick;
} GPS_Fix_t;

typedef struct {
    UART_Port_t      *uart;
    DMA_Stream_TypeDef *dma_rx_stream;
    uint8_t           dma_rx_buf[GPS_DMA_RX_BUF_SIZE];
    volatile uint16_t dma_read_pos;
    char              nmea_line[GPS_NMEA_MAX_LEN];
    uint8_t           nmea_idx;
    GPS_Fix_t         fix;
    uint32_t          speed_timestamp_ms;
    uint32_t          satellites_timestamp_ms;
    uint8_t           satellites_in_view;
    bool              position_valid;
    bool              speed_valid;
    uint32_t          sentences_parsed;
    uint32_t          checksum_errors;
    uint32_t rx_loss_seen, last_sentence_ms;
} GPS_Handle_t;

Sensor_Status_t GPS_Init(GPS_Handle_t *gps, UART_Port_t *uart, DMA_Stream_TypeDef *dma_rx_stream, uint32_t dma_channel);
void            GPS_UART_IdleCallback(GPS_Handle_t *gps);
void            GPS_UART_ErrorCallback(GPS_Handle_t *gps);

void            GPS_ProcessBuffer(GPS_Handle_t *gps, uint32_t now_ms);
bool            GPS_ValidateChecksum(const char *sentence);
bool            GPS_ParseGGA(GPS_Handle_t *gps, const char *sentence, uint32_t now_ms);
bool            GPS_ParseRMC(GPS_Handle_t *gps, const char *sentence, uint32_t now_ms);

void            GPS_GetLatestFix(const GPS_Handle_t *gps, GPS_Fix_t *out_fix);
/* Shared snapshot. The caller checks age separately for position and speed. */
void            GPS_GetLatestData(const GPS_Handle_t *gps, GPS_Data_t *out);
bool            GPS_HasValidFix(const GPS_Handle_t *gps);
bool            GPS_IsFixStale(const GPS_Handle_t *gps, uint32_t now_ms, uint32_t max_age_ms);
float           GPS_GetDistanceMeters(double lat1, double lon1, double lat2, double lon2);

Sensor_Status_t GPS_SetBaudRate(GPS_Handle_t *gps, uint32_t baudrate);
Sensor_Status_t GPS_SetUpdateRate(GPS_Handle_t *gps, uint16_t period_ms);
Sensor_Status_t GPS_DisableUnusedNMEA(GPS_Handle_t *gps);

#ifdef __cplusplus
}
#endif

#endif /* NEO6M_H */
