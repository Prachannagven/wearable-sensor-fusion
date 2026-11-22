#ifndef GPS_NEO6M_H
#define GPS_NEO6M_H

#ifdef __cplusplus
extern "C" {
#endif

#include "sensor_types.h"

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
    double     latitude;        /* Decimal degrees (+N / -S) */
    double     longitude;       /* Decimal degrees (+E / -W) */
    float      altitude_m;      /* Mean sea level altitude (m) */
    float      speed_kmh;       /* Ground speed (km/h) */
    float      course_deg;      /* Track angle (deg) */
    uint8_t    fix_quality;     /* 0 = invalid, 1 = GPS fix, 2 = DGPS */
    uint8_t    num_satellites;
    float      hdop;
    GPS_Time_t utc;
    bool       is_valid;
    uint32_t   last_fix_tick;   /* HAL_GetTick() of last valid fix */
} GPS_Fix_t;

typedef struct {
    UART_HandleTypeDef *huart;
    uint8_t             dma_rx_buf[GPS_DMA_RX_BUF_SIZE];
    volatile uint16_t   dma_read_pos;
    char                nmea_line[GPS_NMEA_MAX_LEN];
    uint8_t             nmea_idx;
    GPS_Fix_t           fix;
    uint32_t            sentences_parsed;
    uint32_t            checksum_errors;
    volatile bool       rx_idle_flag;
} GPS_Handle_t;

/* ==================== Init & Reception ==================== */

/**
 * @brief Zero out GPS state/buffers and bind the UART handle (USART2 at 9600 baud).
 */
Sensor_Status_t GPS_Init(GPS_Handle_t *gps, UART_HandleTypeDef *huart);

/**
 * @brief Start circular UART DMA reception into dma_rx_buf and enable the UART IDLE interrupt
 *        so incoming NMEA bursts wake the parser with zero CPU polling.
 */
Sensor_Status_t GPS_StartDMA_Receive(GPS_Handle_t *gps);

/**
 * @brief Call from USART2_IRQHandler() when UART IDLE flag triggers; sets rx_idle_flag = true.
 */
void            GPS_UART_IdleCallback(GPS_Handle_t *gps);

/**
 * @brief Call from HAL_UART_ErrorCallback() to clear ORE/FE/NE error flags and restart DMA RX.
 */
void            GPS_UART_ErrorCallback(GPS_Handle_t *gps);

/* ==================== Parsing ==================== */

/**
 * @brief Drain newly arrived bytes from dma_rx_buf, assemble complete '$...*CS\r\n' NMEA lines,
 *        validate checksums, and dispatch to GGA/RMC parsers. Call periodically in main loop.
 */
void            GPS_ProcessBuffer(GPS_Handle_t *gps, uint32_t now_ms);

/**
 * @brief Compute XOR checksum between '$' and '*' and compare against the 2-char hex checksum.
 */
bool            GPS_ValidateChecksum(const char *sentence);

/**
 * @brief Parse a $GPGGA/$GNGGA sentence to update lat, lon, fix_quality, num_satellites, HDOP, altitude.
 */
bool            GPS_ParseGGA(GPS_Handle_t *gps, const char *sentence, uint32_t now_ms);

/**
 * @brief Parse a $GPRMC/$GNRMC sentence to update validity flag, lat, lon, speed_kmh, course, UTC date/time.
 */
bool            GPS_ParseRMC(GPS_Handle_t *gps, const char *sentence, uint32_t now_ms);

/* ==================== Accessors & Status ==================== */

/**
 * @brief Thread-safe copy of the latest parsed GPS fix into out_fix for telemetry or UI.
 */
void            GPS_GetLatestFix(const GPS_Handle_t *gps, GPS_Fix_t *out_fix);

/**
 * @brief Return true if the module currently has a valid 2D/3D satellite lock.
 */
bool            GPS_HasValidFix(const GPS_Handle_t *gps);

/**
 * @brief Return true if no valid fix has arrived within max_age_ms (e.g., user walked indoors).
 */
bool            GPS_IsFixStale(const GPS_Handle_t *gps, uint32_t now_ms, uint32_t max_age_ms);

/**
 * @brief Compute great-circle surface distance (meters) between two lat/lon points via Haversine formula.
 */
float           GPS_GetDistanceMeters(double lat1, double lon1, double lat2, double lon2);



#ifdef __cplusplus
}
#endif

#endif /* GPS_NEO6M_H */
