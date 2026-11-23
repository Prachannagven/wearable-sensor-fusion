#include "sensor-drivers/neo6m.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define EARTH_RADIUS_M  6371000.0
#define DEG_TO_RAD_D    0.017453292519943295

static Sensor_Status_t drv_to_sensor_status(Drv_Status_t st) {
    if (st == DRV_OK) return SENSOR_OK;
    if (st == DRV_TIMEOUT) return SENSOR_ERR_TIMEOUT;
    if (st == DRV_BUSY) return SENSOR_BUSY;
    if (st == DRV_PARAM) return SENSOR_ERR_PARAM;
    return SENSOR_ERR_BUS;
}

static double nmea_to_decimal_deg(const char *field, char hemi) {
    if (field == NULL || field[0] == '\0') return 0.0;
    double raw = strtod(field, NULL);
    int deg = (int)(raw / 100.0);
    double min = raw - ((double)deg * 100.0);
    double dec = (double)deg + (min / 60.0);
    if (hemi == 'S' || hemi == 'W') dec = -dec;
    return dec;
}

static bool get_csv_field(const char *line, uint8_t field_idx, char *out, size_t out_len) {
    uint8_t idx = 0U;
    const char *p = line;
    while (*p != '\0' && idx < field_idx) {
        if (*p == ',') idx++;
        p++;
    }
    if (idx != field_idx) {
        if (out_len > 0U) out[0] = '\0';
        return false;
    }
    size_t i = 0U;
    while (*p != '\0' && *p != ',' && *p != '*' && (i + 1U) < out_len) {
        out[i++] = *p++;
    }
    out[i] = '\0';
    return true;
}

Sensor_Status_t GPS_Init(GPS_Handle_t *gps, UART_Port_t *uart, DMA_Stream_TypeDef *dma_rx_stream, uint32_t dma_channel) {
    if (gps == NULL || uart == NULL || dma_rx_stream == NULL) return SENSOR_ERR_PARAM;
    memset(gps, 0, sizeof(GPS_Handle_t));
    gps->uart          = uart;
    gps->dma_rx_stream = dma_rx_stream;
    return drv_to_sensor_status(UART_StartCircularDMA_RX(uart, dma_rx_stream, dma_channel,
                                                         gps->dma_rx_buf, GPS_DMA_RX_BUF_SIZE));
}

void GPS_UART_IdleCallback(GPS_Handle_t *gps) {
    if (gps == NULL || gps->uart == NULL) return;
    UART_IRQ_IdleHandler(gps->uart);
}

void GPS_UART_ErrorCallback(GPS_Handle_t *gps) {
    if (gps == NULL || gps->uart == NULL) return;
    UART_RecoverErrors(gps->uart);
}

bool GPS_ValidateChecksum(const char *sentence) {
    if (sentence == NULL || sentence[0] != '$') return false;
    uint8_t calc = 0U;
    const char *p = sentence + 1;
    while (*p != '\0' && *p != '*') calc ^= (uint8_t)(*p++);
    if (*p != '*' || p[1] == '\0' || p[2] == '\0') return false;
    char hex[3] = {p[1], p[2], '\0'};
    return (calc == (uint8_t)strtoul(hex, NULL, 16));
}

bool GPS_ParseGGA(GPS_Handle_t *gps, const char *sentence, uint32_t now_ms) {
    if (gps == NULL || sentence == NULL) return false;
    char f[20], lat_s[16], ns[4], lon_s[16], ew[4];
    if (get_csv_field(sentence, 1, f, sizeof(f)) && strlen(f) >= 6U) {
        gps->fix.utc.hours   = (uint8_t)((f[0] - '0') * 10 + (f[1] - '0'));
        gps->fix.utc.minutes = (uint8_t)((f[2] - '0') * 10 + (f[3] - '0'));
        gps->fix.utc.seconds = (uint8_t)((f[4] - '0') * 10 + (f[5] - '0'));
    }
    get_csv_field(sentence, 2, lat_s, sizeof(lat_s));
    get_csv_field(sentence, 3, ns,    sizeof(ns));
    get_csv_field(sentence, 4, lon_s, sizeof(lon_s));
    get_csv_field(sentence, 5, ew,    sizeof(ew));
    if (get_csv_field(sentence, 6, f, sizeof(f))) gps->fix.fix_quality = (uint8_t)atoi(f);
    if (get_csv_field(sentence, 7, f, sizeof(f))) gps->fix.num_satellites = (uint8_t)atoi(f);
    if (get_csv_field(sentence, 8, f, sizeof(f)) && f[0] != '\0') gps->fix.hdop = (float)strtod(f, NULL);
    if (get_csv_field(sentence, 9, f, sizeof(f)) && f[0] != '\0') gps->fix.altitude_m = (float)strtod(f, NULL);

    if (gps->fix.fix_quality > 0U && lat_s[0] != '\0' && lon_s[0] != '\0') {
        gps->fix.latitude      = nmea_to_decimal_deg(lat_s, ns[0]);
        gps->fix.longitude     = nmea_to_decimal_deg(lon_s, ew[0]);
        gps->fix.is_valid      = true;
        gps->position_valid    = true;
        gps->fix.last_fix_tick = now_ms;
        return true;
    }
    gps->fix.is_valid = false;
    gps->position_valid = false;
    gps->speed_valid = false;
    return false;
}

bool GPS_ParseRMC(GPS_Handle_t *gps, const char *sentence, uint32_t now_ms) {
    if (gps == NULL || sentence == NULL) return false;
    char status[4], lat_s[16], ns[4], lon_s[16], ew[4], f[20];
    get_csv_field(sentence, 2, status, sizeof(status));
    if (status[0] != 'A') {
        gps->fix.is_valid = false;
        gps->position_valid = false;
        gps->speed_valid = false;
        return false;
    }
    get_csv_field(sentence, 3, lat_s, sizeof(lat_s));
    get_csv_field(sentence, 4, ns,    sizeof(ns));
    get_csv_field(sentence, 5, lon_s, sizeof(lon_s));
    get_csv_field(sentence, 6, ew,    sizeof(ew));
    gps->position_valid = (lat_s[0] != '\0' && lon_s[0] != '\0');
    if (gps->position_valid) {
        gps->fix.latitude  = nmea_to_decimal_deg(lat_s, ns[0]);
        gps->fix.longitude = nmea_to_decimal_deg(lon_s, ew[0]);
    }
    gps->speed_valid = false;
    if (get_csv_field(sentence, 7, f, sizeof(f)) && f[0] != '\0') {
        char *end;
        float speed_knots = strtof(f, &end);
        if (end != f && *end == '\0' && isfinite(speed_knots) && speed_knots >= 0.0f) {
            gps->fix.speed_kmh = speed_knots * 1.852f;
            gps->speed_timestamp_ms = now_ms;
            gps->speed_valid = isfinite(gps->fix.speed_kmh);
        }
    }
    if (get_csv_field(sentence, 8, f, sizeof(f)) && f[0] != '\0') gps->fix.course_deg = (float)strtod(f, NULL);
    if (get_csv_field(sentence, 9, f, sizeof(f)) && strlen(f) == 6U) {
        gps->fix.utc.day   = (uint8_t)((f[0] - '0') * 10 + (f[1] - '0'));
        gps->fix.utc.month = (uint8_t)((f[2] - '0') * 10 + (f[3] - '0'));
        gps->fix.utc.year  = (uint16_t)(2000U + (uint16_t)((f[4] - '0') * 10 + (f[5] - '0')));
    }
    gps->fix.is_valid      = true;
    gps->fix.last_fix_tick = now_ms;
    return true;
}

void GPS_ProcessBuffer(GPS_Handle_t *gps, uint32_t now_ms) {
    if (gps == NULL || gps->uart == NULL || gps->dma_rx_stream == NULL) return;
    uint16_t write_pos = UART_GetCircularDMA_WritePos(gps->uart, gps->dma_rx_stream);
    gps->uart->idle_flag = false;

    while (gps->dma_read_pos != write_pos) {
        char c = (char)gps->dma_rx_buf[gps->dma_read_pos];
        gps->dma_read_pos = (uint16_t)((gps->dma_read_pos + 1U) % GPS_DMA_RX_BUF_SIZE);

        if (c == '$') {
            gps->nmea_idx = 0U;
            gps->nmea_line[gps->nmea_idx++] = c;
        } else if (c == '\n' || c == '\r') {
            if (gps->nmea_idx > 6U) {
                gps->nmea_line[gps->nmea_idx] = '\0';
                if (GPS_ValidateChecksum(gps->nmea_line)) {
                    gps->sentences_parsed++;
                    if (strncmp(gps->nmea_line + 3, "GGA", 3) == 0) (void)GPS_ParseGGA(gps, gps->nmea_line, now_ms);
                    else if (strncmp(gps->nmea_line + 3, "RMC", 3) == 0) (void)GPS_ParseRMC(gps, gps->nmea_line, now_ms);
                } else {
                    gps->checksum_errors++;
                }
            }
            gps->nmea_idx = 0U;
        } else if (gps->nmea_idx > 0U && gps->nmea_idx < (GPS_NMEA_MAX_LEN - 1U)) {
            gps->nmea_line[gps->nmea_idx++] = c;
        }
    }
}

void GPS_GetLatestFix(const GPS_Handle_t *gps, GPS_Fix_t *out_fix) {
    if (gps != NULL && out_fix != NULL) *out_fix = gps->fix;
}

void GPS_GetLatestData(const GPS_Handle_t *gps, GPS_Data_t *out) {
    if (out == NULL) return;
    *out = (GPS_Data_t){0};
    if (gps == NULL) return;
    out->latitude = gps->fix.latitude;
    out->longitude = gps->fix.longitude;
    out->timestamp_ms = gps->fix.last_fix_tick;
    out->fix_valid = gps->position_valid;
    out->speed_kmh = gps->fix.speed_kmh;
    out->speed_timestamp_ms = gps->speed_timestamp_ms;
    out->speed_valid = gps->speed_valid;
}

bool GPS_HasValidFix(const GPS_Handle_t *gps) {
    return (gps != NULL) ? gps->fix.is_valid : false;
}

bool GPS_IsFixStale(const GPS_Handle_t *gps, uint32_t now_ms, uint32_t max_age_ms) {
    if (gps == NULL || !gps->fix.is_valid) return true;
    return ((now_ms - gps->fix.last_fix_tick) > max_age_ms);
}

float GPS_GetDistanceMeters(double lat1, double lon1, double lat2, double lon2) {
    double dlat = (lat2 - lat1) * DEG_TO_RAD_D;
    double dlon = (lon2 - lon1) * DEG_TO_RAD_D;
    double a = sin(dlat * 0.5) * sin(dlat * 0.5) +
               cos(lat1 * DEG_TO_RAD_D) * cos(lat2 * DEG_TO_RAD_D) *
               sin(dlon * 0.5) * sin(dlon * 0.5);
    return (float)(EARTH_RADIUS_M * 2.0 * atan2(sqrt(a), sqrt(1.0 - a)));
}

static Sensor_Status_t gps_send_ubx(GPS_Handle_t *gps, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
    uint8_t hdr[6] = {0xB5U, 0x62U, cls, id, (uint8_t)(len & 0xFFU), (uint8_t)(len >> 8)};
    uint8_t ck_a = 0U, ck_b = 0U;
    for (int i = 2; i < 6; i++) { ck_a += hdr[i]; ck_b += ck_a; }
    for (uint16_t i = 0; i < len; i++) { ck_a += payload[i]; ck_b += ck_a; }
    uint8_t ck[2] = {ck_a, ck_b};
    if (UART_Send_Blocking(gps->uart, hdr, 6U) != DRV_OK) return SENSOR_ERR_BUS;
    if (len > 0U && UART_Send_Blocking(gps->uart, payload, len) != DRV_OK) return SENSOR_ERR_BUS;
    if (UART_Send_Blocking(gps->uart, ck, 2U) != DRV_OK) return SENSOR_ERR_BUS;
    return SENSOR_OK;
}

Sensor_Status_t GPS_SetBaudRate(GPS_Handle_t *gps, uint32_t baudrate) {
    if (gps == NULL) return SENSOR_ERR_PARAM;
    uint8_t payload[20] = {
        0x01U, 0x00U, 0x00U, 0x00U, 0xD0U, 0x08U, 0x00U, 0x00U,
        (uint8_t)(baudrate & 0xFFU), (uint8_t)((baudrate >> 8) & 0xFFU),
        (uint8_t)((baudrate >> 16) & 0xFFU), (uint8_t)((baudrate >> 24) & 0xFFU),
        0x07U, 0x00U, 0x03U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U
    };
    return gps_send_ubx(gps, 0x06U, 0x00U, payload, sizeof(payload));
}

Sensor_Status_t GPS_SetUpdateRate(GPS_Handle_t *gps, uint16_t period_ms) {
    if (gps == NULL || period_ms == 0U) return SENSOR_ERR_PARAM;
    uint8_t payload[6] = {
        (uint8_t)(period_ms & 0xFFU), (uint8_t)(period_ms >> 8),
        0x01U, 0x00U, 0x01U, 0x00U
    };
    return gps_send_ubx(gps, 0x06U, 0x08U, payload, sizeof(payload));
}

Sensor_Status_t GPS_DisableUnusedNMEA(GPS_Handle_t *gps) {
    if (gps == NULL) return SENSOR_ERR_PARAM;
    const uint8_t ids[4] = {0x01U, 0x02U, 0x03U, 0x05U};
    for (int i = 0; i < 4; i++) {
        uint8_t payload[3] = {0xF0U, ids[i], 0x00U};
        Sensor_Status_t st = gps_send_ubx(gps, 0x06U, 0x01U, payload, sizeof(payload));
        if (st != SENSOR_OK) return st;
        Delay_ms(5U);
    }
    return SENSOR_OK;
}
