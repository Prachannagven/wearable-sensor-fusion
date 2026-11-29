#include "app/telemetry.h"
#include <stddef.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

Sensor_Status_t Telemetry_Init(Telemetry_Handle_t *telem, UART_Port_t *uart,
                                   DMA_Stream_TypeDef *dma_tx_stream, uint32_t dma_tx_channel,
                                   Telemetry_Mode_t mode) {
    if (telem == NULL || uart == NULL) return SENSOR_ERR_PARAM;
    memset(telem, 0, sizeof(Telemetry_Handle_t));
    telem->uart           = uart;
    telem->dma_tx_stream  = dma_tx_stream;
    telem->dma_tx_channel = dma_tx_channel;
    telem->mode           = mode;
    return SENSOR_OK;
}

/* Protocol v1 activity values are independent of Activity_State_t. */
static unsigned legacy_activity_code(Activity_State_t activity, Movement_Direction_t direction) {
    switch (activity) {
        case ACT_STANDING_STILL:   return 1U;
        case ACT_WALKING:         return direction == DIR_FORWARD ? 2U :
                                        direction == DIR_BACKWARD ? 3U : 0U;
        case ACT_WALKING_UPSTAIRS: return 4U;
        case ACT_WALKING_DOWNSTAIRS: return 5U;
        case ACT_RUNNING:          return 6U;
        default:                   return 0U;
    }
}

Sensor_Status_t Telemetry_SendFrame_DMA(Telemetry_Handle_t *telem, const Telemetry_Packet_t *pkt,
                                       Movement_Direction_t direction) {
    if (telem == NULL || pkt == NULL) return SENSOR_ERR_PARAM;
    if (telem->tx_busy) return SENSOR_BUSY;

    unsigned activity_code = legacy_activity_code(pkt->activity, direction);
    uint16_t len = 0U;
    if (telem->mode == TELEM_MODE_CSV) {
        int n = snprintf((char *)telem->tx_buf, TELEMETRY_TX_BUF_SIZE,
                         "%lu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%u,%.1f,%lu,%.1f,%u,%u,%.6f,%.6f,%u\r\n",
                         (unsigned long)pkt->timestamp_ms,
                         pkt->accel_g.x, pkt->accel_g.y, pkt->accel_g.z,
                         pkt->gyro_dps.x, pkt->gyro_dps.y, pkt->gyro_dps.z,
                         pkt->jerk_g_s, pkt->tilt_deg,
                         pkt->rel_altitude_m, pkt->vert_vel_ms,
                         (unsigned)pkt->bpm, pkt->spo2_pct,
                         (unsigned long)pkt->step_count, pkt->cadence_spm,
                         activity_code, (unsigned)pkt->fall_state,
                         pkt->latitude, pkt->longitude,
                         pkt->gps_valid ? 1U : 0U);
        if (n <= 0 || n >= (int)TELEMETRY_TX_BUF_SIZE) return SENSOR_ERR_PARAM;
        len = (uint16_t)n;
    } else {
        const uint8_t payload_len = (uint8_t)sizeof(Telemetry_Packet_t);
        if ((size_t)(payload_len + 5U) > TELEMETRY_TX_BUF_SIZE) return SENSOR_ERR_PARAM;
        telem->tx_buf[0] = 0xAAU;
        telem->tx_buf[1] = 0x55U;
        telem->tx_buf[2] = payload_len;
        memcpy(&telem->tx_buf[3], pkt, payload_len);
        Activity_State_t wire_activity = (Activity_State_t)activity_code;
        memcpy(&telem->tx_buf[3U + offsetof(Telemetry_Packet_t, activity)],
               &wire_activity, sizeof(wire_activity));
        uint16_t crc = crc16_ccitt(&telem->tx_buf[2], (size_t)(payload_len + 1U));
        telem->tx_buf[3U + payload_len] = (uint8_t)(crc & 0xFFU);
        telem->tx_buf[4U + payload_len] = (uint8_t)(crc >> 8);
        len = (uint16_t)(payload_len + 5U);
    }

    if (telem->dma_tx_stream != NULL) {
        telem->tx_busy = true;
        Drv_Status_t st = UART_Send_DMA_Start(telem->uart, telem->dma_tx_stream,
                                              telem->dma_tx_channel, telem->tx_buf, len);
        if (st != DRV_OK) {
            telem->tx_busy = false;
            return SENSOR_ERR_BUS;
        }
        return SENSOR_OK;
    }

    return (UART_Send_Blocking(telem->uart, telem->tx_buf, len) == DRV_OK) ? SENSOR_OK : SENSOR_ERR_BUS;
}

Sensor_Status_t Telemetry_SendString_Blocking(Telemetry_Handle_t *telem, const char *str) {
    if (telem == NULL || str == NULL) return SENSOR_ERR_PARAM;
    return (UART_SendString_Blocking(telem->uart, str) == DRV_OK) ? SENSOR_OK : SENSOR_ERR_BUS;
}

void Telemetry_TxCpltCallback(Telemetry_Handle_t *telem) {
    if (telem == NULL) return;
    UART_DMA_TxComplete(telem->uart);
    telem->tx_busy = false;
}

Telemetry_HostCmd_t Telemetry_ParseHostCommand(Telemetry_Handle_t *telem, const uint8_t *rx_data, uint16_t len) {
    if (telem == NULL || rx_data == NULL || len == 0U) return HOST_CMD_NONE;
    switch ((char)rx_data[0]) {
        case 'C': case 'c': return HOST_CMD_RECALIBRATE;
        case 'D': case 'd': return HOST_CMD_DISMISS_FALL;
        case 'L': case 'l': return HOST_CMD_TOGGLE_LOG;
        case 'T': case 't': telem->mode = TELEM_MODE_CSV;    return HOST_CMD_MODE_CSV;
        case 'B': case 'b': telem->mode = TELEM_MODE_BINARY; return HOST_CMD_MODE_BINARY;
        default:            return HOST_CMD_NONE;
    }
}

bool Telemetry_IsBusy(const Telemetry_Handle_t *telem) {
    return (telem != NULL) ? telem->tx_busy : false;
}

const char *Telemetry_CsvHeader(void) {
    return "time_ms,activity,direction,fall,steps,cadence_spm,ax_g,ay_g,az_g,jerk_g_s,"
           "pitch_deg,roll_deg,yaw_deg,altitude_m,bpm,latitude,longitude,valid,errors,"
           "possible_falls,confirmed_falls,rejected_falls,missed,ppg_lost,uart_lost,tx_dropped,"
           "imu_health,mag_health,baro_health,ppg_health,gps_health,oled_health,satellites_in_view\r\n";
}

typedef struct {
    char *text;
    size_t capacity, length;
} CsvWriter;

static void csv_char(CsvWriter *w, char ch) {
    if (w->length < w->capacity - 1U) w->text[w->length] = ch;
    ++w->length;
}

static void csv_uint(CsvWriter *w, uint32_t value) {
    char digits[10];
    unsigned count = 0U;
    do {
        digits[count++] = (char)('0' + value % 10U);
        value /= 10U;
    } while (value != 0U);
    while (count > 0U) csv_char(w, digits[--count]);
}

static void csv_number(CsvWriter *w, uint32_t value) {
    csv_char(w, ',');
    csv_uint(w, value);
}

static void csv_fixed(CsvWriter *w, double value, uint32_t scale) {
    csv_char(w, ',');
    const double scaled = fabs(value) * scale + 0.5;
    const uint32_t units = scaled < 4294967296.0 ? (uint32_t)scaled : 0U;
    if (value < 0.0 && units != 0U) csv_char(w, '-');
    csv_uint(w, units / scale);
    csv_char(w, '.');
    uint32_t fraction = units % scale;
    for (uint32_t digit = scale / 10U; digit != 0U; digit /= 10U) {
        csv_char(w, (char)('0' + fraction / digit));
        fraction %= digit;
    }
}

int Telemetry_FormatCsv(char *line, size_t capacity, const SystemState_t *s) {
    if (line == NULL || capacity == 0U || s == NULL) return -1;
    const MotionFeatures_t *m = &s->motion;
    const Orientation_t *o = &s->orientation;
    const Classification_t *c = &s->classification;
    const unsigned valid = (o->valid ? 1U : 0U) | (o->yaw_valid ? 2U : 0U) |
                           (m->steps_valid ? 4U : 0U) | (m->altitude_valid ? 8U : 0U) |
                           (s->heart_rate.valid ? 16U : 0U) | (s->gps.fix_valid ? 32U : 0U) |
                           (m->motion_valid ? 64U : 0U);
    const unsigned errors = (s->imu_status != SENSOR_OK ? 1U : 0U) |
                            (s->barometer_status != SENSOR_OK ? 2U : 0U) |
                            (s->ppg_status != SENSOR_OK ? 4U : 0U) |
                            (s->gps_status != SENSOR_OK ? 8U : 0U) |
                            (s->missed_releases != 0U ? 16U : 0U) |
                            (s->motion_overruns != 0U ? 32U : 0U) |
                            (s->ppg_overflows != 0U ? 64U : 0U) |
                            (s->uart_rx_errors != 0U ? 128U : 0U) |
                            (s->telemetry_drops != 0U ? 256U : 0U);
    CsvWriter w = {line, capacity, 0U};
    csv_uint(&w, s->timestamp_ms);
    csv_number(&w, (uint32_t)c->activity);
    csv_number(&w, (uint32_t)c->direction);
    csv_number(&w, (uint32_t)c->fall_state);
    csv_number(&w, m->step_count);
    csv_fixed(&w, m->cadence_spm, 10U);
    csv_fixed(&w, o->valid ? s->accel_g.x : 0.0f, 1000U);
    csv_fixed(&w, o->valid ? s->accel_g.y : 0.0f, 1000U);
    csv_fixed(&w, o->valid ? s->accel_g.z : 0.0f, 1000U);
    csv_fixed(&w, o->valid ? m->jerk_g_s : 0.0f, 100U);
    csv_fixed(&w, o->valid ? o->pitch_deg : 0.0f, 100U);
    csv_fixed(&w, o->valid ? o->roll_deg : 0.0f, 100U);
    csv_fixed(&w, o->yaw_valid ? o->yaw_deg : 0.0f, 100U);
    csv_fixed(&w, m->altitude_valid ? m->relative_altitude_m : 0.0f, 1000U);
    csv_number(&w, s->heart_rate.valid ? s->heart_rate.bpm : 0U);
    csv_fixed(&w, s->gps.fix_valid ? s->gps.latitude : 0.0, 1000000U);
    csv_fixed(&w, s->gps.fix_valid ? s->gps.longitude : 0.0, 1000000U);
    csv_number(&w, valid);
    csv_number(&w, errors);
    csv_number(&w, s->possible_falls);
    csv_number(&w, s->confirmed_falls);
    csv_number(&w, s->rejected_falls);
    csv_number(&w, s->missed_releases);
    csv_number(&w, s->ppg_overflows);
    csv_number(&w, s->uart_rx_errors);
    csv_number(&w, s->telemetry_drops);
    for (unsigned i = 0U; i < SENSOR_SLOT_COUNT; ++i) csv_number(&w, s->sensor_health[i]);
    csv_number(&w, s->gps.satellites_in_view);
    csv_char(&w, '\r');
    csv_char(&w, '\n');
    w.text[w.length < w.capacity ? w.length : w.capacity - 1U] = '\0';
    return (int)w.length;
}
