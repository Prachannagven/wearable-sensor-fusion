#include "app/telemetry.h"
#include <stddef.h>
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
