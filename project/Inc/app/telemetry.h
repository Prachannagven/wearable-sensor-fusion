#ifndef TELEMETRY_H
#define TELEMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "app_types.h"
#include "periph-drivers/uart.h"

#define TELEMETRY_TX_BUF_SIZE  320U
#define TELEMETRY_RX_BUF_SIZE  64U

typedef enum {
    TELEM_MODE_CSV    = 0,
    TELEM_MODE_BINARY = 1
} Telemetry_Mode_t;

typedef enum {
    HOST_CMD_NONE         = 0,
    HOST_CMD_RECALIBRATE  = 1,
    HOST_CMD_DISMISS_FALL = 2,
    HOST_CMD_TOGGLE_LOG   = 3,
    HOST_CMD_MODE_CSV     = 4,
    HOST_CMD_MODE_BINARY  = 5
} Telemetry_HostCmd_t;

typedef struct {
    uint32_t         timestamp_ms;
    Vec3f_t          accel_g;
    Vec3f_t          gyro_dps;
    float            jerk_g_s;
    float            tilt_deg;
    float            rel_altitude_m;
    float            vert_vel_ms;
    uint16_t         bpm;
    float            spo2_pct;
    uint32_t         step_count;
    float            cadence_spm;
    Activity_State_t activity;
    Fall_State_t     fall_state;
    double           latitude;
    double           longitude;
    bool             gps_valid;
} Telemetry_Packet_t;

typedef struct {
    UART_Port_t       *uart;
    DMA_Stream_TypeDef *dma_tx_stream;
    uint32_t           dma_tx_channel;
    Telemetry_Mode_t   mode;
    uint8_t            tx_buf[TELEMETRY_TX_BUF_SIZE];
    uint8_t            rx_buf[TELEMETRY_RX_BUF_SIZE];
    volatile bool      tx_busy;
} Telemetry_Handle_t;

/* Full-system CSV schema. Returned length excludes the trailing NUL. */
const char *Telemetry_CsvHeader(void);
int Telemetry_FormatCsv(char *line, size_t capacity, const SystemState_t *state);

Sensor_Status_t     Telemetry_Init(Telemetry_Handle_t *telem, UART_Port_t *uart,
                                   DMA_Stream_TypeDef *dma_tx_stream, uint32_t dma_tx_channel,
                                   Telemetry_Mode_t mode);
Sensor_Status_t     Telemetry_SendFrame_DMA(Telemetry_Handle_t *telem, const Telemetry_Packet_t *pkt,
                                            Movement_Direction_t direction);
Sensor_Status_t     Telemetry_SendString_Blocking(Telemetry_Handle_t *telem, const char *str);
void                Telemetry_TxCpltCallback(Telemetry_Handle_t *telem);
Telemetry_HostCmd_t Telemetry_ParseHostCommand(Telemetry_Handle_t *telem, const uint8_t *rx_data, uint16_t len);
bool                Telemetry_IsBusy(const Telemetry_Handle_t *telem);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_H */
