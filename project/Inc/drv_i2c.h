#ifndef DRV_I2C_H
#define DRV_I2C_H

#ifdef __cplusplus
extern "C" {
#endif

#include "mcu_f407.h"

typedef struct {
    I2C_TypeDef *instance;    /* I2C2 or I2C3 */
    uint32_t     clock_hz;    /* e.g., 400000U for 400 kHz */
    uint32_t     timeout_ms;
} I2C_BusCfg_t;

typedef struct {
    I2C_TypeDef *instance;
    uint32_t     clock_hz;
    uint32_t     timeout_ms;
    volatile bool busy;
    uint32_t     err_sr1;     /* SR1 snapshot at the most recent failure (0x400=AF/NACK 0x200=ARLO 0x100=BERR) */
    uint32_t     err_wait;    /* SR1 flag being waited for when it failed (0x01=SB 0x02=ADDR 0x04=BTF 0x40=RXNE 0x80=TXE); bit31 = timeout */
} I2C_Bus_t;

Drv_Status_t I2C_Bus_Init(I2C_Bus_t *bus, const I2C_BusCfg_t *cfg);
Drv_Status_t I2C_MemWrite_Blocking(I2C_Bus_t *bus, uint16_t dev_addr_8bit, uint8_t reg_addr,
                                   const uint8_t *data, uint16_t len);
Drv_Status_t I2C_MemRead_Blocking(I2C_Bus_t *bus, uint16_t dev_addr_8bit, uint8_t reg_addr,
                                  uint8_t *data, uint16_t len);
/* Non-blocking DMA read for DMA-based sensor acquisition */
Drv_Status_t I2C_MemRead_DMA_Start(I2C_Bus_t *bus, DMA_Stream_TypeDef *dma_rx_stream,
                                   uint32_t dma_channel, uint16_t dev_addr_8bit,
                                   uint8_t reg_addr, uint8_t *data, uint16_t len);
void         I2C_DMA_RxComplete(I2C_Bus_t *bus);
void         I2C_Bus_Recover(I2C_Bus_t *bus);

#ifdef __cplusplus
}
#endif

#endif /* DRV_I2C_H */