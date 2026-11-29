#ifndef SPI_H
#define SPI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "periph-drivers/rcc.h"

typedef struct {
    SPI_TypeDef *instance;    /* SPI2 */
    uint32_t     prescaler;   /* SPI_CR1_BR_* on APB1 = 42 MHz. BR[2:0]: 000=/2 001=/4 010=/8 011=/16 100=/32. SPI_CR1_BR_2 (100) = 42 MHz / 32 = 1.3125 MHz */
    uint32_t     timeout_ms;
    uint32_t mode; /* SPI_CR1_CPOL and SPI_CR1_CPHA bits. */
} SPI_BusCfg_t;

typedef struct {
    SPI_TypeDef  *instance;
    uint32_t      timeout_ms;
    volatile bool busy;
} SPI_Bus_t;

Drv_Status_t SPI_Bus_Init(SPI_Bus_t *spi, const SPI_BusCfg_t *cfg);
Drv_Status_t SPI_Transmit_Blocking(SPI_Bus_t *spi, const uint8_t *tx_data, uint16_t len);
/* Foreground-only full-duplex transaction. CS is active low and owned through the final clock.
 * Pass NULL for rx to discard received bytes. The caller configures CS as an idle-high GPIO. */
Drv_Status_t SPI_TransferSelected_Blocking(SPI_Bus_t *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin,
                                          const uint8_t *tx, uint8_t *rx, uint16_t len);
Drv_Status_t SPI_Transmit_DMA_Start(SPI_Bus_t *spi, DMA_Stream_TypeDef *dma_tx_stream,
                                    uint32_t dma_channel, const uint8_t *tx_data, uint16_t len);
void         SPI_DMA_TxComplete(SPI_Bus_t *spi);

#ifdef __cplusplus
}
#endif

#endif /* SPI_H */
