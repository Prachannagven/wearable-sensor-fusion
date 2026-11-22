#ifndef OLED_NFP1315_H
#define OLED_NFP1315_H

#ifdef __cplusplus
extern "C" {
#endif

#include "sensor_types.h"

#define OLED_WIDTH    128U
#define OLED_HEIGHT   64U
#define OLED_FB_SIZE  ((OLED_WIDTH * OLED_HEIGHT) / 8U) /* 1024 bytes */

typedef enum {
    OLED_COLOR_BLACK = 0,
    OLED_COLOR_WHITE = 1
} OLED_Color_t;

typedef enum {
    OLED_ORIENT_NORMAL  = 0,
    OLED_ORIENT_FLIPPED = 1
} OLED_Orientation_t;

typedef struct {
    uint8_t         width;
    uint8_t         height;
    const uint16_t *data;
} OLED_Font_t;

typedef struct {
    uint16_t         bpm;
    bool             hr_valid;
    uint32_t         step_count;
    Activity_State_t activity;
    bool             gps_fix;
} OLED_DashboardData_t;

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef      *cs_port;
    uint16_t           cs_pin;
    GPIO_TypeDef      *dc_port;
    uint16_t           dc_pin;
    GPIO_TypeDef      *res_port;
    uint16_t           res_pin;
    uint8_t            framebuffer[OLED_FB_SIZE];
    uint8_t            cursor_x;
    uint8_t            cursor_y;
    volatile bool      dma_busy;
    bool               is_dirty;
} OLED_Handle_t;

/* ==================== Init & Hardware Control ==================== */

/**
 * @brief Bind SPI2 and CS/DC/RES GPIOs, pulse hardware reset, send SSD1306/SSD1315 init
 *        command sequence (charge pump, horizontal addressing), and clear the screen.
 */
Sensor_Status_t OLED_Init(OLED_Handle_t *oled,
                          SPI_HandleTypeDef *hspi,
                          GPIO_TypeDef *cs_port,  uint16_t cs_pin,
                          GPIO_TypeDef *dc_port,  uint16_t dc_pin,
                          GPIO_TypeDef *res_port, uint16_t res_pin);

/**
 * @brief Toggle the RES pin low then high to hardware-reset the OLED controller.
 */
void            OLED_HardwareReset(OLED_Handle_t *oled);

/**
 * @brief Turn the OLED panel pixels ON (normal display mode).
 */
Sensor_Status_t OLED_DisplayOn(OLED_Handle_t *oled);

/**
 * @brief Put the OLED panel into sleep/OFF mode to save battery while retaining framebuffer RAM.
 */
Sensor_Status_t OLED_DisplayOff(OLED_Handle_t *oled);

/**
 * @brief Adjust panel brightness/contrast (0x00 = dimmest, 0xFF = brightest).
 */
Sensor_Status_t OLED_SetContrast(OLED_Handle_t *oled, uint8_t contrast);

/**
 * @brief Invert pixel polarity (true = white background with black text; useful for flashing alerts).
 */
Sensor_Status_t OLED_SetInvert(OLED_Handle_t *oled, bool invert);

/**
 * @brief Rotate display 180 degrees via segment remap and COM scan direction commands.
 */
Sensor_Status_t OLED_SetOrientation(OLED_Handle_t *oled, OLED_Orientation_t orient);

/* ==================== Framebuffer Operations ==================== */

/**
 * @brief Zero out the local 1024-byte framebuffer in RAM (does not update screen until Flush).
 */
void            OLED_Clear(OLED_Handle_t *oled);

/**
 * @brief Fill the entire local framebuffer with black (0x00) or white (0xFF).
 */
void            OLED_Fill(OLED_Handle_t *oled, OLED_Color_t color);

/**
 * @brief Push the entire 1024-byte framebuffer to the OLED over SPI using blocking transfer.
 */
Sensor_Status_t OLED_Flush_Blocking(OLED_Handle_t *oled);

/**
 * @brief Push the 1024-byte framebuffer over SPI2 DMA without blocking the 100 Hz sensor loop.
 *        Returns SENSOR_BUSY if a previous flush is still in flight.
 */
Sensor_Status_t OLED_Flush_DMA(OLED_Handle_t *oled);

/**
 * @brief Call from HAL_SPI_TxCpltCallback() to deassert CS and clear oled->dma_busy.
 */
void            OLED_DMA_TxCpltCallback(OLED_Handle_t *oled);

/**
 * @brief Return true if an SPI DMA screen refresh is currently in progress.
 */
bool            OLED_IsBusy(const OLED_Handle_t *oled);

/* ==================== Drawing Primitives ==================== */

/**
 * @brief Set or clear a single pixel at (x, y) in the local RAM framebuffer.
 */
void            OLED_DrawPixel(OLED_Handle_t *oled, uint8_t x, uint8_t y, OLED_Color_t color);

/**
 * @brief Draw a straight line from (x0, y0) to (x1, y1) using Bresenham's algorithm.
 */
void            OLED_DrawLine(OLED_Handle_t *oled, uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, OLED_Color_t color);

/**
 * @brief Draw an unfilled rectangle outline at (x, y) with width w and height h.
 */
void            OLED_DrawRect(OLED_Handle_t *oled, uint8_t x, uint8_t y, uint8_t w, uint8_t h, OLED_Color_t color);

/**
 * @brief Draw a solid filled rectangle (useful for progress bars and clearing text regions).
 */
void            OLED_FillRect(OLED_Handle_t *oled, uint8_t x, uint8_t y, uint8_t w, uint8_t h, OLED_Color_t color);

/**
 * @brief Blit a monochrome 1-bit-per-pixel icon (e.g., heart, shoe, GPS satellite) at (x, y).
 */
void            OLED_DrawBitmap(OLED_Handle_t *oled, uint8_t x, uint8_t y, const uint8_t *bitmap, uint8_t w, uint8_t h, OLED_Color_t color);

/**
 * @brief Move the text cursor to pixel coordinates (x, y) for subsequent Write/Printf calls.
 */
void            OLED_SetCursor(OLED_Handle_t *oled, uint8_t x, uint8_t y);

/**
 * @brief Render one ASCII character at the current cursor and advance cursor_x.
 */
char            OLED_WriteChar(OLED_Handle_t *oled, char ch, const OLED_Font_t *font, OLED_Color_t color);

/**
 * @brief Render a null-terminated string starting at the current cursor position.
 */
char            OLED_WriteString(OLED_Handle_t *oled, const char *str, const OLED_Font_t *font, OLED_Color_t color);

/**
 * @brief Formatted printf-style text rendering directly into the OLED framebuffer.
 */
int             OLED_Printf(OLED_Handle_t *oled, const OLED_Font_t *font, OLED_Color_t color, const char *fmt, ...);

/* ==================== Application-Level UI Helpers ==================== */

/**
 * @brief Draw the startup splash screen (project name / team info) into the framebuffer.
 */
void            OLED_ShowBootScreen(OLED_Handle_t *oled);

/**
 * @brief Draw a "Calibrating - Hold Still" screen with a 0..100% progress bar during 5 s boot cal.
 */
void            OLED_ShowCalibrationProgress(OLED_Handle_t *oled, uint8_t percent);

/**
 * @brief Render the main wearable screen: live BPM (or "--" if no contact), total steps,
 *        current activity label, and GPS lock indicator.
 */
void            OLED_ShowDashboard(OLED_Handle_t *oled, const OLED_DashboardData_t *dash);

/**
 * @brief Render a high-contrast "FALL DETECTED! Press button to dismiss" warning screen.
 */
void            OLED_ShowFallAlert(OLED_Handle_t *oled);

#ifdef __cplusplus
}
#endif

#endif /* OLED_NFP1315_H */
