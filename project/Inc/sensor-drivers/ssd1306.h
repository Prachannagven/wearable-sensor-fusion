#ifndef SSD1306_H
#define SSD1306_H

#ifdef __cplusplus
extern "C" {
#endif

#include "app_types.h"
#include "periph-drivers/i2c.h"
#include "periph-drivers/gpio.h"

/* 7-bit I2C addresses (0x3C or 0x3D) shifted left by 1 for 8-bit bus addressing */
#define OLED_I2C_ADDR_3C        (0x3CU << 1)
#define OLED_I2C_ADDR_3D        (0x3DU << 1)

/* SSD1306 / SSD1315 I2C control bytes */
#define OLED_CTRL_CMD_STREAM    0x00U
#define OLED_CTRL_DATA_STREAM   0x40U

#define OLED_WIDTH              128U
#define OLED_HEIGHT             64U
#define OLED_FB_SIZE            ((OLED_WIDTH * OLED_HEIGHT) / 8U) /* 1024 bytes */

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
    I2C_Bus_t    *bus;
    uint16_t      dev_addr;
    GPIO_TypeDef *res_port;   /* Optional RES pin port (set NULL if not wired) */
    uint16_t      res_pin;    /* Optional RES pin bitmask (set 0 if not wired) */
    uint8_t       framebuffer[OLED_FB_SIZE];
    uint8_t       cursor_x;
    uint8_t       cursor_y;
    volatile bool busy;
    bool          is_dirty;
    uint16_t flush_offset;
} OLED_Handle_t;

/* Init & Hardware Control */
Sensor_Status_t OLED_Init(OLED_Handle_t *oled,
                          I2C_Bus_t *bus,
                          uint16_t dev_addr_8bit,
                          GPIO_TypeDef *res_port,
                          uint16_t res_pin);
void            OLED_HardwareReset(OLED_Handle_t *oled);
Sensor_Status_t OLED_DisplayOn(OLED_Handle_t *oled);
Sensor_Status_t OLED_DisplayOff(OLED_Handle_t *oled);
Sensor_Status_t OLED_SetContrast(OLED_Handle_t *oled, uint8_t contrast);
Sensor_Status_t OLED_SetInvert(OLED_Handle_t *oled, bool invert);
Sensor_Status_t OLED_SetOrientation(OLED_Handle_t *oled, OLED_Orientation_t orient);

/* Framebuffer Operations */
void            OLED_Clear(OLED_Handle_t *oled);
void            OLED_Fill(OLED_Handle_t *oled, OLED_Color_t color);
Sensor_Status_t OLED_Flush_Blocking(OLED_Handle_t *oled);
/* A frame remains owned by the flush until busy clears. */
Sensor_Status_t OLED_BeginFlush(OLED_Handle_t *oled);
Sensor_Status_t OLED_FlushChunk(OLED_Handle_t *oled);
void OLED_DrawText(OLED_Handle_t *oled, uint8_t x, uint8_t y, const char *text, uint8_t scale);
bool            OLED_IsBusy(const OLED_Handle_t *oled);

/* Drawing Primitives */
void            OLED_DrawPixel(OLED_Handle_t *oled, uint8_t x, uint8_t y, OLED_Color_t color);
void            OLED_DrawLine(OLED_Handle_t *oled, uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, OLED_Color_t color);
void            OLED_DrawRect(OLED_Handle_t *oled, uint8_t x, uint8_t y, uint8_t w, uint8_t h, OLED_Color_t color);
void            OLED_FillRect(OLED_Handle_t *oled, uint8_t x, uint8_t y, uint8_t w, uint8_t h, OLED_Color_t color);
void            OLED_DrawBitmap(OLED_Handle_t *oled, uint8_t x, uint8_t y, const uint8_t *bitmap, uint8_t w, uint8_t h, OLED_Color_t color);
void            OLED_SetCursor(OLED_Handle_t *oled, uint8_t x, uint8_t y);
char            OLED_WriteChar(OLED_Handle_t *oled, char ch, const OLED_Font_t *font, OLED_Color_t color);
char            OLED_WriteString(OLED_Handle_t *oled, const char *str, const OLED_Font_t *font, OLED_Color_t color);
int             OLED_Printf(OLED_Handle_t *oled, const OLED_Font_t *font, OLED_Color_t color, const char *fmt, ...);

/* Simple Bring-Up UI Helpers (no external font required) */
void            OLED_DrawDigit3x5(OLED_Handle_t *oled, uint8_t x, uint8_t y, uint8_t digit, uint8_t scale);
void            OLED_DrawNumber(OLED_Handle_t *oled, uint8_t x, uint8_t y, uint32_t value, uint8_t scale);
void            OLED_ShowBootScreen(OLED_Handle_t *oled);
void            OLED_ShowCalibrationProgress(OLED_Handle_t *oled, uint8_t percent);
void            OLED_ShowDashboard(OLED_Handle_t *oled, const OLED_DashboardData_t *dash);
void            OLED_ShowFallAlert(OLED_Handle_t *oled);

#ifdef __cplusplus
}
#endif

#endif /* SSD1306_H */