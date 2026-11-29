#include "sensor-drivers/ssd1306.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Compact 3x5 pixel masks for digits 0-9 (5 rows, bits 2..0 = left..right) */
static const uint8_t g_digit_3x5[10][5] = {
    {7, 5, 5, 5, 7}, /* 0 */
    {2, 6, 2, 2, 7}, /* 1 */
    {7, 1, 7, 4, 7}, /* 2 */
    {7, 1, 7, 1, 7}, /* 3 */
    {5, 5, 7, 1, 1}, /* 4 */
    {7, 4, 7, 1, 7}, /* 5 */
    {7, 4, 7, 5, 7}, /* 6 */
    {7, 1, 1, 2, 2}, /* 7 */
    {7, 5, 7, 5, 7}, /* 8 */
    {7, 5, 7, 1, 7}  /* 9 */
};

static Sensor_Status_t drv_to_sensor_status(Drv_Status_t st) {
    if (st == DRV_OK)      return SENSOR_OK;
    if (st == DRV_TIMEOUT) return SENSOR_ERR_TIMEOUT;
    if (st == DRV_BUSY)    return SENSOR_BUSY;
    if (st == DRV_PARAM)   return SENSOR_ERR_PARAM;
    return SENSOR_ERR_BUS;
}

static Sensor_Status_t oled_write_cmd(OLED_Handle_t *oled, uint8_t cmd) {
    Drv_Status_t st = I2C_MemWrite_Blocking(oled->bus, oled->dev_addr,
                                            OLED_CTRL_CMD_STREAM, &cmd, 1U);
    return drv_to_sensor_status(st);
}

static Sensor_Status_t oled_set_full_window(OLED_Handle_t *oled) {
    const uint8_t cmds[6] = {
        0x21U, 0x00U, (uint8_t)(OLED_WIDTH - 1U),
        0x22U, 0x00U, (uint8_t)((OLED_HEIGHT / 8U) - 1U)
    };
    Drv_Status_t st = I2C_MemWrite_Blocking(oled->bus, oled->dev_addr,
                                            OLED_CTRL_CMD_STREAM, cmds, 6U);
    return drv_to_sensor_status(st);
}

Sensor_Status_t OLED_Init(OLED_Handle_t *oled,
                          I2C_Bus_t *bus,
                          uint16_t dev_addr_8bit,
                          GPIO_TypeDef *res_port,
                          uint16_t res_pin) {
    if (oled == NULL || bus == NULL) return SENSOR_ERR_PARAM;

    memset(oled, 0, sizeof(OLED_Handle_t));
    oled->bus      = bus;
    oled->dev_addr = (dev_addr_8bit != 0U) ? dev_addr_8bit : OLED_I2C_ADDR_3C;
    oled->res_port = res_port;
    oled->res_pin  = res_pin;

    if (oled->res_port != NULL && oled->res_pin != 0U) {
        GPIO_EnablePortClock(oled->res_port);
        OLED_HardwareReset(oled);
    }

    /* Probe display with Display OFF command first */
    Sensor_Status_t st = oled_write_cmd(oled, 0xAEU);
    if (st != SENSOR_OK) return st;

    const uint8_t init_seq[] = {
        0x20U, 0x00U, /* Horizontal addressing mode */
        0xD5U, 0x80U, /* Display clock divide ratio */
        0xA8U, 0x3FU, /* Multiplex ratio = 64 */
        0xD3U, 0x00U, /* Display offset = 0 */
        0x40U,        /* Start line = 0 */
        0x8DU, 0x14U, /* Enable internal charge pump */
        0xA1U,        /* Segment remap */
        0xC8U,        /* COM output scan direction */
        0xDAU, 0x12U, /* COM pins hardware configuration */
        0x81U, 0xCFU, /* Contrast */
        0xD9U, 0xF1U, /* Pre-charge period */
        0xDBU, 0x40U, /* VCOMH deselect level */
        0xA4U,        /* Resume to RAM content display */
        0xA6U,        /* Normal (non-inverted) display */
        0xAFU         /* Display ON */
    };

    for (size_t i = 0U; i < sizeof(init_seq); i++) {
        st = oled_write_cmd(oled, init_seq[i]);
        if (st != SENSOR_OK) return st;
    }

    OLED_Clear(oled);
    return OLED_Flush_Blocking(oled);
}

void OLED_HardwareReset(OLED_Handle_t *oled) {
    if (oled == NULL || oled->res_port == NULL || oled->res_pin == 0U) return;
    GPIO_WritePin(oled->res_port, oled->res_pin, GPIO_PIN_RESET);
    Delay_ms(10U);
    GPIO_WritePin(oled->res_port, oled->res_pin, GPIO_PIN_SET);
    Delay_ms(10U);
}

Sensor_Status_t OLED_DisplayOn(OLED_Handle_t *oled) {
    return (oled != NULL) ? oled_write_cmd(oled, 0xAFU) : SENSOR_ERR_PARAM;
}

Sensor_Status_t OLED_DisplayOff(OLED_Handle_t *oled) {
    return (oled != NULL) ? oled_write_cmd(oled, 0xAEU) : SENSOR_ERR_PARAM;
}

Sensor_Status_t OLED_SetContrast(OLED_Handle_t *oled, uint8_t contrast) {
    if (oled == NULL) return SENSOR_ERR_PARAM;
    Sensor_Status_t st = oled_write_cmd(oled, 0x81U);
    return (st != SENSOR_OK) ? st : oled_write_cmd(oled, contrast);
}

Sensor_Status_t OLED_SetInvert(OLED_Handle_t *oled, bool invert) {
    return (oled != NULL) ? oled_write_cmd(oled, invert ? 0xA7U : 0xA6U) : SENSOR_ERR_PARAM;
}

Sensor_Status_t OLED_SetOrientation(OLED_Handle_t *oled, OLED_Orientation_t orient) {
    if (oled == NULL) return SENSOR_ERR_PARAM;
    Sensor_Status_t st = oled_write_cmd(oled, (orient == OLED_ORIENT_NORMAL) ? 0xA1U : 0xA0U);
    return (st != SENSOR_OK) ? st : oled_write_cmd(oled, (orient == OLED_ORIENT_NORMAL) ? 0xC8U : 0xC0U);
}

void OLED_Clear(OLED_Handle_t *oled) {
    OLED_Fill(oled, OLED_COLOR_BLACK);
}

void OLED_Fill(OLED_Handle_t *oled, OLED_Color_t color) {
    if (oled == NULL) return;
    memset(oled->framebuffer, (color == OLED_COLOR_WHITE) ? 0xFF : 0x00, OLED_FB_SIZE);
    oled->is_dirty = true;
}

Sensor_Status_t OLED_BeginFlush(OLED_Handle_t *oled) {
    if (oled == NULL) return SENSOR_ERR_PARAM;
    if (oled->busy) return SENSOR_BUSY;
    Sensor_Status_t st = oled_set_full_window(oled);
    if (st != SENSOR_OK) return st;
    oled->flush_offset = 0U;
    oled->busy = true;
    return SENSOR_OK;
}

Sensor_Status_t OLED_FlushChunk(OLED_Handle_t *oled) {
    if (oled == NULL || !oled->busy) return SENSOR_ERR_PARAM;
    const uint16_t chunk = 32U;
    const Drv_Status_t st = I2C_MemWrite_Blocking(oled->bus, oled->dev_addr, OLED_CTRL_DATA_STREAM,
                                                &oled->framebuffer[oled->flush_offset], chunk);
    if (st != DRV_OK) {
        oled->busy = false;
        return drv_to_sensor_status(st);
    }
    oled->flush_offset += chunk;
    if (oled->flush_offset == OLED_FB_SIZE) {
        oled->busy = false;
        oled->is_dirty = false;
    }
    return SENSOR_OK;
}

Sensor_Status_t OLED_Flush_Blocking(OLED_Handle_t *oled) {
    Sensor_Status_t st = OLED_BeginFlush(oled);
    while (st == SENSOR_OK && oled->busy) st = OLED_FlushChunk(oled);
    return st;
}

bool OLED_IsBusy(const OLED_Handle_t *oled) {
    return (oled != NULL) ? oled->busy : false;
}

void OLED_DrawPixel(OLED_Handle_t *oled, uint8_t x, uint8_t y, OLED_Color_t color) {
    if (oled == NULL || x >= OLED_WIDTH || y >= OLED_HEIGHT) return;
    uint16_t idx = (uint16_t)x + (uint16_t)(y / 8U) * OLED_WIDTH;
    uint8_t  bit = (uint8_t)(1U << (y % 8U));
    if (color == OLED_COLOR_WHITE) {
        oled->framebuffer[idx] |= bit;
    } else {
        oled->framebuffer[idx] &= (uint8_t)(~bit);
    }
    oled->is_dirty = true;
}

void OLED_DrawLine(OLED_Handle_t *oled, uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, OLED_Color_t color) {
    if (oled == NULL) return;
    int dx = abs((int)x1 - (int)x0);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = -abs((int)y1 - (int)y0);
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    int cx = x0, cy = y0;

    while (1) {
        OLED_DrawPixel(oled, (uint8_t)cx, (uint8_t)cy, color);
        if (cx == (int)x1 && cy == (int)y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; cx += sx; }
        if (e2 <= dx) { err += dx; cy += sy; }
    }
}

void OLED_DrawRect(OLED_Handle_t *oled, uint8_t x, uint8_t y, uint8_t w, uint8_t h, OLED_Color_t color) {
    if (oled == NULL || w == 0U || h == 0U) return;
    OLED_DrawLine(oled, x, y, (uint8_t)(x + w - 1U), y, color);
    OLED_DrawLine(oled, x, (uint8_t)(y + h - 1U), (uint8_t)(x + w - 1U), (uint8_t)(y + h - 1U), color);
    OLED_DrawLine(oled, x, y, x, (uint8_t)(y + h - 1U), color);
    OLED_DrawLine(oled, (uint8_t)(x + w - 1U), y, (uint8_t)(x + w - 1U), (uint8_t)(y + h - 1U), color);
}

void OLED_FillRect(OLED_Handle_t *oled, uint8_t x, uint8_t y, uint8_t w, uint8_t h, OLED_Color_t color) {
    if (oled == NULL) return;
    for (uint8_t j = 0U; j < h; j++) {
        for (uint8_t i = 0U; i < w; i++) {
            OLED_DrawPixel(oled, (uint8_t)(x + i), (uint8_t)(y + j), color);
        }
    }
}

void OLED_DrawBitmap(OLED_Handle_t *oled, uint8_t x, uint8_t y, const uint8_t *bitmap, uint8_t w, uint8_t h, OLED_Color_t color) {
    if (oled == NULL || bitmap == NULL) return;
    uint8_t byte_w = (uint8_t)((w + 7U) / 8U);
    for (uint8_t j = 0U; j < h; j++) {
        for (uint8_t i = 0U; i < w; i++) {
            if (bitmap[j * byte_w + (i / 8U)] & (0x80U >> (i % 8U))) {
                OLED_DrawPixel(oled, (uint8_t)(x + i), (uint8_t)(y + j), color);
            }
        }
    }
}

void OLED_SetCursor(OLED_Handle_t *oled, uint8_t x, uint8_t y) {
    if (oled == NULL) return;
    oled->cursor_x = x;
    oled->cursor_y = y;
}

char OLED_WriteChar(OLED_Handle_t *oled, char ch, const OLED_Font_t *font, OLED_Color_t color) {
    if (oled == NULL || font == NULL || font->data == NULL) return 0;
    if ((uint8_t)ch < 32U || (uint8_t)ch > 126U) return 0;
    if ((oled->cursor_x + font->width) > OLED_WIDTH || (oled->cursor_y + font->height) > OLED_HEIGHT) return 0;

    for (uint8_t i = 0U; i < font->height; i++) {
        uint16_t row_bits = font->data[((uint16_t)(ch - 32) * font->height) + i];
        for (uint8_t j = 0U; j < font->width; j++) {
            OLED_Color_t px = ((row_bits << j) & 0x8000U)
                              ? color
                              : ((color == OLED_COLOR_WHITE) ? OLED_COLOR_BLACK : OLED_COLOR_WHITE);
            OLED_DrawPixel(oled, (uint8_t)(oled->cursor_x + j), (uint8_t)(oled->cursor_y + i), px);
        }
    }
    oled->cursor_x = (uint8_t)(oled->cursor_x + font->width);
    return ch;
}

char OLED_WriteString(OLED_Handle_t *oled, const char *str, const OLED_Font_t *font, OLED_Color_t color) {
    if (oled == NULL || str == NULL) return 0;
    while (*str != '\0') {
        if (OLED_WriteChar(oled, *str, font, color) != *str) return *str;
        str++;
    }
    return 0;
}

int OLED_Printf(OLED_Handle_t *oled, const OLED_Font_t *font, OLED_Color_t color, const char *fmt, ...) {
    if (oled == NULL || font == NULL || fmt == NULL) return -1;
    char buf[64];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    (void)OLED_WriteString(oled, buf, font, color);
    return n;
}

void OLED_DrawDigit3x5(OLED_Handle_t *oled, uint8_t x, uint8_t y, uint8_t digit, uint8_t scale) {
    if (oled == NULL || digit > 9U || scale == 0U) return;
    for (uint8_t row = 0U; row < 5U; row++) {
        uint8_t bits = g_digit_3x5[digit][row];
        for (uint8_t col = 0U; col < 3U; col++) {
            if ((bits >> (2U - col)) & 0x01U) {
                OLED_FillRect(oled,
                              (uint8_t)(x + col * scale),
                              (uint8_t)(y + row * scale),
                              scale, scale, OLED_COLOR_WHITE);
            }
        }
    }
}

void OLED_DrawNumber(OLED_Handle_t *oled, uint8_t x, uint8_t y, uint32_t value, uint8_t scale) {
    if (oled == NULL || scale == 0U) return;
    uint8_t digits[10];
    uint8_t count = 0U;
    if (value == 0U) {
        digits[count++] = 0U;
    } else {
        while (value > 0U && count < 10U) {
            digits[count++] = (uint8_t)(value % 10U);
            value /= 10U;
        }
    }
    uint8_t cx = x;
    for (int i = (int)count - 1; i >= 0; i--) {
        OLED_DrawDigit3x5(oled, cx, y, digits[i], scale);
        cx = (uint8_t)(cx + (4U * scale));
    }
}

void OLED_ShowBootScreen(OLED_Handle_t *oled) {
    if (oled == NULL) return;
    OLED_Clear(oled);
    OLED_DrawRect(oled, 0U, 0U, OLED_WIDTH, OLED_HEIGHT, OLED_COLOR_WHITE);
    OLED_DrawRect(oled, 4U, 4U, (uint8_t)(OLED_WIDTH - 8U), (uint8_t)(OLED_HEIGHT - 8U), OLED_COLOR_WHITE);
    /* Display "407" centered as a clean boot visual check */
    OLED_DrawNumber(oled, 40U, 22U, 407U, 4U);
}

void OLED_ShowCalibrationProgress(OLED_Handle_t *oled, uint8_t percent) {
    if (oled == NULL) return;
    if (percent > 100U) percent = 100U;
    OLED_Clear(oled);
    OLED_DrawNumber(oled, 46U, 10U, percent, 3U);
    OLED_DrawRect(oled, 14U, 40U, 100U, 14U, OLED_COLOR_WHITE);
    if (percent > 2U) {
        OLED_FillRect(oled, 16U, 42U, (uint8_t)(percent - 2U), 10U, OLED_COLOR_WHITE);
    }
}

void OLED_ShowDashboard(OLED_Handle_t *oled, const OLED_DashboardData_t *dash) {
    if (oled == NULL || dash == NULL) return;
    OLED_Clear(oled);
    OLED_DrawLine(oled, 0U, 26U, 127U, 26U, OLED_COLOR_WHITE);

    /* Top-left: BPM value (or dashed bar if no contact) */
    if (dash->hr_valid) {
        OLED_DrawNumber(oled, 4U, 6U, dash->bpm, 3U);
    } else {
        OLED_FillRect(oled, 6U, 14U, 14U, 3U, OLED_COLOR_WHITE);
        OLED_FillRect(oled, 24U, 14U, 14U, 3U, OLED_COLOR_WHITE);
    }

    /* Top-right: filled square = GPS fix, hollow square = no fix */
    if (dash->gps_fix) {
        OLED_FillRect(oled, 112U, 6U, 10U, 10U, OLED_COLOR_WHITE);
    } else {
        OLED_DrawRect(oled, 112U, 6U, 10U, 10U, OLED_COLOR_WHITE);
    }

    /* Bottom-left: step count; Bottom-right: activity state ID (0..7) */
    OLED_DrawNumber(oled, 4U, 36U, dash->step_count, 3U);
    OLED_DrawNumber(oled, 108U, 36U, (uint32_t)dash->activity, 3U);
}

void OLED_ShowFallAlert(OLED_Handle_t *oled) {
    if (oled == NULL) return;
    OLED_Fill(oled, OLED_COLOR_WHITE);
    OLED_FillRect(oled, 6U, 6U, (uint8_t)(OLED_WIDTH - 12U), (uint8_t)(OLED_HEIGHT - 12U), OLED_COLOR_BLACK);
    /* Bold exclamation mark in center */
    OLED_FillRect(oled, 60U, 14U, 8U, 24U, OLED_COLOR_WHITE);
    OLED_FillRect(oled, 60U, 44U, 8U, 8U, OLED_COLOR_WHITE);
}
void OLED_DrawText(OLED_Handle_t *oled, uint8_t x, uint8_t y, const char *text, uint8_t scale) {
    static const uint8_t letters[26][5] = {
        {2,5,7,5,5},{6,5,6,5,6},{3,4,4,4,3},{6,5,5,5,6},{7,4,6,4,7},
        {7,4,6,4,4},{3,4,5,5,3},{5,5,7,5,5},{7,2,2,2,7},{1,1,1,5,2},
        {5,5,6,5,5},{4,4,4,4,7},{5,7,7,5,5},{5,7,7,7,5},{2,5,5,5,2},
        {6,5,6,4,4},{2,5,5,3,1},{6,5,6,5,5},{3,4,2,1,6},{7,2,2,2,2},
        {5,5,5,5,7},{5,5,5,5,2},{5,5,7,7,5},{5,5,2,5,5},{5,5,2,2,2},{7,1,2,4,7}
    };
    static const uint8_t dash[5] = {0,0,7,0,0};
    if (oled == NULL || text == NULL || scale == 0U || scale > 8U) return;
    for (unsigned left = x; *text != '\0' && left < OLED_WIDTH; ++text, left += 4U*scale) {
        const uint8_t *rows = NULL;
        if (*text >= 'A' && *text <= 'Z') rows = letters[*text - 'A'];
        else if (*text >= '0' && *text <= '9') rows = g_digit_3x5[*text - '0'];
        else if (*text == '-') rows = dash;
        if (rows == NULL) continue;
        for (unsigned row = 0; row < 5; ++row) {
            for (unsigned col = 0; col < 3; ++col) {
                if ((rows[row] & (4U >> col)) != 0U)
                    OLED_FillRect(oled, (uint8_t)(left + col*scale), (uint8_t)(y + row*scale),
                                  scale, scale, OLED_COLOR_WHITE);
            }
        }
    }
}
