#include "app/display_manager.h"

static const char *activity_label(Activity_State_t state) {
    switch (state) {
        case ACT_STANDING_STILL: return "STILL";
        case ACT_WALKING: return "WALK";
        case ACT_RUNNING: return "RUN";
        case ACT_WALKING_UPSTAIRS: return "UPSTAIRS";
        case ACT_WALKING_DOWNSTAIRS: return "DOWNSTAIRS";
        default: return "UNKNOWN";
    }
}

static void draw_gps_status(OLED_Handle_t *oled, const GPS_Data_t *gps) {
    static const uint8_t pin[] = {0x3CU, 0x42U, 0x81U, 0x99U, 0x99U, 0x42U, 0x24U, 0x18U, 0x08U};
    OLED_DrawBitmap(oled, 104U, 3U, pin, 8U, sizeof(pin), OLED_COLOR_WHITE);
    OLED_DrawNumber(oled, 116U, 3U, gps->satellites_in_view, 1U);
    if (gps->fix_valid) {
        OLED_DrawLine(oled, 116U, 13U, 118U, 15U, OLED_COLOR_WHITE);
        OLED_DrawLine(oled, 118U, 15U, 123U, 10U, OLED_COLOR_WHITE);
    } else {
        OLED_DrawLine(oled, 116U, 10U, 121U, 15U, OLED_COLOR_WHITE);
        OLED_DrawLine(oled, 121U, 10U, 116U, 15U, OLED_COLOR_WHITE);
    }
}

Sensor_Status_t DisplayManager_Render(OLED_Handle_t *oled, const SystemState_t *s) {
    if (OLED_IsBusy(oled)) return SENSOR_BUSY;
    OLED_Clear(oled);
    draw_gps_status(oled, &s->gps);
    OLED_DrawText(oled, 4U, 3U, "BPM", 2U);
    if (s->last_bpm != 0U) {
        OLED_DrawNumber(oled, 38U, 3U, s->last_bpm, 2U);
        if (s->heart_rate.valid)
            OLED_FillRect(oled, s->last_bpm < 100U ? 54U : 62U, 7U, 3U, 3U, OLED_COLOR_WHITE);
    } else {
        OLED_DrawText(oled, 38U, 3U, "--", 2U);
    }
    OLED_DrawText(oled, 4U, 18U, "STEPS", 2U);
    OLED_DrawNumber(oled, 48U, 18U, s->motion.step_count, 2U);
    OLED_DrawText(oled, 4U, 33U, activity_label(s->classification.activity), 2U);
    if (s->classification.fall_state == FALL_STATE_ALERT_ACTIVE)
        OLED_DrawText(oled, 4U, 49U, "FALL ALERT", 2U);
    return OLED_BeginFlush(oled);
}

Sensor_Status_t DisplayManager_Service(OLED_Handle_t *oled) {
    return OLED_IsBusy(oled) ? OLED_FlushChunk(oled) : SENSOR_OK;
}
