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

Sensor_Status_t DisplayManager_Render(OLED_Handle_t *oled, const SystemState_t *s) {
    if (OLED_IsBusy(oled)) return SENSOR_BUSY;
    OLED_Clear(oled);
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
