#ifndef DISPLAY_MANAGER_H
#define DISPLAY_MANAGER_H
#include "sensor-drivers/ssd1306.h"

/* Begin a new screen from a foreground snapshot. Service one chunk per call. */
Sensor_Status_t DisplayManager_Render(OLED_Handle_t *oled, const SystemState_t *state);
Sensor_Status_t DisplayManager_Service(OLED_Handle_t *oled);
#endif
