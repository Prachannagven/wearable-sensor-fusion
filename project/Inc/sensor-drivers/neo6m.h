#ifndef SENSOR_NEO6M_H
#define SENSOR_NEO6M_H
#include "app_types.h"

typedef struct {
    char sentence[83];
    uint8_t length;
    bool collecting;
    uint32_t good_sentences, rejected, speed_ms;
    GpsFix fix;
} Neo6m;
/* Returns true when a checksum-valid, supported sentence updates the fix. */
bool neo6m_feed(Neo6m *gps, uint8_t byte, uint32_t now);
void neo6m_expire(Neo6m *gps, uint32_t now, uint32_t maximum_age);
#endif
