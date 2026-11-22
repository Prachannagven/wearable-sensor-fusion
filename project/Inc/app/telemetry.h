#ifndef APP_TELEMETRY_H
#define APP_TELEMETRY_H
#include "app_types.h"
#include <stddef.h>
typedef bool (*TelemetrySend)(void *context, const char *data, size_t size);
typedef struct { void *context; TelemetrySend send; } Telemetry;
bool telemetry_header(Telemetry transport);
bool telemetry_state(Telemetry transport, const SystemState *state);
bool telemetry_probe(Telemetry transport, uint32_t now, const unsigned *values, size_t n);
#endif
