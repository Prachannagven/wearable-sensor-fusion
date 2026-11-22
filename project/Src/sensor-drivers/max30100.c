#include "sensor-drivers/max30100.h"

BusStatus max30100_id(const Max30100 *ppg, uint8_t *id)
{
    BusStatus status = ppg->io.read(ppg->io.context, ppg->address, 0xFFu, id, 1u);
    return status == BUS_OK && *id != 0x11u ? BUS_WRONG_ID : status;
}

static BusStatus clear_fifo(const Max30100 *ppg)
{
    const uint8_t zero[3] = {0};
    return ppg->io.write(ppg->io.context, ppg->address, 0x02u, zero, sizeof zero);
}

BusStatus max30100_init(Max30100 *ppg, uint8_t red_current, uint8_t ir_current)
{
    if (red_current > 15u || ir_current > 15u) return BUS_INVALID;
    uint8_t id;
    BusStatus s = max30100_id(ppg, &id);
    RegisterIo io = ppg->io;
    uint8_t address = ppg->address;
    if (s == BUS_OK) s = register_write(io, address, 0x06u, 0x80u);
    if (s == BUS_OK) s = clear_fifo(ppg);
    if (s == BUS_OK) s = register_write(io, address, 0x07u, 0x47u);
    if (s == BUS_OK) s = register_write(io, address, 0x09u,
                                       (uint8_t)((red_current << 4) | ir_current));
    if (s == BUS_OK) s = register_write(io, address, 0x06u, 0x03u);
    return s;
}

BusStatus max30100_pending(Max30100 *ppg, uint8_t *pending)
{
    *pending = 0;
    uint8_t pointers[3];
    BusStatus s = ppg->io.read(ppg->io.context, ppg->address, 0x02u, pointers, sizeof pointers);
    if (s != BUS_OK) return s;
    if (pointers[1] & 15u) {
        ppg->lost += (pointers[1] & 15u) + 16u;
        s = clear_fifo(ppg);
        return s == BUS_OK ? BUS_OVERRUN : s;
    }
    *pending = (uint8_t)((pointers[0] - pointers[2]) & 15u);
    return BUS_OK;
}

BusStatus max30100_sample(const Max30100 *ppg, uint32_t ms, PpgSample *sample)
{
    sample->time = (SampleTime){ms, false};
    uint8_t data[4];
    BusStatus s = ppg->io.read(ppg->io.context, ppg->address, 0x05u, data, sizeof data);
    if (s != BUS_OK) return s;
    sample->ir = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    sample->red = (uint16_t)(((uint16_t)data[2] << 8) | data[3]);
    sample->time.valid = true;
    return BUS_OK;
}
