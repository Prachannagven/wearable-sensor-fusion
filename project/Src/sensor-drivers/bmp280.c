#include "sensor-drivers/bmp280.h"

BusStatus bmp280_id(const Bmp280 *bmp, uint8_t *id)
{
    BusStatus status = bmp->io.read(bmp->io.context, 0u, 0xD0u, id, 1u);
    return status == BUS_OK && *id != 0x58u ? BUS_WRONG_ID : status;
}

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

BusStatus bmp280_init(Bmp280 *bmp, unsigned temp_os, unsigned pressure_os, unsigned filter)
{
    if (temp_os < 1u || pressure_os < 1u || temp_os > 5u || pressure_os > 5u || filter > 4u) {
        return BUS_INVALID;
    }
    uint8_t id, status_reg, data[24];
    RegisterIo io = bmp->io;
    BusStatus status = bmp280_id(bmp, &id);
    if (status == BUS_OK) status = io.read(io.context, 0u, 0xF3u, &status_reg, 1u);
    if (status != BUS_OK) return status;
    if (status_reg & 1u) return BUS_NOT_READY;
    status = io.read(io.context, 0u, 0x88u, data, sizeof data);
    if (status != BUS_OK) return status;

    bmp->t1 = le16(data);
    bmp->t2 = (int16_t)le16(data + 2);
    bmp->t3 = (int16_t)le16(data + 4);
    bmp->p1 = le16(data + 6);
    bmp->p2 = (int16_t)le16(data + 8);
    bmp->p3 = (int16_t)le16(data + 10);
    bmp->p4 = (int16_t)le16(data + 12);
    bmp->p5 = (int16_t)le16(data + 14);
    bmp->p6 = (int16_t)le16(data + 16);
    bmp->p7 = (int16_t)le16(data + 18);
    bmp->p8 = (int16_t)le16(data + 20);
    bmp->p9 = (int16_t)le16(data + 22);
    if (bmp->t1 == 0u || bmp->p1 == 0u || bmp->p1 == UINT16_MAX) return BUS_ERROR;

    status = register_write(io, 0u, 0xF4u, 0u);
    if (status == BUS_OK) status = register_write(io, 0u, 0xF5u, (uint8_t)(filter << 2));
    if (status == BUS_OK) {
        status = register_write(io, 0u, 0xF4u, (uint8_t)((temp_os << 5) | (pressure_os << 2) | 3u));
    }
    return status;
}

static uint32_t raw20(const uint8_t *p)
{
    return ((uint32_t)p[0] << 12) | ((uint32_t)p[1] << 4) | (p[2] >> 4);
}

BusStatus bmp280_sample(const Bmp280 *bmp, uint32_t now, BaroSample *sample)
{
    sample->time = (SampleTime){now, false};
    uint8_t data[6];
    BusStatus status = bmp->io.read(bmp->io.context, 0u, 0xF7u, data, sizeof data);
    if (status != BUS_OK) return status;
    uint32_t t = raw20(data + 3), p = raw20(data);
    if (t == 0x80000u || p == 0x80000u) return BUS_NOT_READY;

    /* Bosch datasheet compensation, evaluated in single precision. */
    float delta = (float)t / 16384.0f - (float)bmp->t1 / 1024.0f;
    float delta2 = (float)t / 131072.0f - (float)bmp->t1 / 8192.0f;
    float fine = delta * bmp->t2 + delta2 * delta2 * bmp->t3;
    float a = fine / 2.0f - 64000.0f;
    float b = a * a * bmp->p6 / 32768.0f;
    b = (b + a * bmp->p5 * 2.0f) / 4.0f + bmp->p4 * 65536.0f;
    a = (1.0f + (bmp->p3 * a * a / 524288.0f + bmp->p2 * a) /
                (524288.0f * 32768.0f)) * bmp->p1;
    if (a < 1.0f) return BUS_ERROR;
    float pressure = (1048576.0f - (float)p - b / 4096.0f) * 6250.0f / a;
    pressure += (bmp->p9 * pressure * pressure / 2147483648.0f +
                 bmp->p8 * pressure / 32768.0f + bmp->p7) / 16.0f;
    if (pressure < 30000.0f || pressure > 110000.0f) return BUS_ERROR;
    sample->temperature_c = fine / 5120.0f;
    sample->pressure_pa = pressure;
    sample->time.valid = true;
    return BUS_OK;
}
