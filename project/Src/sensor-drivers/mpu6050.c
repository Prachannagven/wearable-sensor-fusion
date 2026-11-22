#include "sensor-drivers/mpu6050.h"

BusStatus mpu6050_id(const Mpu6050 *mpu, uint8_t *id)
{
    BusStatus status = mpu->io.read(mpu->io.context, mpu->address, 0x75u, id, 1u);
    return status == BUS_OK && *id != 0x68u ? BUS_WRONG_ID : status;
}

BusStatus mpu6050_init(Mpu6050 *mpu, unsigned accel_range, unsigned gyro_range,
                       uint8_t dlpf, uint8_t divider)
{
    if (accel_range > 3u || gyro_range > 3u || dlpf > 6u) return BUS_INVALID;
    uint8_t id;
    BusStatus status = mpu6050_id(mpu, &id);
    RegisterIo io = mpu->io;
    if (status == BUS_OK) status = register_write(io, mpu->address, 0x6Bu, 0x01u);
    const uint8_t config[] = {divider, dlpf, (uint8_t)(gyro_range << 3), (uint8_t)(accel_range << 3)};
    if (status == BUS_OK) status = io.write(io.context, mpu->address, 0x19u, config, sizeof config);
    if (status == BUS_OK) status = register_write(io, mpu->address, 0x38u, 0x01u);
    mpu->accel_scale = (float)(2u << accel_range) / 32768.0f;
    mpu->gyro_scale = (float)(250u << gyro_range) / 32768.0f;
    return status;
}

static int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

BusStatus mpu6050_sample(const Mpu6050 *mpu, uint32_t now, ImuSample *sample)
{
    sample->time = (SampleTime){now, false};
    uint8_t data[15];
    BusStatus status = mpu->io.read(mpu->io.context, mpu->address, 0x3Au, data, sizeof data);
    if (status != BUS_OK) return status;
    if (!(data[0] & 1u)) return BUS_NOT_READY;
    sample->accel = (Vec3){be16(data + 1) * mpu->accel_scale,
                           be16(data + 3) * mpu->accel_scale,
                           be16(data + 5) * mpu->accel_scale};
    sample->gyro = (Vec3){be16(data + 9) * mpu->gyro_scale - mpu->gyro_bias.x,
                          be16(data + 11) * mpu->gyro_scale - mpu->gyro_bias.y,
                          be16(data + 13) * mpu->gyro_scale - mpu->gyro_bias.z};
    sample->time.valid = true;
    return BUS_OK;
}
