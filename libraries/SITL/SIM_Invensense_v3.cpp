#include "SIM_Invensense_v3.h"

#include <stdio.h>

void SITL::InvensenseV3::update(const class Aircraft &aircraft)
{
    // catch each step's motion, also when nobody uses the bus
    take_samples();
}

void SITL::InvensenseV3::take_samples()
{
    ASSERT_STORAGE_SIZE(FIFOData, 16);

    const uint8_t power = get_register(InvensenseV3DevReg::PWR_MGMT0);
    const bool gyro_on = gyro_is_on(power);
    const bool accel_on = accel_is_on(power);
    const uint8_t gyro_mode = (power >> 2) & 0x03;
    const uint8_t accel_mode = power & 0x03;
    if (gyro_mode == 1 || gyro_mode == 2 || accel_mode == 2 ||
        ((gyro_on || accel_on) && (power & 0xF0) != 0)) {
        // gyro standby, accel low power mode, no temperature sensor
        AP_HAL::panic("InvensenseV3: power mode 0x%02x is not modelled", (unsigned)power);
    }
    if (!gyro_on && !accel_on) {
        return;
    }
    const uint64_t now_ns = AP_HAL::micros64() * 1000;
    const SIM *sitl = AP::sitl();

    // the configuration of a sensor that is off does not matter.  Each range
    // is half of the one before; what does not fit stays at its end
    uint32_t gyro_period_ns = 0;
    int16_t gyro_motion[3] {};
    if (gyro_on) {
        const uint8_t config = get_register(InvensenseV3DevReg::GYRO_CONFIG0);
        gyro_period_ns = sample_period_ns(config);
        const float scale = gyro_scale() / (1U << (config >> 5));
        gyro_motion[0] = float_to_int16(radians(sitl->state.rollRate) / scale);
        gyro_motion[1] = float_to_int16(radians(sitl->state.pitchRate) / scale);
        gyro_motion[2] = float_to_int16(radians(sitl->state.yawRate) / scale);
    }
    uint32_t accel_period_ns = 0;
    int16_t accel_motion[3] {};
    if (accel_on) {
        const uint8_t config = get_register(InvensenseV3DevReg::ACCEL_CONFIG0);
        if ((config >> 5) > 3) {
            AP_HAL::panic("InvensenseV3: accel range setting 0x%02x is reserved", (unsigned)config);
        }
        accel_period_ns = sample_period_ns(config);
        const float scale = accel_scale() / (1U << (config >> 5));
        accel_motion[0] = float_to_int16(sitl->state.xAccel / scale);
        accel_motion[1] = float_to_int16(sitl->state.yAccel / scale);
        accel_motion[2] = float_to_int16(sitl->state.zAccel / scale);
    }

    // a packet comes with each sample of one of the sensors: the faster one,
    // or at the same ODR the one that has kept its sample times for longer.
    // The other adds its last sample, whether it is new or not: that is what
    // FIFO_HOLD_LAST_DATA_EN in INTF_CONFIG0 is for
    const bool gyro_is_faster = gyro_period_ns < accel_period_ns ||
                                (gyro_period_ns == accel_period_ns &&
                                 MAX(gyro.start_us, gyro.ready_us) < MAX(accel.start_us, accel.ready_us));

    // an ODR above the simulation rate gives several samples per step.
    // They all carry the motion of this step, there is nothing between
    while (true) {
        const uint64_t gyro_ns = gyro_on ? next_sample_ns(gyro, gyro_period_ns) : UINT64_MAX;
        const uint64_t accel_ns = accel_on ? next_sample_ns(accel, accel_period_ns) : UINT64_MAX;
        uint64_t packet_ns;
        if (gyro_on && accel_on) {
            // until the faster one is ready the packets come with the other
            if (gyro_is_faster) {
                packet_ns = accel_ns < gyro.ready_us * 1000 ? accel_ns : gyro_ns;
            } else {
                packet_ns = gyro_ns < accel.ready_us * 1000 ? gyro_ns : accel_ns;
            }
        } else {
            packet_ns = MIN(gyro_ns, accel_ns);
        }
        const uint64_t until_ns = MIN(packet_ns, now_ns);
        if (gyro_on) {
            sample_until(gyro, gyro_motion, until_ns, gyro_period_ns);
        }
        if (accel_on) {
            sample_until(accel, accel_motion, until_ns, accel_period_ns);
        }
        if (packet_ns > now_ns) {
            return;
        }
        if (!fifo_stores_samples()) {
            continue;
        }
        struct FIFOData new_data {
            0x68,
            { accel.last_sample[0], accel.last_sample[1], accel.last_sample[2] },
            { gyro.last_sample[0], gyro.last_sample[1], gyro.last_sample[2] },
            21,  // temperature
            uint16_t(packet_ns / 1000)
        };
        // the FIFO stops when full, then the packet is lost
        write_to_fifo(InvensenseV3DevReg::FIFO_DATA, (uint8_t*)&new_data, sizeof(new_data));
    }
}

void SITL::InvensenseV3::switch_on(Sensor &sensor, uint32_t startup_us)
{
    start_sample_times(sensor);
    sensor.ready_us = sensor.start_us + startup_us;
}

void SITL::InvensenseV3::start_sample_times(Sensor &sensor)
{
    sensor.start_us = AP_HAL::micros64();
    sensor.samples_made = 0;
}

// time of the next sample, or of the first valid one while the sensor is
// not ready
uint64_t SITL::InvensenseV3::next_sample_ns(const Sensor &sensor, uint32_t period_ns)
{
    uint64_t n = sensor.samples_made + 1;
    if (sensor.ready_us > sensor.start_us) {
        const uint64_t startup_ns = (sensor.ready_us - sensor.start_us) * 1000;
        n = MAX(n, (startup_ns + period_ns - 1) / period_ns);
    }
    return sensor.start_us * 1000 + n * period_ns;
}

void SITL::InvensenseV3::sample_until(Sensor &sensor, const int16_t (&motion)[3], uint64_t time_ns, uint32_t period_ns)
{
    if (time_ns < next_sample_ns(sensor, period_ns)) {
        return;
    }
    sensor.samples_made = (time_ns - sensor.start_us * 1000) / period_ns;
    memcpy(sensor.last_sample, motion, sizeof(sensor.last_sample));
}

// time between samples in low noise mode for a value of GYRO_CONFIG0 or
// ACCEL_CONFIG0, which have the same ODR codes
uint32_t SITL::InvensenseV3::sample_period_ns(uint8_t config)
{
    // without the range in bits 7:5
    switch (config & 0x1F) {
    case 0x01:
        return 31250;     // 32 kHz
    case 0x02:
        return 62500;     // 16 kHz
    case 0x03:
        return 125000;    // 8 kHz
    case 0x04:
        return 250000;    // 4 kHz
    case 0x05:
        return 500000;    // 2 kHz
    case 0x06:
        return 1000000;   // 1 kHz
    case 0x07:
        return 5000000;   // 200 Hz
    case 0x08:
        return 10000000;  // 100 Hz
    case 0x09:
        return 20000000;  // 50 Hz
    case 0x0A:
        return 40000000;  // 25 Hz
    case 0x0B:
        return 80000000;  // 12.5 Hz
    case 0x0F:
        return 2000000;   // 500 Hz
    }
    // reserved, or only for the accel in low power mode
    AP_HAL::panic("InvensenseV3: ODR setting 0x%02x is not modelled", (unsigned)config);
}

bool SITL::InvensenseV3::fifo_stores_samples()
{
    const uint8_t mode = get_register(InvensenseV3DevReg::FIFO_CONFIG) >> 6;
    if (mode == 0) {
        // bypass, the state after reset
        return false;
    }
    if (mode == 1) {
        AP_HAL::panic("InvensenseV3: FIFO stream mode is not modelled");
    }
    // without gyro and accel packets there are no FIFO writes
    return (get_register(InvensenseV3DevReg::FIFO_CONFIG1) & 0x03) != 0;
}

void SITL::InvensenseV3::rdwr_store_register_value(uint8_t reg, uint8_t value)
{
    switch (reg) {
    case InvensenseV3DevReg::SIGNAL_PATH_RESET:
        if (value & 0x02) {
            // FIFO_FLUSH
            value_lengths[InvensenseV3DevReg::FIFO_DATA] = 0;
            update_sample_count();
        }
        // write on clear, so it reads back as zero
        value = 0;
        break;
    case InvensenseV3DevReg::PWR_MGMT0: {
        // a sensor that stays on keeps its sample times
        const uint8_t old_power = get_register(reg);
        if (gyro_is_on(value) && !gyro_is_on(old_power)) {
            switch_on(gyro, gyro_startup_us);
        }
        if (accel_is_on(value) && !accel_is_on(old_power)) {
            switch_on(accel, accel_startup_us);
        }
        break;
    }
    case InvensenseV3DevReg::GYRO_CONFIG0:
        // a new ODR starts the sample times again, a new range does not.
        // Neither changes when the sensor is ready
        if (((value ^ get_register(reg)) & 0x0F) != 0) {
            start_sample_times(gyro);
        }
        break;
    case InvensenseV3DevReg::ACCEL_CONFIG0:
        if (((value ^ get_register(reg)) & 0x0F) != 0) {
            start_sample_times(accel);
        }
        break;
    }
    I2CRegisters_8Bit::rdwr_store_register_value(reg, value);
}

// assert_register_values ensures register states when we go to do
// various operations (e.g. reading from FIFO)
void SITL::InvensenseV3::assert_register_values()
{
    static const struct expected_register_values {
        uint8_t reg;
        uint8_t value;
    } expected[] {
        { InvensenseV3DevReg::FIFO_CONFIG, 0x80 },
        { InvensenseV3DevReg::FIFO_CONFIG1, 0x07 },
        { InvensenseV3DevReg::INTF_CONFIG0, 0xC0 },
    };
    for (const auto &stuff : expected) {
        assert_register_value(stuff.reg, stuff.value);
    }
}

int SITL::InvensenseV3::rdwr(I2C::i2c_rdwr_ioctl_data *&data)
{
    // drivers run after the clock has moved and before the next update().
    // Samples from before this transfer must not be affected by it
    take_samples();

    if (current_bank != 0) {
        // the FIFO and the sample count are in bank 0 only
        UserBank &bank = user_bank(current_bank);
        const int ret = bank.rdwr(data);
        select_bank(bank.get_register(InvensenseV3DevReg::BANK_SEL));
        return ret;
    }

    const uint8_t addr = data->msgs[0].buf[0];

    // see if it is a fifo...
    if (fifoname[addr] != nullptr) {
        return rdwr_fifo(data);
    }
    // see if it is a block...
    if (blockname[addr] != nullptr) {
        return rdwr_block(data);
    }

    const int ret = I2CRegisters_8Bit::rdwr(data);
    select_bank(get_register(InvensenseV3DevReg::BANK_SEL));
    return ret;
}

// the bank changes only after the transfer that wrote REG_BANK_SEL;
// later bytes of the same transfer still go to the old bank
void SITL::InvensenseV3::select_bank(uint8_t value)
{
    const uint8_t bank = value & 0x07;
    if (bank >= num_banks) {
        AP_HAL::panic("BANK_SEL: bank %u is reserved", (unsigned)bank);
    }
    current_bank = bank;

    // the selector reads back the same in every bank
    set_register(InvensenseV3DevReg::BANK_SEL, value);
    for (auto &b : banks) {
        b.set_register(InvensenseV3DevReg::BANK_SEL, value);
    }
}

SITL::InvensenseV3::UserBank &SITL::InvensenseV3::user_bank(uint8_t bank)
{
    if (bank == 0 || bank >= num_banks) {
        AP_HAL::panic("InvensenseV3: no user bank %u", (unsigned)bank);
    }
    return banks[bank-1];
}

int SITL::InvensenseV3::rdwr_fifo(I2C::i2c_rdwr_ioctl_data *&data)
{
    const uint8_t addr = data->msgs[0].buf[0];

    assert_register_values();

    // check for block/FIFO read/write bits and pieces
    if (data->nmsgs == 2) {
        if (data->msgs[0].flags != 0) {
            AP_HAL::panic("Unexpected flags");
        }
        if (data->msgs[1].flags != I2C_M_RD) {
            AP_HAL::panic("Unexpected flags");
        }

        const uint16_t len = data->msgs[1].len;
        if (len > value_lengths[addr]) {
            if (value_lengths[addr] != 0) {
                // we expect reads and writes into the fifo to be the same size
                AP_HAL::panic("Read of unexpected size");
            }
            return -1;
        }
        memcpy(data->msgs[1].buf, values[addr], len);
        memmove(values[addr], values[addr]+len, value_lengths[addr]-len);
        value_lengths[addr] -= len;
        if (addr == InvensenseV3DevReg::FIFO_DATA) {    // bit of a hack... callback?
            update_sample_count();
        }
        return 0;
    }
    return -1;
}

void SITL::InvensenseV3::add_fifo(const char *name, uint8_t reg, I2CRegisters::RegMode mode)
{
    // ::fprintf(stderr, "Adding fifo %u (0x%02x) (%s)\n", reg, reg, name);
    fifoname[reg] = name;
    if (mode == I2CRegisters::RegMode::RDONLY ||
        mode == I2CRegisters::RegMode::RDWR) {
        readable_fifos.set((uint8_t)reg);
    }
    if (mode == I2CRegisters::RegMode::WRONLY ||
        mode == I2CRegisters::RegMode::RDWR) {
        writable_fifos.set((uint8_t)reg);
    }

    values[reg] = (char*)malloc(fifo_len); // allocate the fifo...
    if (values[reg] == nullptr) {
        AP_HAL::panic("Failed to allocate FIFO...");
    }
}

void SITL::InvensenseV3::update_sample_count()
{
    if (value_lengths[InvensenseV3DevReg::FIFO_DATA] % sizeof(FIFOData)) {
        AP_HAL::panic("fifo data not multiple of sample size");
    }
    uint16_t samplecount = value_lengths[InvensenseV3DevReg::FIFO_DATA]/sizeof(FIFOData);
    set_block(InvensenseV3DevReg::FIFO_COUNTH, (uint8_t*)&samplecount, 2);
}

bool SITL::InvensenseV3::write_to_fifo(uint8_t fifo, uint8_t *value, uint8_t valuelen)
{
    if (fifoname[fifo] == nullptr) {
        AP_HAL::panic("Setting un-named fifo %u", fifo);
    }
    // ::fprintf(stderr, "Setting %u (0x%02x) (%s) to 0x%02x (%c)\n", (unsigned)reg, (unsigned)reg, regname[reg], (unsigned)value, value);
    if (valuelen == 0) {
        AP_HAL::panic("Zero-length values not permitted by spec");
    }
    if (values[fifo] == nullptr) {
        AP_HAL::panic("Write to unallocated FIFO");
    }
    if (value_lengths[fifo] + valuelen > fifo_len) {
        // ::fprintf(stderr, "dropped\n");  // this happens a lot at startup
        return false;  // just drop it
    }
    memcpy(&(values[fifo][value_lengths[fifo]]), value, valuelen);
    value_lengths[fifo] += valuelen;
    if (fifo == InvensenseV3DevReg::FIFO_DATA) {    // bit of a hack... callback?
        update_sample_count();
    }
    return true;
}



void SITL::InvensenseV3::add_block(const char *name, uint8_t addr, uint8_t len, I2CRegisters::RegMode mode)
{
    // ::fprintf(stderr, "Adding block %u (0x%02x) (%s)\n", addr, addr, name);
    blockname[addr] = name;
    block_values[addr] = (char*)malloc(len);
    block_value_lengths[addr] = len;
    if (block_values[addr] == nullptr) {
        AP_HAL::panic("Allocation failed for block (len=%u)", len);
    }
    if (mode == I2CRegisters::RegMode::RDONLY ||
        mode == I2CRegisters::RegMode::RDWR) {
        readable_blocks.set((uint8_t)addr);
    }
    if (mode == I2CRegisters::RegMode::WRONLY ||
        mode == I2CRegisters::RegMode::RDWR) {
        writable_blocks.set((uint8_t)addr);
    }
}

void SITL::InvensenseV3::set_block(uint8_t addr, uint8_t *value, uint8_t valuelen)
{
    if (blockname[addr] == nullptr) {
        AP_HAL::panic("Setting un-named block %u", addr);
    }
    if (valuelen != block_value_lengths[addr]) {
        AP_HAL::panic("Invalid block write got=%u want=%u", valuelen, block_value_lengths[addr]);
    }
    memcpy(block_values[addr], value, valuelen);
}

int SITL::InvensenseV3::rdwr_block(I2C::i2c_rdwr_ioctl_data *&data)
{
    const uint8_t addr = data->msgs[0].buf[0];

    // it is a block.
    if (data->nmsgs == 2) {
        // data read request
        if (data->msgs[0].flags != 0) {
            AP_HAL::panic("Unexpected flags");
        }
        if (data->msgs[1].flags != I2C_M_RD) {
            AP_HAL::panic("Unexpected flags");
        }

        if (data->msgs[1].len != block_value_lengths[addr]) {
            AP_HAL::panic("Block read length not equal to block length (got=%u want=%u)", data->msgs[1].len, block_value_lengths[addr]);
        }
        memcpy(&data->msgs[1].buf[0], block_values[addr], data->msgs[1].len);
        return 0;
    }

    if (data->nmsgs == 1) {
        // data write request
        if (data->msgs[0].flags != 0) {
            AP_HAL::panic("Unexpected flags");
        }
        AP_HAL::panic("block writes not implemented");
    }

    return -1;
}
