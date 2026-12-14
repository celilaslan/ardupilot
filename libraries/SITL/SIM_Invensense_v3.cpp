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

    const uint32_t period_ns = sample_period_ns();
    if (period_ns == 0) {
        return;
    }
    const uint64_t samples_due = (AP_HAL::micros64() - odr_start_us) * 1000 / period_ns;
    if (!fifo_stores_samples()) {
        samples_made = samples_due;
        return;
    }

    const SIM *sitl = AP::sitl();
    const int16_t xAccel = sitl->state.xAccel / accel_scale();
    const int16_t yAccel = sitl->state.yAccel / accel_scale();
    const int16_t zAccel = sitl->state.zAccel / accel_scale();

    const int16_t p = radians(sitl->state.rollRate) / gyro_scale();
    const int16_t q = radians(sitl->state.pitchRate) / gyro_scale();
    const int16_t r = radians(sitl->state.yawRate) / gyro_scale();

    struct FIFOData new_data  {
        0x68,
        { xAccel, yAccel, zAccel },
        { p, q, r },
        21,  // temperature
        0    // timestamp, below
    };

    // an ODR above the simulation rate gives several samples per step.
    // They all carry the motion of this step, there is nothing between
    while (samples_made < samples_due) {
        samples_made++;
        new_data.timestamp = odr_start_us + samples_made * period_ns / 1000;
        if (!write_to_fifo(InvensenseV3DevReg::FIFO_DATA, (uint8_t*)&new_data, sizeof(new_data))) {
            // the FIFO stops when full, these samples are lost
            samples_made = samples_due;
        }
    }
}

// time between samples, or zero if the sensors are off
uint32_t SITL::InvensenseV3::sample_period_ns()
{
    const uint8_t power = get_register(InvensenseV3DevReg::PWR_MGMT0);
    if ((power & 0x0F) == 0) {
        return 0;
    }
    if (power != 0x0F) {
        AP_HAL::panic("InvensenseV3: power mode 0x%02x is not modelled", (unsigned)power);
    }

    const uint8_t gyro_config = get_register(InvensenseV3DevReg::GYRO_CONFIG0);
    const uint8_t accel_config = get_register(InvensenseV3DevReg::ACCEL_CONFIG0);
    if (gyro_config != accel_config) {
        AP_HAL::panic("InvensenseV3: different gyro (0x%02x) and accel (0x%02x) settings are not modelled",
                      (unsigned)gyro_config, (unsigned)accel_config);
    }
    switch (gyro_config) {
    // the rates the driver uses, at full scale range
    case 0x03:
        return 125000;   // 8 kHz
    case 0x04:
        return 250000;   // 4 kHz
    case 0x05:
        return 500000;   // 2 kHz
    case 0x06:
        return 1000000;  // 1 kHz
    }
    AP_HAL::panic("InvensenseV3: ODR and range setting 0x%02x is not modelled", (unsigned)gyro_config);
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
    case InvensenseV3DevReg::PWR_MGMT0:
    case InvensenseV3DevReg::GYRO_CONFIG0:
    case InvensenseV3DevReg::ACCEL_CONFIG0:
        if (value != get_register(reg)) {
            odr_start_us = AP_HAL::micros64();
            samples_made = 0;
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
        { InvensenseV3DevReg::PWR_MGMT0, 0x0f },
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
