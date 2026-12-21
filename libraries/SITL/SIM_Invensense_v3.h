#pragma once

#include "SIM_I2CDevice.h"

namespace SITL {

class InvensenseV3DevReg : public I2CRegEnum {
public:
    static const uint8_t WHOAMI        = 0x75;
    // static const uint8_t INT_CONFIG    = 0x14;
    static const uint8_t FIFO_CONFIG   = 0x16;
    static const uint8_t PWR_MGMT0     = 0x4e;
    static const uint8_t GYRO_CONFIG0  = 0x4f;
    static const uint8_t ACCEL_CONFIG0 = 0x50;
    static const uint8_t FIFO_CONFIG1  = 0x5f;
    // static const uint8_t FIFO_CONFIG2  = 0x60;
    // static const uint8_t FIFO_CONFIG3  = 0x61;
    // static const uint8_t INT_SOURCE0   = 0x65;
    static const uint8_t SIGNAL_PATH_RESET = 0x4b;
    static const uint8_t INTF_CONFIG0  = 0x4c;
    static const uint8_t FIFO_COUNTH   = 0x2e;
    static const uint8_t FIFO_DATA     = 0x30;
    static const uint8_t BANK_SEL      = 0x76;
};

// registers in user banks 1 and 2 (ICM-40609-D DS-000330 sections 12.2, 12.3)
class InvensenseV3Bank1Reg : public I2CRegEnum {
public:
    static const uint8_t GYRO_CONFIG_STATIC2 = 0x0b;
    static const uint8_t GYRO_CONFIG_STATIC3 = 0x0c;
    static const uint8_t GYRO_CONFIG_STATIC4 = 0x0d;
    static const uint8_t GYRO_CONFIG_STATIC5 = 0x0e;
};

class InvensenseV3Bank2Reg : public I2CRegEnum {
public:
    static const uint8_t ACCEL_CONFIG_STATIC2 = 0x03;
    static const uint8_t ACCEL_CONFIG_STATIC3 = 0x04;
    static const uint8_t ACCEL_CONFIG_STATIC4 = 0x05;
};

class InvensenseV3 : public I2CDevice, protected I2CRegisters_8Bit
{
public:
    void init() override {
        add_register("WHOAMI", InvensenseV3DevReg::WHOAMI, I2CRegisters::RegMode::RDONLY);
        add_register("FIFO_CONFIG", InvensenseV3DevReg::FIFO_CONFIG, I2CRegisters::RegMode::RDWR);
        add_register("FIFO_CONFIG1", InvensenseV3DevReg::FIFO_CONFIG1, I2CRegisters::RegMode::RDWR);
        add_register("INTF_CONFIG0", InvensenseV3DevReg::INTF_CONFIG0, I2CRegisters::RegMode::RDWR);
        add_register("SIGNAL_PATH_RESET", InvensenseV3DevReg::SIGNAL_PATH_RESET, I2CRegisters::RegMode::RDWR);
        add_register("PWR_MGMT0", InvensenseV3DevReg::PWR_MGMT0, I2CRegisters::RegMode::RDWR);
        add_register("GYRO_CONFIG0", InvensenseV3DevReg::GYRO_CONFIG0, I2CRegisters::RegMode::RDWR);
        add_register("ACCDEL_CONFIG0", InvensenseV3DevReg::ACCEL_CONFIG0, I2CRegisters::RegMode::RDWR);

        // sample count!
        add_block("FIFO_COUNTH", InvensenseV3DevReg::FIFO_COUNTH, 2, I2CRegisters::RegMode::RDONLY);

        add_fifo("FIFO_DATA", InvensenseV3DevReg::FIFO_DATA, I2CRegisters::RegMode::RDONLY);

        // REG_BANK_SEL is accessible from every bank
        current_bank = 0;
        add_register("BANK_SEL", InvensenseV3DevReg::BANK_SEL, I2CRegisters::RegMode::RDWR);
        for (auto &bank : banks) {
            bank.add_register("BANK_SEL", InvensenseV3DevReg::BANK_SEL, I2CRegisters::RegMode::RDWR);
        }

        user_bank(1).add_register("GYRO_CONFIG_STATIC2", InvensenseV3Bank1Reg::GYRO_CONFIG_STATIC2, I2CRegisters::RegMode::RDWR);
        user_bank(1).add_register("GYRO_CONFIG_STATIC3", InvensenseV3Bank1Reg::GYRO_CONFIG_STATIC3, I2CRegisters::RegMode::RDWR);
        user_bank(1).add_register("GYRO_CONFIG_STATIC4", InvensenseV3Bank1Reg::GYRO_CONFIG_STATIC4, I2CRegisters::RegMode::RDWR);
        user_bank(1).add_register("GYRO_CONFIG_STATIC5", InvensenseV3Bank1Reg::GYRO_CONFIG_STATIC5, I2CRegisters::RegMode::RDWR);

        user_bank(2).add_register("ACCEL_CONFIG_STATIC2", InvensenseV3Bank2Reg::ACCEL_CONFIG_STATIC2, I2CRegisters::RegMode::RDWR);
        user_bank(2).add_register("ACCEL_CONFIG_STATIC3", InvensenseV3Bank2Reg::ACCEL_CONFIG_STATIC3, I2CRegisters::RegMode::RDWR);
        user_bank(2).add_register("ACCEL_CONFIG_STATIC4", InvensenseV3Bank2Reg::ACCEL_CONFIG_STATIC4, I2CRegisters::RegMode::RDWR);
    }

    void update(const class Aircraft &aircraft) override;

    int rdwr(I2C::i2c_rdwr_ioctl_data *&data) override;

    // at full scale range
    virtual float accel_scale() const = 0;
    float gyro_scale() const { return (0.0174532f / 16.4f); }

protected:

    // register map of one of user banks 1-4; bank 0 is this object's own map
    class UserBank : public I2CRegisters_8Bit {
    public:
        using I2CRegisters::add_register;
    };

    UserBank &user_bank(uint8_t bank);

    void rdwr_store_register_value(uint8_t reg, uint8_t value) override;

private:

    static const uint8_t num_banks = 5;
    UserBank banks[num_banks-1];
    uint8_t current_bank;

    // follows a write to REG_BANK_SEL in any bank
    void select_bank(uint8_t value);

    // sets the FIFO_COUNTH block based on the number of samples in FIFO_DATA
    void update_sample_count();

    void assert_register_values();

    // put all samples up to the current time into the FIFO, as set by
    // the power mode, ODR and FIFO registers
    void take_samples();
    static uint32_t sample_period_ns(uint8_t config);
    bool fifo_stores_samples();

    // the gyro and the accel can be on without the other and can have
    // different ODRs, so each has its own sample times.  The last sample
    // stays when a sensor is switched off or the FIFO is emptied
    struct Sensor {
        uint64_t start_us;       // when it was switched on or its ODR was set
        uint64_t samples_made;   // since then
        uint64_t ready_us;       // no valid samples before this
        int16_t last_sample[3];
    };
    Sensor gyro;
    Sensor accel;
    static bool gyro_is_on(uint8_t power) { return (power & 0x0C) == 0x0C; }
    static bool accel_is_on(uint8_t power) { return (power & 0x03) == 0x03; }
    // typical values of the ICM-40609-D, not guaranteed (DS-000330 sections
    // 3.1 and 3.2).  That of the gyro is the time until its drive is ready;
    // that valid samples follow at once is an assumption
    static const uint32_t gyro_startup_us = 30000;
    static const uint32_t accel_startup_us = 10000;
    static void switch_on(Sensor &sensor, uint32_t startup_us);
    static void start_sample_times(Sensor &sensor);
    static uint64_t next_sample_ns(const Sensor &sensor, uint32_t period_ns);
    static void sample_until(Sensor &sensor, const int16_t (&motion)[3], uint64_t time_ns, uint32_t period_ns);

    void add_fifo(const char *name, uint8_t reg, I2CRegisters::RegMode mode);
    bool write_to_fifo(uint8_t fifo, uint8_t *value, uint8_t valuelen);

    int rdwr_fifo(I2C::i2c_rdwr_ioctl_data *&data);
    // the sensor keeps one packet of this free and has a read cache on
    // top, which are not modelled (DS-000330 section 6.3)
    static const uint16_t fifo_len = 2048;
    const char *fifoname[256];
    Bitmask<256> writable_fifos;
    Bitmask<256> readable_fifos;

    // 256 pointers-to-malloced-values:
    char *values[256];
    uint16_t value_lengths[256];

    // swiped from the driver:
    struct PACKED FIFOData {
        uint8_t header;
        int16_t accel[3];
        int16_t gyro[3];
        int8_t temperature;
        uint16_t timestamp;
    };

    // block support
    // for things that are larger than a register....
    int rdwr_block(I2C::i2c_rdwr_ioctl_data *&data);
    void add_block(const char *name, uint8_t addr, uint8_t len, I2CRegisters::RegMode mode);
    void set_block(uint8_t addr, uint8_t *value, uint8_t valuelen);

    const char *blockname[256];
    Bitmask<256> writable_blocks;
    Bitmask<256> readable_blocks;

    // 256 pointers-to-malloced-values:
    char *block_values[256];
    uint8_t block_value_lengths[256];
};

} // namespace SITL
