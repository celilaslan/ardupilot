#include <AP_gtest.h>

#include <SITL/SIM_ICM40609.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if AP_SIM_ICM40609_ENABLED

using namespace SITL;

// register addresses and reset values from ICM-40609-D datasheet DS-000330 Rev 1.2
static const uint8_t REG_BANK_SEL = 0x76;                 // all banks, section 13.51
static const uint8_t REG_FIFO_COUNTH = 0x2E;              // bank 0
static const uint8_t REG_B1_GYRO_CONFIG_STATIC2 = 0x0B;   // bank 1, reset 0x03, section 14.2
static const uint8_t REG_B1_GYRO_CONFIG_STATIC3 = 0x0C;   // bank 1, reset 0x3F, section 14.3
static const uint8_t REG_B2_ACCEL_CONFIG_STATIC2 = 0x03;  // bank 2, reset 0x7F, section 15.1

// the messages the SITL HAL sends for a one-register write: [reg, value]
static int write_reg(I2CDevice &dev, uint8_t reg, uint8_t value)
{
    uint8_t buf[2] { reg, value };
    I2C::i2c_msg msgs[1] {};
    msgs[0].buf = buf;
    msgs[0].len = sizeof(buf);
    I2C::i2c_rdwr_ioctl_data transfer { msgs, 1 };
    I2C::i2c_rdwr_ioctl_data *data = &transfer;
    return dev.rdwr(data);
}

// the messages the SITL HAL sends for a read: [reg], then len bytes back
static int read_regs(I2CDevice &dev, uint8_t reg, uint8_t *out, uint16_t len)
{
    I2C::i2c_msg msgs[2] {};
    msgs[0].buf = &reg;
    msgs[0].len = 1;
    msgs[1].flags = I2C_M_RD;
    msgs[1].buf = out;
    msgs[1].len = len;
    I2C::i2c_rdwr_ioctl_data transfer { msgs, 2 };
    I2C::i2c_rdwr_ioctl_data *data = &transfer;
    return dev.rdwr(data);
}

class InvensenseV3Banks : public ::testing::Test {
protected:
    void SetUp() override {
        imu.init();
    }

    SITL::ICM40609 imu{};
};

TEST_F(InvensenseV3Banks, BankSelReadsZeroAfterReset)
{
    uint8_t value = 0xFF;
    EXPECT_EQ(read_regs(imu, REG_BANK_SEL, &value, 1), 0);
    EXPECT_EQ(value, 0x00);
}

TEST_F(InvensenseV3Banks, BankSelReadableInEveryBank)
{
    for (uint8_t bank = 0; bank <= 4; bank++) {
        EXPECT_EQ(write_reg(imu, REG_BANK_SEL, bank), 0);
        uint8_t value = 0xFF;
        EXPECT_EQ(read_regs(imu, REG_BANK_SEL, &value, 1), 0);
        EXPECT_EQ(value, bank);
    }
}

TEST_F(InvensenseV3Banks, Bank1ResetValue)
{
    EXPECT_EQ(write_reg(imu, REG_BANK_SEL, 1), 0);
    uint8_t value = 0xFF;
    EXPECT_EQ(read_regs(imu, REG_B1_GYRO_CONFIG_STATIC2, &value, 1), 0);
    EXPECT_EQ(value, 0x03);
}

TEST_F(InvensenseV3Banks, Bank0DoesNotSeeBank1)
{
    EXPECT_EQ(write_reg(imu, REG_BANK_SEL, 1), 0);
    EXPECT_EQ(write_reg(imu, REG_BANK_SEL, 0), 0);
    uint8_t value = 0xFF;
    EXPECT_EQ(read_regs(imu, REG_B1_GYRO_CONFIG_STATIC2, &value, 1), -1);
}

TEST_F(InvensenseV3Banks, Bank1WritePersistsAcrossBankSwitch)
{
    // 0x06 is the GYRO_AAF_DELT the driver writes for 1 kHz; reset value is 0x3F
    EXPECT_EQ(write_reg(imu, REG_BANK_SEL, 1), 0);
    EXPECT_EQ(write_reg(imu, REG_B1_GYRO_CONFIG_STATIC3, 0x06), 0);
    EXPECT_EQ(write_reg(imu, REG_BANK_SEL, 0), 0);
    EXPECT_EQ(write_reg(imu, REG_BANK_SEL, 1), 0);
    uint8_t value = 0xFF;
    EXPECT_EQ(read_regs(imu, REG_B1_GYRO_CONFIG_STATIC3, &value, 1), 0);
    EXPECT_EQ(value, 0x06);
}

TEST_F(InvensenseV3Banks, SameAddressDiffersBetweenBanks)
{
    // 0x03 is ACCEL_CONFIG_STATIC2 in bank 2; in bank 1 it is SENSOR_CONFIG0,
    // which the emulator does not model yet
    uint8_t value = 0xFF;
    EXPECT_EQ(write_reg(imu, REG_BANK_SEL, 2), 0);
    EXPECT_EQ(read_regs(imu, REG_B2_ACCEL_CONFIG_STATIC2, &value, 1), 0);
    EXPECT_EQ(value, 0x7F);
    EXPECT_EQ(write_reg(imu, REG_BANK_SEL, 1), 0);
    EXPECT_EQ(read_regs(imu, REG_B2_ACCEL_CONFIG_STATIC2, &value, 1), -1);
}

TEST_F(InvensenseV3Banks, FifoCountOnlyInBank0)
{
    uint8_t count[2] {};
    EXPECT_EQ(write_reg(imu, REG_BANK_SEL, 1), 0);
    EXPECT_EQ(read_regs(imu, REG_FIFO_COUNTH, count, sizeof(count)), -1);
    EXPECT_EQ(write_reg(imu, REG_BANK_SEL, 0), 0);
    EXPECT_EQ(read_regs(imu, REG_FIFO_COUNTH, count, sizeof(count)), 0);
}

#endif  // AP_SIM_ICM40609_ENABLED

AP_GTEST_MAIN()
