#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/I2CDevice.h>
#include <AP_HAL/SPIDevice.h>
#include <SITL/SIM_Aircraft.h>
#include <SITL/SITL.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if AP_SIM_ICM40609_ENABLED

/*
  the simulated ICM-40609 as a driver finds it: by name, through the HAL
 */

// the HAL passes its transfers to the simulation singleton
static SITL::SIM sim;

// bank 0 registers from ICM-40609-D datasheet DS-000330 Rev 1.2
static const uint8_t REG_FIFO_COUNTH = 0x2E;
static const uint8_t REG_PWR_MGMT0 = 0x4E;
static const uint8_t REG_GYRO_CONFIG0 = 0x4F;
static const uint8_t REG_ACCEL_CONFIG0 = 0x50;
static const uint8_t REG_WHOAMI = 0x75;
static const uint8_t REG_BANK_SEL = 0x76;
static const uint8_t REG_UNUSED = 0x00;

static const uint8_t WHOAMI_ICM40609 = 0x3B;

// the first address bit on the wire selects a read, section 8.5
static const uint8_t READ_FLAG = 0x80;

class ICM40609SPI : public ::testing::Test {
protected:
    void SetUp() override {
        dev = hal.spi->get_device_ptr("icm40609");
        ASSERT_NE(dev, nullptr);
        dev->set_read_flag(READ_FLAG);
        dev->get_semaphore()->take_blocking();
    }

    void TearDown() override {
        if (dev != nullptr) {
            // the simulated device is shared by all tests
            EXPECT_TRUE(dev->write_register(REG_BANK_SEL, 0));
            dev->get_semaphore()->give();
        }
        delete dev;
    }

    AP_HAL::SPIDevice *dev = nullptr;
};

// must stay the first test: nothing has touched the simulated device
// yet, just as when a driver probes for it at boot
TEST_F(ICM40609SPI, WhoamiIsFirstAccess)
{
    uint8_t value = 0;
    EXPECT_TRUE(dev->read_registers(REG_WHOAMI, &value, 1));
    EXPECT_EQ(value, WHOAMI_ICM40609);
}

TEST_F(ICM40609SPI, BusIdentity)
{
    EXPECT_EQ(dev->bus_type(), AP_HAL::Device::BUS_TYPE_SPI);
    EXPECT_EQ(dev->bus_num(), 2);
    EXPECT_EQ(dev->get_bus_address(), 0);
}

// in a full duplex transfer the reply starts one byte later, as the
// first byte on the wire is the address
TEST_F(ICM40609SPI, WhoamiFullDuplexSharedBuffer)
{
    uint8_t buf[2] { REG_WHOAMI | READ_FLAG, 0 };
    EXPECT_TRUE(dev->transfer_fullduplex(buf, sizeof(buf)));
    EXPECT_EQ(buf[1], WHOAMI_ICM40609);
}

TEST_F(ICM40609SPI, WhoamiFullDuplexSeparateBuffers)
{
    const uint8_t send[2] { REG_WHOAMI | READ_FLAG, 0 };
    uint8_t recv[2] {};
    EXPECT_TRUE(dev->transfer_fullduplex(send, recv, sizeof(recv)));
    EXPECT_EQ(recv[1], WHOAMI_ICM40609);
}

TEST_F(ICM40609SPI, WriteReadsBack)
{
    for (const uint8_t written : { 0x06, 0x05 }) {
        EXPECT_TRUE(dev->write_register(REG_GYRO_CONFIG0, written));
        // reading must not change the register
        for (uint8_t i=0; i<2; i++) {
            uint8_t value = 0;
            EXPECT_TRUE(dev->read_registers(REG_GYRO_CONFIG0, &value, 1));
            EXPECT_EQ(value, written);
        }
    }
}

// a full duplex transfer without the read flag is a write
TEST_F(ICM40609SPI, WriteFullDuplex)
{
    uint8_t buf[2] { REG_GYRO_CONFIG0, 0x06 };
    EXPECT_TRUE(dev->transfer_fullduplex(buf, sizeof(buf)));
    uint8_t value = 0;
    EXPECT_TRUE(dev->read_registers(REG_GYRO_CONFIG0, &value, 1));
    EXPECT_EQ(value, 0x06);
}

TEST_F(ICM40609SPI, FailedReadIsReported)
{
    uint8_t value = 0xA5;
    EXPECT_FALSE(dev->read_registers(REG_UNUSED, &value, 1));
    EXPECT_EQ(value, 0xA5);
}

// the same chip is also simulated on I2C; it must be another instance
TEST_F(ICM40609SPI, SeparateFromI2CInstance)
{
    auto *i2c_dev = hal.i2c_mgr->get_device_ptr(1, 1);
    ASSERT_NE(i2c_dev, nullptr);
    i2c_dev->get_semaphore()->take_blocking();

    EXPECT_TRUE(dev->write_register(REG_BANK_SEL, 1));
    uint8_t value = 0xFF;
    EXPECT_TRUE(i2c_dev->read_registers(REG_BANK_SEL, &value, 1));
    EXPECT_EQ(value, 0);

    EXPECT_TRUE(i2c_dev->write_register(REG_BANK_SEL, 2));
    EXPECT_TRUE(dev->read_registers(REG_BANK_SEL, &value, 1));
    EXPECT_EQ(value, 1);

    EXPECT_TRUE(i2c_dev->write_register(REG_BANK_SEL, 0));
    i2c_dev->get_semaphore()->give();
    delete i2c_dev;
}

class TestAircraft final : public SITL::Aircraft {
public:
    TestAircraft() : SITL::Aircraft("+") {}
    void update(const struct sitl_input &input) override {
        // what each vehicle model does in its step
        update_external_payload(input);
    }
};

TEST_F(ICM40609SPI, SimulationStepReachesDevice)
{
    // gyro and accel in low noise mode at 1 kHz
    EXPECT_TRUE(dev->write_register(REG_GYRO_CONFIG0, 0x06));
    EXPECT_TRUE(dev->write_register(REG_ACCEL_CONFIG0, 0x06));
    EXPECT_TRUE(dev->write_register(REG_PWR_MGMT0, 0x0F));

    uint8_t count[2] {};
    EXPECT_TRUE(dev->read_registers(REG_FIFO_COUNTH, count, sizeof(count)));
    EXPECT_EQ(count[0], 0);

    // allocated as SITL does it: the model relies on zeroed memory
    TestAircraft *aircraft = NEW_NOTHROW TestAircraft();
    ASSERT_NE(aircraft, nullptr);
    aircraft->update(sitl_input {});
    delete aircraft;
    EXPECT_TRUE(dev->read_registers(REG_FIFO_COUNTH, count, sizeof(count)));
    EXPECT_GT(count[0], 0);
}

#endif  // AP_SIM_ICM40609_ENABLED

AP_GTEST_MAIN()
