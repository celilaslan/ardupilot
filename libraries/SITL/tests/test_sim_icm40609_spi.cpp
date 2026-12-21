#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/I2CDevice.h>
#include <AP_HAL/SPIDevice.h>
#include <SITL/SIM_Aircraft.h>
#include <SITL/SIM_ICM40609_SPI.h>
#include <SITL/SITL.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if AP_SIM_ICM40609_ENABLED

/*
  the simulated ICM-40609 as a driver finds it: by name, through the HAL
 */

// the HAL passes its transfers to the simulation singleton
static SITL::SIM sim;

// bank 0 registers from ICM-40609-D datasheet DS-000330 Rev 1.2
static const uint8_t REG_FIFO_CONFIG = 0x16;
static const uint8_t REG_FIFO_COUNTH = 0x2E;
static const uint8_t REG_FIFO_DATA = 0x30;
static const uint8_t REG_SIGNAL_PATH_RESET = 0x4B;
static const uint8_t REG_INTF_CONFIG0 = 0x4C;
static const uint8_t REG_PWR_MGMT0 = 0x4E;
static const uint8_t REG_GYRO_CONFIG0 = 0x4F;
static const uint8_t REG_ACCEL_CONFIG0 = 0x50;
static const uint8_t REG_FIFO_CONFIG1 = 0x5F;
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

/*
  sample production, seen through the bus while the real simulation step
  runs on a clock that the test controls
 */
class ICM40609Samples : public ICM40609SPI {
protected:
    static const uint8_t FIFO_FLUSH = 0x02;
    static const uint8_t ODR_2KHZ = 0x05;
    static const uint8_t ODR_1KHZ = 0x06;
    static const uint8_t PACKET_LEN = 16;
    // typical values, sections 3.1 and 3.2
    static const uint32_t GYRO_STARTUP_US = 30000;
    static const uint32_t ACCEL_STARTUP_US = 10000;

    void SetUp() override {
        ICM40609SPI::SetUp();
        if (HasFatalFailure()) {
            return;
        }
        if (aircraft == nullptr) {
            // allocated as SITL does it: the model relies on zeroed memory
            aircraft = NEW_NOTHROW TestAircraft();
            ASSERT_NE(aircraft, nullptr);
        }
        hal.scheduler->stop_clock(now_us);

        // the device is shared by all tests, so start from a known
        // state: off, set up as the driver does it, FIFO empty
        write(REG_BANK_SEL, 0);
        write(REG_PWR_MGMT0, 0x00);
        write(REG_FIFO_CONFIG, 0x80);    // stop on full
        write(REG_FIFO_CONFIG1, 0x07);   // accel, gyro and temperature
        write(REG_INTF_CONFIG0, 0xC0);   // little endian, count in records
        write(REG_SIGNAL_PATH_RESET, FIFO_FLUSH);
        ASSERT_EQ(sample_count(), 0U);
    }

    void write(uint8_t reg, uint8_t value) {
        EXPECT_TRUE(dev->write_register(reg, value));
    }

    uint16_t sample_count() {
        uint8_t count[2] {};
        EXPECT_TRUE(dev->read_registers(REG_FIFO_COUNTH, count, sizeof(count)));
        return count[0] | count[1] << 8;
    }

    // switch both sensors on and wait for the slower one, the gyro.  A
    // sample falls on the end of that time, so the next ones follow it at
    // the ODR, with an empty FIFO
    void power_on(uint8_t odr) {
        write(REG_GYRO_CONFIG0, odr);
        write(REG_ACCEL_CONFIG0, odr);
        write(REG_PWR_MGMT0, 0x0F);      // gyro and accel in low noise mode
        run_for(GYRO_STARTUP_US);
        write(REG_SIGNAL_PATH_RESET, FIFO_FLUSH);
        power_on_us = now_us;
    }

    // one simulation step in the order of SITL_State::_fdm_input_local():
    // the model with its devices, the new motion, then the clock.  Drivers
    // run after that, so before the devices have seen the new time
    void step(uint32_t step_us) {
        aircraft->update(sitl_input {});

        now_us += step_us;
        const double accel_scale = GRAVITY_MSS / 1024;
        const double gyro_scale_dps = degrees(0.0174532f / 16.4f);
        const uint32_t n = (now_us - power_on_us) / motion_step_us;
        sim.state.xAccel = mid_step(raw_value(0, n)) * accel_scale;
        sim.state.yAccel = mid_step(raw_value(1, n)) * accel_scale;
        sim.state.zAccel = mid_step(raw_value(2, n)) * accel_scale;
        sim.state.rollRate = mid_step(raw_value(3, n)) * gyro_scale_dps;
        sim.state.pitchRate = mid_step(raw_value(4, n)) * gyro_scale_dps;
        sim.state.yawRate = mid_step(raw_value(5, n)) * gyro_scale_dps;
        hal.scheduler->stop_clock(now_us);
    }

    // the part of step() that a device outside the HAL would miss
    void update_device(SITL::ICM40609_SPI &imu) {
        imu.update(*aircraft);
    }

    // steps of 250 us, the last one shorter if needed to end on time
    void run_for(uint32_t duration_us) {
        while (duration_us > 0) {
            const uint32_t step_us = MIN(duration_us, 250U);
            step(step_us);
            duration_us -= step_us;
        }
    }

    // read samples as the driver does: one full duplex transfer, with
    // the packets behind the address byte
    void read_samples(uint8_t *packets, uint16_t n) {
        uint8_t buf[1 + 256*PACKET_LEN] { REG_FIFO_DATA | READ_FLAG };
        ASSERT_LE(n, 256);
        ASSERT_TRUE(dev->transfer_fullduplex(buf, 1 + n*PACKET_LEN));
        memcpy(packets, &buf[1], n*PACKET_LEN);
    }

    // check all bytes of the packet sampled this long after power_on(), at
    // a 1 kHz ODR
    void expect_packet(const uint8_t *packet, uint32_t ms) {
        uint8_t expected[PACKET_LEN];
        expected[0] = 0x68;              // accel, gyro and ODR timestamp
        for (uint8_t axis=0; axis<6; axis++) {
            const int16_t raw = raw_value(axis, ms);
            expected[1 + 2*axis] = LOWBYTE(raw);
            expected[2 + 2*axis] = HIGHBYTE(raw);
        }
        expected[13] = 21;               // temperature
        const uint16_t timestamp = power_on_us + ms*1000;
        expected[14] = LOWBYTE(timestamp);
        expected[15] = HIGHBYTE(timestamp);
        for (uint8_t i=0; i<PACKET_LEN; i++) {
            EXPECT_EQ(packet[i], expected[i]) << "sample " << ms << " byte " << unsigned(i);
        }
    }

    static uint64_t now_us;
    uint64_t power_on_us = 0;         // when both sensors were ready
    uint32_t motion_step_us = 1000;   // how long the motion stays the same

    // a different value for each axis and each step of the motion
    static int16_t raw_value(uint8_t axis, uint32_t n) {
        const int16_t value = 1000*(axis+1) + n;
        return axis % 2 ? -value : value;
    }

    // the emulator truncates towards zero
    static double mid_step(int16_t raw) {
        return raw + (raw < 0 ? -0.5 : 0.5);
    }

private:
    static TestAircraft *aircraft;
};

uint64_t ICM40609Samples::now_us = 1000000;
TestAircraft *ICM40609Samples::aircraft;

TEST_F(ICM40609Samples, NoneWhilePoweredDown)
{
    run_for(20000);
    EXPECT_EQ(sample_count(), 0U);
}

TEST_F(ICM40609Samples, NoneInUnconfiguredI2CInstance)
{
    auto *i2c_dev = hal.i2c_mgr->get_device_ptr(1, 1);
    ASSERT_NE(i2c_dev, nullptr);
    power_on(ODR_1KHZ);
    run_for(5000);
    uint8_t count[2] { 0xFF, 0xFF };
    {
        WITH_SEMAPHORE(i2c_dev->get_semaphore());
        EXPECT_TRUE(i2c_dev->read_registers(REG_FIFO_COUNTH, count, sizeof(count)));
    }
    EXPECT_EQ(count[0], 0);
    EXPECT_EQ(count[1], 0);
    delete i2c_dev;
}

TEST_F(ICM40609Samples, CountFollowsTime)
{
    power_on(ODR_1KHZ);
    run_for(999);
    EXPECT_EQ(sample_count(), 0U);
    run_for(1);
    EXPECT_EQ(sample_count(), 1U);
    run_for(6000);
    EXPECT_EQ(sample_count(), 7U);
    run_for(500);
    EXPECT_EQ(sample_count(), 7U);
    run_for(500);
    EXPECT_EQ(sample_count(), 8U);
}

// the rate depends on the ODR and not on the simulation step
TEST_F(ICM40609Samples, RateOverOneSecond)
{
    const struct {
        uint8_t odr;
        uint32_t period_us;
        uint32_t step_us;
        uint32_t steps;
        uint32_t samples;
    } conditions[] {
        { ODR_1KHZ, 1000, 250, 4000, 1000 },
        { ODR_2KHZ, 500, 250, 4000, 2000 },
        // the default simulation rate, 1200 Hz in whole microseconds
        { ODR_1KHZ, 1000, 833, 1201, 1000 },
        { ODR_2KHZ, 500, 833, 1201, 2000 },
    };
    for (const auto &c : conditions) {
        write(REG_PWR_MGMT0, 0x00);
        write(REG_SIGNAL_PATH_RESET, FIFO_FLUSH);
        power_on(c.odr);
        uint32_t samples = 0;
        uint64_t next_read_us = power_on_us;
        for (uint32_t i=0; i<c.steps; i++) {
            step(c.step_us);
            // reading must not change the steps
            if (now_us >= next_read_us || i == c.steps-1) {
                next_read_us += 10000;
                const uint16_t n = sample_count();
                uint8_t packets[256*PACKET_LEN];
                if (n > 0) {
                    read_samples(packets, n);
                }
                // what has been read follows time at every point
                samples += n;
                ASSERT_EQ(samples, (now_us - power_on_us) / c.period_us) << "step " << i;
            }
        }
        EXPECT_EQ(samples, c.samples) << "odr " << unsigned(c.odr) << " step " << c.step_us;
        EXPECT_EQ(sample_count(), 0U);
    }
}

TEST_F(ICM40609Samples, NoBacklogAfterPowerDown)
{
    power_on(ODR_1KHZ);
    run_for(5000);
    EXPECT_EQ(sample_count(), 5U);
    write(REG_PWR_MGMT0, 0x00);
    run_for(50000);
    EXPECT_EQ(sample_count(), 5U);
    // the first new one is there when the accel is ready
    write(REG_PWR_MGMT0, 0x0F);
    run_for(ACCEL_STARTUP_US - 250);
    EXPECT_EQ(sample_count(), 5U);
    run_for(2250);
    EXPECT_EQ(sample_count(), 8U);
}

TEST_F(ICM40609Samples, FlushIsAnAction)
{
    power_on(ODR_1KHZ);
    run_for(10000);
    EXPECT_EQ(sample_count(), 10U);
    write(REG_SIGNAL_PATH_RESET, FIFO_FLUSH);
    EXPECT_EQ(sample_count(), 0U);
    // the bit clears itself, section 13.26
    uint8_t value = 0xFF;
    EXPECT_TRUE(dev->read_registers(REG_SIGNAL_PATH_RESET, &value, 1));
    EXPECT_EQ(value, 0);
    // and sampling goes on
    run_for(3000);
    EXPECT_EQ(sample_count(), 3U);
}

// a sample taken before the flush must not appear after it, also if the
// device has not been updated since
TEST_F(ICM40609Samples, FlushBetweenUpdates)
{
    power_on(ODR_1KHZ);
    step(833);
    step(833);
    // now at 1666, while the last update was at 833
    write(REG_SIGNAL_PATH_RESET, FIFO_FLUSH);
    EXPECT_EQ(sample_count(), 0U);
    // at 1999 there is still nothing new
    step(333);
    EXPECT_EQ(sample_count(), 0U);
    // the flush does not move the ODR phase: the next one is at 2000
    step(1);
    ASSERT_EQ(sample_count(), 1U);
    uint8_t packet[PACKET_LEN] {};
    read_samples(packet, 1);
    expect_packet(packet, 2);
}

// the same for the other registers that decide what is stored
TEST_F(ICM40609Samples, RegisterWritesBetweenUpdates)
{
    uint8_t packet[PACKET_LEN] {};

    // the sample at 1000 was taken in bypass mode and is lost
    write(REG_FIFO_CONFIG, 0x00);
    power_on(ODR_1KHZ);
    step(833);
    step(833);
    write(REG_FIFO_CONFIG, 0x80);
    EXPECT_EQ(sample_count(), 0U);
    step(833);
    ASSERT_EQ(sample_count(), 1U);
    read_samples(packet, 1);
    expect_packet(packet, 2);

    // the sample at 1000 was taken before power down and is kept
    write(REG_PWR_MGMT0, 0x00);
    power_on(ODR_1KHZ);
    step(833);
    step(833);
    write(REG_PWR_MGMT0, 0x00);
    EXPECT_EQ(sample_count(), 1U);
    step(833);
    EXPECT_EQ(sample_count(), 1U);
}

// a reset device has its FIFO in bypass mode, section 13.4
TEST_F(ICM40609Samples, NoneStoredInBypassMode)
{
    write(REG_FIFO_CONFIG, 0x00);
    power_on(ODR_1KHZ);
    run_for(10000);
    EXPECT_EQ(sample_count(), 0U);
    write(REG_FIFO_CONFIG, 0x80);
    run_for(3000);
    EXPECT_EQ(sample_count(), 3U);
}

// 16 samples are 256 bytes, which does not fit in 8 bits.  24 is the
// most the driver asks for in one transfer
TEST_F(ICM40609Samples, BurstReads)
{
    for (const uint8_t n : { 1, 4, 16, 24 }) {
        write(REG_PWR_MGMT0, 0x00);
        write(REG_SIGNAL_PATH_RESET, FIFO_FLUSH);
        power_on(ODR_1KHZ);
        run_for((n + 3) * 1000);
        ASSERT_EQ(sample_count(), n + 3U);

        uint8_t packets[24*PACKET_LEN] {};
        read_samples(packets, n);
        for (uint8_t i=0; i<n; i++) {
            expect_packet(&packets[i*PACKET_LEN], i + 1);
        }
        EXPECT_EQ(sample_count(), 3U);

        // the rest is still in order
        read_samples(packets, 3);
        for (uint8_t i=0; i<3; i++) {
            expect_packet(&packets[i*PACKET_LEN], n + i + 1);
        }
        EXPECT_EQ(sample_count(), 0U);
    }
}

// 2048 bytes; in stop on full mode the oldest samples are kept
TEST_F(ICM40609Samples, StopsWhenFull)
{
    power_on(ODR_1KHZ);
    run_for(200000);
    ASSERT_EQ(sample_count(), 128U);
    uint8_t packets[24*PACKET_LEN] {};
    read_samples(packets, 24);
    expect_packet(&packets[0], 1);
    expect_packet(&packets[23*PACKET_LEN], 24);
    // samples lost while it was full do not come back
    run_for(5000);
    EXPECT_EQ(sample_count(), 128U - 24U + 5U);

    // also not the one that came just before room was made
    run_for(50000 + 750);
    ASSERT_EQ(sample_count(), 128U);
    step(250);
    read_samples(packets, 24);
    EXPECT_EQ(sample_count(), 128U - 24U);
    run_for(1250);
    EXPECT_EQ(sample_count(), 128U - 24U + 1U);
}

/*
  changes of power mode, ODR and range while the sensor is running, as
  another master on the bus can make them.  Sections are those of
  DS-000330 Rev 1.2.  It leaves open what happens to the sample times and
  to a FIFO that still holds packets.  Assumed here:
   - packets stay readable after the sensors are off
   - a sensor keeps its sample times when only the other one is changed
   - a sensor that is switched on starts its sample times at once, but gives
     no samples until it is ready: the accel after 10 ms, the gyro after
     30 ms.  These are typical values, and for the gyro only the time until
     its drive is ready is known (sections 3.1 and 3.2)
   - a sensor that is switched off before it is ready starts all over
   - until the faster sensor is ready, packets come at the rate of the other
   - a new ODR starts the sample times of its sensor again, but no start-up
   - a new range applies from the next sample on, without moving it
 */
class ICM40609Changes : public ICM40609Samples {
protected:
    static const uint8_t ODR_200HZ = 0x07;

    struct PACKED Packet {
        uint8_t header;
        int16_t accel[3];
        int16_t gyro[3];
        int8_t temperature;
        uint16_t timestamp;
    };

    void SetUp() override {
        ICM40609Samples::SetUp();
        if (HasFatalFailure()) {
            return;
        }
        // new motion in each simulation step, to see a sample that is only
        // one step early or late
        motion_step_us = 250;
        // well after the start, as the gyro has to stay on for at least
        // 45 ms (section 13.29)
        power_on(ODR_1KHZ);
        run_for(100000);
        // time zero is right after a sample, with an empty FIFO
        flush();
        for (uint8_t i=0; i<4 && sample_count() == 0; i++) {
            step(250);
        }
        ASSERT_EQ(sample_count(), 1U);
        set_time_zero();
    }

    void flush() {
        write(REG_SIGNAL_PATH_RESET, FIFO_FLUSH);
    }

    void set_time_zero() {
        flush();
        zero_us = now_us;
    }

    void run_to(uint32_t time_us) {
        while (now_us < zero_us + time_us) {
            step(250);
        }
    }

    Packet read_packet() {
        Packet packet {};
        static_assert(sizeof(packet) == PACKET_LEN, "packet size");
        read_samples((uint8_t*)&packet, 1);
        return packet;
    }

    // the data the sensor gives for the motion at this time.  All times are
    // in milliseconds after time zero
    int16_t raw_at(uint8_t axis, float ms) {
        return raw_value(axis, (zero_us - power_on_us + uint32_t(ms*1000)) / motion_step_us);
    }

    // check when the packet was made and when each sensor was sampled for it.
    // In a range that is smaller by a factor the data are larger by the same
    void expect_packet_at(const Packet &packet, float ms, float accel_ms, float gyro_ms,
                          int16_t accel_factor = 1, int16_t gyro_factor = 1) {
        // accel, gyro and ODR timestamp.  The last two bits mark a change of
        // ODR (section 6.2); the driver ignores them
        EXPECT_EQ(packet.header & 0xFC, 0x68) << "packet at " << ms;
        EXPECT_EQ(packet.timestamp, uint16_t(zero_us + uint32_t(ms*1000))) << "packet at " << ms;
        for (uint8_t axis=0; axis<3; axis++) {
            EXPECT_EQ(packet.accel[axis] / accel_factor, raw_at(axis, accel_ms))
                << "packet at " << ms << " accel axis " << unsigned(axis);
            EXPECT_EQ(packet.gyro[axis] / gyro_factor, raw_at(3 + axis, gyro_ms))
                << "packet at " << ms << " gyro axis " << unsigned(axis);
        }
    }

    uint64_t zero_us = 0;
};

// what is in the FIFO can still be read, and nothing is added
TEST_F(ICM40609Changes, BothOff)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x00);
    run_to(10000);
    ASSERT_EQ(sample_count(), 5U);
    for (uint8_t ms=1; ms<=5; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms);
    }
    EXPECT_EQ(sample_count(), 0U);
    run_to(20000);
    EXPECT_EQ(sample_count(), 0U);
}

// the packets keep their size, as that follows from FIFO_CONFIG1 (section
// 6.4), and repeat the last gyro sample, as set in INTF_CONFIG0 (section
// 13.27).  The write is between two samples: a model that starts the accel
// again would have one packet less
TEST_F(ICM40609Changes, GyroOff)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x03);
    run_to(10000);
    ASSERT_EQ(sample_count(), 10U);
    for (uint8_t ms=1; ms<=10; ms++) {
        expect_packet_at(read_packet(), ms, ms, MIN(ms, 5));
    }
}

// the same for the accel, which has two codes for off
TEST_F(ICM40609Changes, AccelOff)
{
    for (const uint8_t power : { 0x0C, 0x0D }) {
        write(REG_PWR_MGMT0, 0x0F);
        run_for(100000);
        set_time_zero();
        run_to(5250);
        write(REG_PWR_MGMT0, power);
        run_to(10000);
        ASSERT_EQ(sample_count(), 10U) << "power mode " << unsigned(power);
        for (uint8_t ms=1; ms<=10; ms++) {
            expect_packet_at(read_packet(), ms, MIN(ms, 5), ms);
        }
    }
}

// the last sample is that of the sensor, not that of the last packet in the
// FIFO.  A driver has read that one long before
TEST_F(ICM40609Changes, GyroOffAfterFifoDrain)
{
    run_to(5000);
    ASSERT_EQ(sample_count(), 5U);
    for (uint8_t ms=1; ms<=5; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms);
    }
    ASSERT_EQ(sample_count(), 0U);
    run_to(5250);
    write(REG_PWR_MGMT0, 0x03);
    run_to(10000);
    ASSERT_EQ(sample_count(), 5U);
    for (uint8_t ms=6; ms<=10; ms++) {
        expect_packet_at(read_packet(), ms, ms, 5);
    }
    // a flush does not change it either
    flush();
    run_to(12000);
    ASSERT_EQ(sample_count(), 2U);
    for (uint8_t ms=11; ms<=12; ms++) {
        expect_packet_at(read_packet(), ms, ms, 5);
    }
}

// a gyro that is switched on at 15.25 is ready at 45.25 and has its samples
// at 45.25, 46.25 and so on.  The accel and the packets go on at the full
// milliseconds all the time, so each packet has the gyro sample from 0.75 ms
// before.  Until then it has the last one from before the gyro was off
TEST_F(ICM40609Changes, GyroOnAgain)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x03);
    run_to(15250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(50000);
    ASSERT_EQ(sample_count(), 50U);
    for (uint8_t ms=1; ms<=50; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms <= 45 ? MIN(ms, 5) : ms - 0.75);
    }
    // the same long after
    run_to(115000);
    flush();
    run_to(120000);
    ASSERT_EQ(sample_count(), 5U);
    for (uint8_t ms=116; ms<=120; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms - 0.75);
    }
}

// the same for the accel, which is ready at 25.25.  Now the gyro is the one
// that kept going, and the packets stay with it
TEST_F(ICM40609Changes, AccelOnAgain)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x0C);
    run_to(15250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(30000);
    ASSERT_EQ(sample_count(), 30U);
    for (uint8_t ms=1; ms<=30; ms++) {
        expect_packet_at(read_packet(), ms, ms <= 25 ? MIN(ms, 5) : ms - 0.75, ms);
    }
    run_to(115000);
    flush();
    run_to(120000);
    ASSERT_EQ(sample_count(), 5U);
    for (uint8_t ms=116; ms<=120; ms++) {
        expect_packet_at(read_packet(), ms, ms - 0.75, ms);
    }
}

// no packets until the accel is ready.  Then the packets keep its sample
// times, also when the gyro is ready
TEST_F(ICM40609Changes, BothOnAgain)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x00);
    run_to(10250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(20000);
    ASSERT_EQ(sample_count(), 5U);
    for (uint8_t ms=1; ms<=5; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms);
    }
    run_to(45000);
    ASSERT_EQ(sample_count(), 25U);
    for (uint8_t i=0; i<25; i++) {
        const float ms = 20.25 + i;
        expect_packet_at(read_packet(), ms, ms, ms < 40 ? 5 : ms);
    }
}

// one sensor alone, with nothing in the FIFO before it is ready
TEST_F(ICM40609Changes, OneOnAgain)
{
    const struct {
        uint8_t power;
        uint32_t startup_us;
    } sensors[] {
        { 0x03, ACCEL_STARTUP_US },
        { 0x0C, GYRO_STARTUP_US },
    };
    for (const auto &sensor : sensors) {
        write(REG_PWR_MGMT0, 0x00);
        run_for(1000);
        set_time_zero();
        write(REG_PWR_MGMT0, sensor.power);
        run_to(sensor.startup_us - 250);
        EXPECT_EQ(sample_count(), 0U) << "power mode " << unsigned(sensor.power);
        run_to(sensor.startup_us + 2000);
        EXPECT_EQ(sample_count(), 3U) << "power mode " << unsigned(sensor.power);
    }
}

// the first sample is the first one of the sample times that does not come
// before the sensor is ready.  At 50 Hz those are 20, 40 and so on
TEST_F(ICM40609Changes, SlowOdrOnAgain)
{
    write(REG_PWR_MGMT0, 0x00);
    write(REG_GYRO_CONFIG0, 0x09);
    write(REG_ACCEL_CONFIG0, 0x09);
    run_to(250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(65000);
    ASSERT_EQ(sample_count(), 3U);
    expect_packet_at(read_packet(), 20.25, 20.25, 0);
    expect_packet_at(read_packet(), 40.25, 40.25, 40.25);
    expect_packet_at(read_packet(), 60.25, 60.25, 60.25);
}

// a gyro that is switched off before it is ready needs the full time again,
// from 25.25 on
TEST_F(ICM40609Changes, GyroOffBeforeReady)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x03);
    run_to(10250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(20250);
    write(REG_PWR_MGMT0, 0x03);
    run_to(25250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(60000);
    ASSERT_EQ(sample_count(), 60U);
    for (uint8_t ms=1; ms<=60; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms <= 55 ? MIN(ms, 5) : ms - 0.75);
    }
}

TEST_F(ICM40609Changes, AccelOffBeforeReady)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x0C);
    run_to(10250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(15250);
    write(REG_PWR_MGMT0, 0x0C);
    run_to(17250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(32000);
    ASSERT_EQ(sample_count(), 32U);
    for (uint8_t ms=1; ms<=32; ms++) {
        expect_packet_at(read_packet(), ms, ms <= 27 ? MIN(ms, 5) : ms - 0.75, ms);
    }
}

// the same power mode again, and the other sensor off and on, do not change
// when the gyro is ready.  It is switched on at 10.25
TEST_F(ICM40609Changes, PowerWritesBeforeReady)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x03);
    run_to(10250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(15500);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(20500);
    write(REG_PWR_MGMT0, 0x0C);
    run_to(25500);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(30000);
    ASSERT_EQ(sample_count(), 20U);
    for (uint8_t ms=1; ms<=20; ms++) {
        expect_packet_at(read_packet(), ms, ms, MIN(ms, 5));
    }
    // now the accel is ready at 35.5 and the gyro at 40.25, and the packets
    // stay with the accel, which was ready first
    run_to(45000);
    ASSERT_EQ(sample_count(), 10U);
    for (uint8_t i=0; i<10; i++) {
        const float ms = 35.5 + i;
        expect_packet_at(read_packet(), ms, ms, ms < 40.25 ? 5 : ms - 0.25);
    }
}

// a new ODR before the gyro is ready starts its sample times again, but not
// its start-up.  With 200 Hz from 22.5 on they are 27.5, 32.5, 37.5 and 42.5,
// and it is ready at 40.25
TEST_F(ICM40609Changes, OdrBeforeReady)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x03);
    run_to(10250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(22500);
    write(REG_GYRO_CONFIG0, ODR_200HZ);
    run_to(50000);
    ASSERT_EQ(sample_count(), 50U);
    for (uint8_t ms=1; ms<=50; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms <= 42 ? MIN(ms, 5) : ms <= 47 ? 42.5 : 47.5);
    }
}

// neither does a new range.  The sample that is repeated keeps the old one
TEST_F(ICM40609Changes, RangeBeforeReady)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x03);
    run_to(10250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(22500);
    write(REG_GYRO_CONFIG0, 0x26);
    run_to(45000);
    ASSERT_EQ(sample_count(), 45U);
    for (uint8_t ms=1; ms<=45; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms <= 40 ? MIN(ms, 5) : ms - 0.75, 1, ms <= 40 ? 1 : 2);
    }
}

// a gyro with a higher ODR than the accel takes over the packets when it is
// ready, at 40.25.  Until then the accel goes on as before
TEST_F(ICM40609Changes, FasterGyroOnAgain)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x03);
    write(REG_GYRO_CONFIG0, ODR_2KHZ);
    run_to(10250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(42000);
    ASSERT_EQ(sample_count(), 44U);
    for (uint8_t ms=1; ms<=40; ms++) {
        expect_packet_at(read_packet(), ms, ms, MIN(ms, 5));
    }
    expect_packet_at(read_packet(), 40.25, 40, 40.25);
    expect_packet_at(read_packet(), 40.75, 40, 40.75);
    expect_packet_at(read_packet(), 41.25, 41, 41.25);
    expect_packet_at(read_packet(), 41.75, 41, 41.75);
}

// the same for the accel, ready at 20.25
TEST_F(ICM40609Changes, FasterAccelOnAgain)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x0C);
    write(REG_ACCEL_CONFIG0, ODR_2KHZ);
    run_to(10250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(22000);
    ASSERT_EQ(sample_count(), 24U);
    for (uint8_t ms=1; ms<=20; ms++) {
        expect_packet_at(read_packet(), ms, MIN(ms, 5), ms);
    }
    expect_packet_at(read_packet(), 20.25, 20.25, 20);
    expect_packet_at(read_packet(), 20.75, 20.75, 20);
    expect_packet_at(read_packet(), 21.25, 21.25, 21);
    expect_packet_at(read_packet(), 21.75, 21.75, 21);
}

// the two registers are written one after the other at the same time, so
// they differ in between.  That must not leave a trace
TEST_F(ICM40609Changes, BothSlower)
{
    write(REG_GYRO_CONFIG0, ODR_200HZ);
    write(REG_ACCEL_CONFIG0, ODR_200HZ);
    run_to(4750);
    EXPECT_EQ(sample_count(), 0U);
    run_to(9750);
    EXPECT_EQ(sample_count(), 1U);
    run_to(10000);
    ASSERT_EQ(sample_count(), 2U);
    expect_packet_at(read_packet(), 5, 5, 5);
    expect_packet_at(read_packet(), 10, 10, 10);
}

// packets come at the higher rate.  The slower sensor repeats its last
// sample when it has no new one, section 13.27
TEST_F(ICM40609Changes, GyroSlower)
{
    write(REG_GYRO_CONFIG0, ODR_200HZ);
    run_to(10000);
    ASSERT_EQ(sample_count(), 10U);
    for (uint8_t ms=1; ms<=10; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms / 5 * 5);
    }
}

TEST_F(ICM40609Changes, AccelSlower)
{
    write(REG_ACCEL_CONFIG0, ODR_200HZ);
    run_to(10000);
    ASSERT_EQ(sample_count(), 10U);
    for (uint8_t ms=1; ms<=10; ms++) {
        expect_packet_at(read_packet(), ms, ms / 5 * 5, ms);
    }
}

// a new gyro ODR between two samples does not move those of the accel.  The
// gyro is sampled at 5.25 and 10.25, and at 13.25 and so on when it has its
// old ODR again.  The next packet is the first to show it
TEST_F(ICM40609Changes, GyroSlowerBetweenSamples)
{
    run_to(250);
    write(REG_GYRO_CONFIG0, ODR_200HZ);
    run_to(12250);
    write(REG_GYRO_CONFIG0, ODR_1KHZ);
    run_to(16000);
    ASSERT_EQ(sample_count(), 16U);
    const float gyro_ms[16] {
        0, 0, 0, 0, 0,
        5.25, 5.25, 5.25, 5.25, 5.25,
        10.25, 10.25, 10.25,
        13.25, 14.25, 15.25
    };
    for (uint8_t i=0; i<16; i++) {
        expect_packet_at(read_packet(), i + 1, i + 1, gyro_ms[i]);
    }
}

// the same for the accel.  When both have the same ODR again, the packets
// stay with the gyro, which kept its sample times
TEST_F(ICM40609Changes, AccelSlowerBetweenSamples)
{
    run_to(250);
    write(REG_ACCEL_CONFIG0, ODR_200HZ);
    run_to(12250);
    write(REG_ACCEL_CONFIG0, ODR_1KHZ);
    run_to(16000);
    ASSERT_EQ(sample_count(), 16U);
    const float accel_ms[16] {
        0, 0, 0, 0, 0,
        5.25, 5.25, 5.25, 5.25, 5.25,
        10.25, 10.25, 10.25,
        13.25, 14.25, 15.25
    };
    for (uint8_t i=0; i<16; i++) {
        expect_packet_at(read_packet(), i + 1, accel_ms[i], i + 1);
    }
}

// the ODR of a sensor that is off has no effect, even if it is a reserved
// code or higher than that of the other one
TEST_F(ICM40609Changes, OdrOfGyroThatIsOff)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x03);
    write(REG_GYRO_CONFIG0, 0x00);
    run_to(8250);
    write(REG_GYRO_CONFIG0, ODR_2KHZ);
    run_to(10000);
    ASSERT_EQ(sample_count(), 10U);
    for (uint8_t ms=1; ms<=10; ms++) {
        expect_packet_at(read_packet(), ms, ms, MIN(ms, 5));
    }
}

// the packets go over to a sensor that becomes the faster one, also if the
// other one has been on for longer
TEST_F(ICM40609Changes, GyroFasterBetweenSamples)
{
    run_to(250);
    write(REG_GYRO_CONFIG0, ODR_2KHZ);
    run_to(3000);
    ASSERT_EQ(sample_count(), 5U);
    expect_packet_at(read_packet(), 0.75, 0, 0.75);
    expect_packet_at(read_packet(), 1.25, 1, 1.25);
    expect_packet_at(read_packet(), 1.75, 1, 1.75);
    expect_packet_at(read_packet(), 2.25, 2, 2.25);
    expect_packet_at(read_packet(), 2.75, 2, 2.75);
}

// all rates that both sensors have in low noise mode, sections 13.30, 13.31
TEST_F(ICM40609Changes, RateTable)
{
    const struct {
        uint8_t odr;
        uint32_t period_ns;
    } rates[] {
        { 0x01,    31250 },  // 32 kHz
        { 0x02,    62500 },
        { 0x03,   125000 },
        { 0x04,   250000 },
        { 0x05,   500000 },
        { 0x06,  1000000 },  // 1 kHz
        { 0x07,  5000000 },  // 200 Hz
        { 0x08, 10000000 },
        { 0x09, 20000000 },
        { 0x0A, 40000000 },
        { 0x0B, 80000000 },  // 12.5 Hz
        { 0x0F,  2000000 },  // 500 Hz
    };
    for (const auto &rate : rates) {
        write(REG_GYRO_CONFIG0, rate.odr);
        write(REG_ACCEL_CONFIG0, rate.odr);
        set_time_zero();
        uint32_t samples = 0;
        while (now_us < zero_us + 400000) {
            step(250);
            const uint16_t n = sample_count();
            if (n > 0) {
                uint8_t packets[8*PACKET_LEN];
                ASSERT_LE(n, 8U);
                read_samples(packets, n);
            }
            samples += n;
            ASSERT_EQ(samples, (now_us - zero_us) * 1000 / rate.period_ns)
                << "ODR code " << unsigned(rate.odr) << " at " << now_us - zero_us;
        }
    }
}

// 1 g in all ranges, section 3.2
TEST_F(ICM40609Changes, AccelRange)
{
    const struct {
        uint8_t config;
        int16_t one_g;
        float full_scale;
    } ranges[] {
        { 0x06, 1024, 32 },
        { 0x26, 2048, 16 },
        { 0x46, 4096, 8 },
        { 0x66, 8192, 4 },
    };
    for (const auto &range : ranges) {
        write(REG_ACCEL_CONFIG0, range.config);
        set_time_zero();
        run_to(1000);
        sim.state.xAccel = GRAVITY_MSS;
        sim.state.yAccel = 0;
        sim.state.zAccel = -GRAVITY_MSS;
        ASSERT_EQ(sample_count(), 1U);
        Packet packet = read_packet();
        EXPECT_NEAR(packet.accel[0], range.one_g, 1) << "config " << unsigned(range.config);
        EXPECT_EQ(packet.accel[1], 0);
        EXPECT_NEAR(packet.accel[2], -range.one_g, 1) << "config " << unsigned(range.config);

        // more than fits stays at the end of the range
        run_to(2000);
        sim.state.xAccel = 1.25 * range.full_scale * GRAVITY_MSS;
        sim.state.yAccel = 1.25 * range.full_scale * GRAVITY_MSS;
        sim.state.zAccel = -1.25 * range.full_scale * GRAVITY_MSS;
        ASSERT_EQ(sample_count(), 1U);
        packet = read_packet();
        EXPECT_EQ(packet.accel[0], INT16_MAX) << "config " << unsigned(range.config);
        EXPECT_EQ(packet.accel[1], INT16_MAX) << "config " << unsigned(range.config);
        EXPECT_EQ(packet.accel[2], INT16_MIN) << "config " << unsigned(range.config);
    }
}

// half of the full scale in all ranges, section 3.1
TEST_F(ICM40609Changes, GyroRange)
{
    const struct {
        uint8_t config;
        float full_scale;   // deg/s
        float sensitivity;  // LSB/(deg/s)
    } ranges[] {
        { 0x06, 2000,   16.4 },
        { 0x26, 1000,   32.8 },
        { 0x46, 500,    65.5 },
        { 0x66, 250,    131 },
        { 0x86, 125,    262 },
        { 0xA6, 62.5,   524.3 },
        { 0xC6, 31.25,  1048.6 },
        { 0xE6, 15.625, 2097.2 },
    };
    for (const auto &range : ranges) {
        write(REG_GYRO_CONFIG0, range.config);
        set_time_zero();
        run_to(1000);
        sim.state.rollRate = 0.5 * range.full_scale;
        sim.state.pitchRate = 0;
        sim.state.yawRate = -0.5 * range.full_scale;
        ASSERT_EQ(sample_count(), 1U);
        Packet packet = read_packet();
        const float half = 0.5 * range.full_scale * range.sensitivity;
        // the sensitivities in the datasheet are rounded
        EXPECT_NEAR(packet.gyro[0], half, 0.002*half) << "config " << unsigned(range.config);
        EXPECT_EQ(packet.gyro[1], 0);
        EXPECT_NEAR(packet.gyro[2], -half, 0.002*half) << "config " << unsigned(range.config);

        run_to(2000);
        sim.state.rollRate = 1.25 * range.full_scale;
        sim.state.pitchRate = 1.25 * range.full_scale;
        sim.state.yawRate = -1.25 * range.full_scale;
        ASSERT_EQ(sample_count(), 1U);
        packet = read_packet();
        EXPECT_EQ(packet.gyro[0], INT16_MAX) << "config " << unsigned(range.config);
        EXPECT_EQ(packet.gyro[1], INT16_MAX) << "config " << unsigned(range.config);
        EXPECT_EQ(packet.gyro[2], INT16_MIN) << "config " << unsigned(range.config);
    }
}

// a new range applies from the next sample on, without moving it, and only
// to its own sensor
TEST_F(ICM40609Changes, AccelRangeKeepsTimes)
{
    run_to(5250);
    write(REG_ACCEL_CONFIG0, 0x26);
    run_to(10000);
    ASSERT_EQ(sample_count(), 10U);
    for (uint8_t ms=1; ms<=10; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms, ms <= 5 ? 1 : 2, 1);
    }
}

TEST_F(ICM40609Changes, GyroRangeKeepsTimes)
{
    run_to(5250);
    write(REG_GYRO_CONFIG0, 0x26);
    run_to(10000);
    ASSERT_EQ(sample_count(), 10U);
    for (uint8_t ms=1; ms<=10; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms, 1, ms <= 5 ? 1 : 2);
    }
}

// ODR and range are in the same register.  The gyro is at 200 Hz from 0.25 on
// and gets a new range at 7.25, between its samples at 5.25 and 10.25.  The
// sample it repeats until then is still the old one.  At 17.25 both change
// back in one write
TEST_F(ICM40609Changes, GyroRangeAtOtherOdr)
{
    run_to(250);
    write(REG_GYRO_CONFIG0, 0x07);
    run_to(7250);
    write(REG_GYRO_CONFIG0, 0x27);
    run_to(17250);
    write(REG_GYRO_CONFIG0, 0x06);
    run_to(20000);
    ASSERT_EQ(sample_count(), 20U);
    for (uint8_t ms=1; ms<=20; ms++) {
        const float gyro_ms = ms <= 5 ? 0 : ms <= 10 ? 5.25 : ms <= 15 ? 10.25 : ms <= 18 ? 15.25 : ms - 0.75;
        const bool new_range = ms > 10 && ms <= 18;
        expect_packet_at(read_packet(), ms, ms, gyro_ms, 1, new_range ? 2 : 1);
    }
}

TEST_F(ICM40609Changes, AccelRangeAtOtherOdr)
{
    run_to(250);
    write(REG_ACCEL_CONFIG0, 0x07);
    run_to(7250);
    write(REG_ACCEL_CONFIG0, 0x27);
    run_to(17250);
    write(REG_ACCEL_CONFIG0, 0x06);
    run_to(20000);
    ASSERT_EQ(sample_count(), 20U);
    for (uint8_t ms=1; ms<=20; ms++) {
        const float accel_ms = ms <= 5 ? 0 : ms <= 10 ? 5.25 : ms <= 15 ? 10.25 : ms <= 18 ? 15.25 : ms - 0.75;
        const bool new_range = ms > 10 && ms <= 18;
        expect_packet_at(read_packet(), ms, accel_ms, ms, new_range ? 2 : 1, 1);
    }
}

// the range of a sensor that is off does not change the sample it repeats,
// even if it is a reserved code
TEST_F(ICM40609Changes, RangeOfAccelThatIsOff)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x0C);
    write(REG_ACCEL_CONFIG0, 0x86);
    run_to(8250);
    write(REG_ACCEL_CONFIG0, 0x26);
    run_to(10000);
    ASSERT_EQ(sample_count(), 10U);
    for (uint8_t ms=1; ms<=10; ms++) {
        expect_packet_at(read_packet(), ms, MIN(ms, 5), ms);
    }
}

// a sensor that has not been on since the reset has no last sample.  Its
// data are zero until it is ready (section 13.27).  The devices behind the
// HAL live through all tests and would keep the last sample of an earlier
// one, so this needs a device of its own
TEST_F(ICM40609Changes, FirstStartGivesZeros)
{
    // allocated, as the model relies on zeroed memory, and never freed:
    // simulated devices live as long as the simulation
    auto *imu = NEW_NOTHROW SITL::ICM40609_SPI();
    ASSERT_NE(imu, nullptr);
    imu->init();
    const uint8_t writes[][2] {
        { REG_FIFO_CONFIG, 0x80 },
        { REG_FIFO_CONFIG1, 0x07 },
        { REG_INTF_CONFIG0, 0xC0 },
        { REG_GYRO_CONFIG0, ODR_1KHZ },
        { REG_ACCEL_CONFIG0, ODR_1KHZ },
        { REG_PWR_MGMT0, 0x0F },
    };
    for (const auto &w : writes) {
        SITL::SPI::spi_ioc_transfer segment {};
        segment.tx_buf = (uint64_t)w;
        segment.len = sizeof(w);
        SITL::SPI::spi_ioc_transfer *data = &segment;
        ASSERT_EQ(imu->rdwr(1, data), 0);
    }
    set_time_zero();
    while (now_us < zero_us + 32000) {
        update_device(*imu);
        step(250);
    }
    for (uint8_t ms=10; ms<=32; ms++) {
        const uint8_t address = REG_FIFO_DATA | READ_FLAG;
        Packet packet {};
        SITL::SPI::spi_ioc_transfer segments[2] {};
        segments[0].tx_buf = (uint64_t)&address;
        segments[0].len = 1;
        segments[1].rx_buf = (uint64_t)&packet;
        segments[1].len = sizeof(packet);
        SITL::SPI::spi_ioc_transfer *data = segments;
        ASSERT_EQ(imu->rdwr(2, data), 0);
        EXPECT_EQ(packet.timestamp, uint16_t(zero_us + ms*1000));
        for (uint8_t axis=0; axis<3; axis++) {
            EXPECT_EQ(packet.accel[axis], raw_at(axis, ms)) << "packet at " << unsigned(ms);
            EXPECT_EQ(packet.gyro[axis], ms < 30 ? 0 : raw_at(3 + axis, ms)) << "packet at " << unsigned(ms);
        }
    }
}

#endif  // AP_SIM_ICM40609_ENABLED

AP_GTEST_MAIN()
