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

    void power_on(uint8_t odr) {
        write(REG_GYRO_CONFIG0, odr);
        write(REG_ACCEL_CONFIG0, odr);
        write(REG_PWR_MGMT0, 0x0F);      // gyro and accel in low noise mode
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
        const uint32_t ms = (now_us - power_on_us) / 1000;
        sim.state.xAccel = mid_step(raw_value(0, ms)) * accel_scale;
        sim.state.yAccel = mid_step(raw_value(1, ms)) * accel_scale;
        sim.state.zAccel = mid_step(raw_value(2, ms)) * accel_scale;
        sim.state.rollRate = mid_step(raw_value(3, ms)) * gyro_scale_dps;
        sim.state.pitchRate = mid_step(raw_value(4, ms)) * gyro_scale_dps;
        sim.state.yawRate = mid_step(raw_value(5, ms)) * gyro_scale_dps;
        hal.scheduler->stop_clock(now_us);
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

    // check all bytes of the packet sampled this long after power on, at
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
    uint64_t power_on_us = 0;

    // a different value for each axis and each millisecond
    static int16_t raw_value(uint8_t axis, uint32_t ms) {
        const int16_t value = 1000*(axis+1) + ms;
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
    power_on(ODR_1KHZ);
    run_for(3000);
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
  changes of the power mode while the sensor is running, as another master
  on the bus can make them.  Sections are those of DS-000330 Rev 1.2.  It
  leaves open what happens to the sample times and to a FIFO that still
  holds packets.  Assumed here:
   - packets stay readable after the sensors are off
   - a sensor keeps its sample times when only the other one is changed
   - a sensor that is switched on has its first sample one period later
 */
class ICM40609Changes : public ICM40609Samples {
protected:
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

    // the motion changes each millisecond, so the data show when they were
    // sampled.  All times are in milliseconds after time zero
    void expect_packet_at(const Packet &packet, uint32_t ms, uint32_t accel_ms, uint32_t gyro_ms) {
        // accel, gyro and ODR timestamp.  The last two bits mark a change of
        // ODR (section 6.2); the driver ignores them
        EXPECT_EQ(packet.header & 0xFC, 0x68) << "packet at " << ms;
        EXPECT_EQ(packet.timestamp, uint16_t(zero_us + ms*1000)) << "packet at " << ms;
        const uint32_t zero_ms = (zero_us - power_on_us) / 1000;
        for (uint8_t axis=0; axis<3; axis++) {
            EXPECT_EQ(packet.accel[axis], raw_value(axis, zero_ms + accel_ms))
                << "packet at " << ms << " accel axis " << unsigned(axis);
            EXPECT_EQ(packet.gyro[axis], raw_value(3 + axis, zero_ms + gyro_ms))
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

// a gyro that is switched on at 15.25 has its samples at 16.25, 17.25 and so
// on.  The accel and the packets stay at the full milliseconds, so each
// packet has the gyro sample from 0.75 ms before
TEST_F(ICM40609Changes, GyroOnAgain)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x03);
    run_to(15250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(20000);
    ASSERT_EQ(sample_count(), 20U);
    for (uint8_t ms=1; ms<=20; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms <= 16 ? MIN(ms, 5) : ms - 1);
    }
    // the same long after
    run_to(115000);
    flush();
    run_to(120000);
    ASSERT_EQ(sample_count(), 5U);
    for (uint8_t ms=116; ms<=120; ms++) {
        expect_packet_at(read_packet(), ms, ms, ms - 1);
    }
}

// the same for the accel.  Now the gyro is the one that kept going, and the
// packets stay with it
TEST_F(ICM40609Changes, AccelOnAgain)
{
    run_to(5250);
    write(REG_PWR_MGMT0, 0x0C);
    run_to(15250);
    write(REG_PWR_MGMT0, 0x0F);
    run_to(20000);
    ASSERT_EQ(sample_count(), 20U);
    for (uint8_t ms=1; ms<=20; ms++) {
        expect_packet_at(read_packet(), ms, ms <= 16 ? MIN(ms, 5) : ms - 1, ms);
    }
    run_to(115000);
    flush();
    run_to(120000);
    ASSERT_EQ(sample_count(), 5U);
    for (uint8_t ms=116; ms<=120; ms++) {
        expect_packet_at(read_packet(), ms, ms - 1, ms);
    }
}

#endif  // AP_SIM_ICM40609_ENABLED

AP_GTEST_MAIN()
