#include <AP_gtest.h>

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <unistd.h>
#include <vector>

#include <SITL/SIM_Aircraft.h>
#include <SITL/SIM_ICM40609_SPI.h>
#include <SITL/SITL.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if AP_SIM_ICM40609_ENABLED

/*
  register writes by a second master on the bus of the simulated ICM-40609

  SITL_ICM40609_TAMPER names a schedule, read once when the device starts:

      # start_us, period_us, count, register, value
      5000, 0, 1, 0x4E, 0x00

  A period of 0 is a single write; a count of 0 goes on for ever.  Each
  write is logged in the file <schedule>.applied.csv.

  The gyro and accel are off in most of these tests, so any register value
  is accepted and only the writes are tested, not what a sensor makes of them
 */

static SITL::SIM sim;

// ICM-40609-D datasheet DS-000330 Rev 1.2, bank 0
static const uint8_t REG_FIFO_CONFIG = 0x16;
static const uint8_t REG_FIFO_COUNTH = 0x2E;
static const uint8_t REG_FIFO_DATA = 0x30;
static const uint8_t REG_INTF_CONFIG0 = 0x4C;
static const uint8_t REG_SIGNAL_PATH_RESET = 0x4B;
static const uint8_t REG_PWR_MGMT0 = 0x4E;
static const uint8_t REG_GYRO_CONFIG0 = 0x4F;
static const uint8_t REG_ACCEL_CONFIG0 = 0x50;
static const uint8_t REG_FIFO_CONFIG1 = 0x5F;
static const uint8_t REG_BANK_SEL = 0x76;

static const char *ENV_NAME = "SITL_ICM40609_TAMPER";
static const char *ENV_TEST_DIR = "ICM40609_TAMPER_TEST_DIR";
static const char *LOG_HEADER = "seq,row,scheduled_us,applied_us,reg,old,new,result";

class TestAircraft final : public SITL::Aircraft {
public:
    TestAircraft() : SITL::Aircraft("+") {}
    void update(const struct sitl_input &input) override {}
};

class ICM40609Tamper : public ::testing::Test {
protected:
    void SetUp() override {
        // a directory of its own for each test, so that two runs at the same
        // time do not mix.  A death test starts the program again, that one
        // finds the directory in the environment
        const char *dir = getenv(ENV_TEST_DIR);
        if (dir == nullptr) {
            std::string name = ::testing::TempDir() + "icm40609_tamper_XXXXXX";
            ASSERT_NE(mkdtemp(&name[0]), nullptr);
            setenv(ENV_TEST_DIR, name.c_str(), 1);
            dir = getenv(ENV_TEST_DIR);
        }
        test_dir = dir;
        schedule_path = test_dir + "/schedule.txt";
        unsetenv(ENV_NAME);
        // end, rather than wait for ever, on a panic nobody expects
        setenv("SITL_PANIC_EXIT", "1", 1);
        if (aircraft == nullptr) {
            aircraft = NEW_NOTHROW TestAircraft();
            ASSERT_NE(aircraft, nullptr);
        }
        set_clock(1);  // zero would mean the wall clock
    }

    void TearDown() override {
        unsetenv(ENV_NAME);
        remove(schedule_path.c_str());
        remove(log_path().c_str());
        EXPECT_EQ(rmdir(test_dir.c_str()), 0);
        unsetenv(ENV_TEST_DIR);
    }

    std::string log_path() const {
        return schedule_path + ".applied.csv";
    }

    // a new device that finds this schedule when it starts
    void start_with(const std::string &schedule) {
        FILE *f = fopen(schedule_path.c_str(), "w");
        ASSERT_NE(f, nullptr);
        EXPECT_EQ(fwrite(schedule.data(), 1, schedule.size(), f), schedule.size());
        fclose(f);
        setenv(ENV_NAME, schedule_path.c_str(), 1);
        start();
    }

    void start() {
        // allocated, as the model relies on zeroed memory, and never freed:
        // simulated devices live as long as the simulation
        imu = NEW_NOTHROW SITL::ICM40609_SPI();
        ASSERT_NE(imu, nullptr);
        imu->init();
        write(REG_GYRO_CONFIG0, 0x06);
        write(REG_ACCEL_CONFIG0, 0x06);
    }

    // one simulation step: the devices are updated while the clock still
    // shows the previous step, then the clock moves, then drivers run
    void step(uint32_t step_us = 250) {
        imu->update(*aircraft);
        set_clock(now_us + step_us);
    }

    void run_until(uint64_t end_us) {
        while (now_us < end_us) {
            step();
        }
    }

    // the driver's side of the bus
    void write(uint8_t reg, uint8_t value) {
        const uint8_t buf[2] { reg, value };
        SITL::SPI::spi_ioc_transfer segment {};
        segment.tx_buf = (uint64_t)buf;
        segment.len = sizeof(buf);
        SITL::SPI::spi_ioc_transfer *data = &segment;
        EXPECT_EQ(imu->rdwr(1, data), 0);
    }

    void read(uint8_t reg, uint8_t *out, uint16_t len) {
        const uint8_t address = reg | 0x80;
        SITL::SPI::spi_ioc_transfer segments[2] {};
        segments[0].tx_buf = (uint64_t)&address;
        segments[0].len = 1;
        segments[1].rx_buf = (uint64_t)out;
        segments[1].len = len;
        SITL::SPI::spi_ioc_transfer *data = segments;
        EXPECT_EQ(imu->rdwr(2, data), 0);
    }

    uint8_t read(uint8_t reg) {
        uint8_t value = 0xFF;
        read(reg, &value, 1);
        return value;
    }

    // as the driver does it.  The accel is ready after 10 ms; from then on
    // there is a packet every 1000 us
    void power_on_1khz() {
        write(REG_FIFO_CONFIG, 0x80);
        write(REG_FIFO_CONFIG1, 0x07);
        write(REG_INTF_CONFIG0, 0xC0);
        write(REG_PWR_MGMT0, 0x0F);
    }

    uint16_t sample_count() {
        uint8_t count[2] {};
        read(REG_FIFO_COUNTH, count, sizeof(count));
        return count[0] | count[1] << 8;
    }

    // the lines of the log after its header
    std::vector<std::string> log_lines() {
        std::vector<std::string> lines;
        FILE *f = fopen(log_path().c_str(), "r");
        if (f == nullptr) {
            return lines;
        }
        char line[200];
        while (fgets(line, sizeof(line), f) != nullptr) {
            std::string s = line;
            while (!s.empty() && s.back() == '\n') {
                s.pop_back();
            }
            lines.push_back(s);
        }
        fclose(f);
        if (!lines.empty()) {
            EXPECT_EQ(lines[0], LOG_HEADER);
            lines.erase(lines.begin());
        }
        return lines;
    }

#ifdef __linux__
    // the open file behind the log
    int log_fd() {
        for (int fd=0; fd<256; fd++) {
            char link[64];
            char target[1024] {};
            snprintf(link, sizeof(link), "/proc/self/fd/%d", fd);
            if (readlink(link, target, sizeof(target)-1) > 0 && log_path() == target) {
                return fd;
            }
        }
        return -1;
    }
#endif

    void expect_log(const std::vector<std::string> &expected) {
        EXPECT_EQ(log_lines(), expected);
    }

    void set_clock(uint64_t time_us) {
        now_us = time_us;
        hal.scheduler->stop_clock(now_us);
    }

    std::string test_dir;
    std::string schedule_path;
    SITL::ICM40609_SPI *imu = nullptr;
    uint64_t now_us = 0;

private:
    static TestAircraft *aircraft;
};

TestAircraft *ICM40609Tamper::aircraft;

TEST_F(ICM40609Tamper, NothingWithoutSchedule)
{
    start();
    run_until(10001);
    EXPECT_EQ(read(REG_PWR_MGMT0), 0x00);
    EXPECT_EQ(read(REG_GYRO_CONFIG0), 0x06);
    EXPECT_EQ(read(REG_ACCEL_CONFIG0), 0x06);
    FILE *f = fopen(log_path().c_str(), "r");
    EXPECT_EQ(f, nullptr);
    if (f != nullptr) {
        fclose(f);
    }
}

// a write takes effect at the first simulation step that is not before its
// time, and ahead of what the driver does in that step
TEST_F(ICM40609Tamper, SingleWrite)
{
    start_with("# comment\n\n5100, 0, 1, 0x4F, 0x26  # and one here\n");
    while (now_us < 10001) {
        step();
        EXPECT_EQ(read(REG_GYRO_CONFIG0), now_us < 5100 ? 0x06 : 0x26) << "at " << now_us;
    }
    expect_log({ "1,1,5100,5251,0x4F,0x06,0x26,ok" });
}

// the end of a long comment is not a line of its own
TEST_F(ICM40609Tamper, LongComment)
{
    for (const unsigned len : { 253, 254, 255, 256, 5000 }) {
        set_clock(1);
        remove(log_path().c_str());
        start_with("#" + std::string(len, ' ') + "2001, 0, 1, 0x4F, 0x46\n"
                   "3001, 0, 1, 0x4F, 0x26\n");
        run_until(4001);
        expect_log({ "1,1,3001,3001,0x4F,0x06,0x26,ok" });
    }
}

// the time of a write must not depend on what the driver does
TEST_F(ICM40609Tamper, SameTimeWithoutDriver)
{
    start_with("5100, 0, 1, 0x4F, 0x26\n");
    run_until(10001);
    expect_log({ "1,1,5100,5251,0x4F,0x06,0x26,ok" });
    EXPECT_EQ(read(REG_GYRO_CONFIG0), 0x26);
}

// the driver repairs the register and the attacker comes back, three times
TEST_F(ICM40609Tamper, RepeatedWrite)
{
    start_with("2001, 1000, 3, 0x4F, 0x26\n");
    uint8_t seen = 0;
    while (now_us < 10001) {
        step();
        if (read(REG_GYRO_CONFIG0) == 0x26) {
            seen++;
            write(REG_GYRO_CONFIG0, 0x06);
        }
    }
    EXPECT_EQ(seen, 3);
    EXPECT_EQ(read(REG_GYRO_CONFIG0), 0x06);
    expect_log({
        "1,1,2001,2001,0x4F,0x06,0x26,ok",
        "2,1,3001,3001,0x4F,0x06,0x26,ok",
        "3,1,4001,4001,0x4F,0x06,0x26,ok",
    });
}

// attempts that change nothing are attempts too
TEST_F(ICM40609Tamper, SameValueIsLogged)
{
    start_with("2001, 1000, 2, 0x4F, 0x26\n");
    run_until(5001);
    expect_log({
        "1,1,2001,2001,0x4F,0x06,0x26,ok",
        "2,1,3001,3001,0x4F,0x26,0x26,ok",
    });
}

TEST_F(ICM40609Tamper, WithoutEnd)
{
    start_with("1001, 250, 0, 0x4F, 0x26\n");
    run_until(101001);
    EXPECT_EQ(read(REG_GYRO_CONFIG0), 0x26);
    std::vector<std::string> expected;
    for (unsigned i=0; i<=400; i++) {
        const std::string t = std::to_string(1001 + i*250);
        expected.push_back(std::to_string(i+1) + ",1," + t + "," + t + (i == 0 ? ",0x4F,0x06,0x26,ok" : ",0x4F,0x26,0x26,ok"));
    }
    expect_log(expected);
}

// two rows for the same time are applied in the order of the file, with
// nothing from the driver in between.  The register between them is left alone
TEST_F(ICM40609Tamper, TwoRegistersAtOnce)
{
    start_with("3001, 0, 1, 0x50, 0x26\n"
               "3001, 0, 1, 0x4E, 0x10\n");
    run_until(2751);
    EXPECT_EQ(read(REG_PWR_MGMT0), 0x00);
    EXPECT_EQ(read(REG_ACCEL_CONFIG0), 0x06);
    step();
    EXPECT_EQ(read(REG_PWR_MGMT0), 0x10);
    EXPECT_EQ(read(REG_GYRO_CONFIG0), 0x06);
    EXPECT_EQ(read(REG_ACCEL_CONFIG0), 0x26);
    expect_log({
        "1,1,3001,3001,0x50,0x06,0x26,ok",
        "2,2,3001,3001,0x4E,0x00,0x10,ok",
    });
}

// both rates are changed at the same time while the sensor is on.  They
// differ between the two writes, which must not leave a trace
TEST_F(ICM40609Tamper, BothRatesWhileOn)
{
    start_with("100001, 0, 1, 0x4F, 0x07\n"
               "100001, 0, 1, 0x50, 0x07\n");
    power_on_1khz();
    run_until(100001);
    write(REG_SIGNAL_PATH_RESET, 0x02);
    EXPECT_EQ(sample_count(), 0U);
    run_until(109751);
    EXPECT_EQ(sample_count(), 1U);
    run_until(110001);
    EXPECT_EQ(sample_count(), 2U);
    expect_log({ "1,1,100001,100001,0x4F,0x06,0x07,ok",
                 "2,2,100001,100001,0x50,0x06,0x07,ok" });
}

// rows that fall into the same step keep the order of their times
TEST_F(ICM40609Tamper, EarlierTimeFirst)
{
    start_with("3200, 0, 1, 0x4F, 0x26\n"
               "3100, 0, 1, 0x4F, 0x46\n");
    run_until(4001);
    EXPECT_EQ(read(REG_GYRO_CONFIG0), 0x26);
    expect_log({
        "1,2,3100,3251,0x4F,0x06,0x46,ok",
        "2,1,3200,3251,0x4F,0x46,0x26,ok",
    });
}

// writing what is there already does not disturb the samples
TEST_F(ICM40609Tamper, SameValueKeepsPhase)
{
    start_with("1101, 250, 0, 0x4E, 0x0F\n"
               "1101, 250, 0, 0x4F, 0x06\n"
               "1101, 250, 0, 0x50, 0x06\n");
    power_on_1khz();
    run_until(20001);
    ASSERT_EQ(sample_count(), 11U);
    uint8_t packets[11*16];
    read(REG_FIFO_DATA, packets, sizeof(packets));
    for (uint8_t i=0; i<11; i++) {
        const uint16_t timestamp = packets[i*16 + 14] | packets[i*16 + 15] << 8;
        EXPECT_EQ(timestamp, 10001 + i*1000);
    }
    // each of the three was written at every step from 1251 to 20001
    EXPECT_EQ(log_lines().size(), 3*76U);
}

// a sample that is due at the time of the write is still taken the old way,
// whether the simulation or the driver gets there first
TEST_F(ICM40609Tamper, SampleBeforeWrite)
{
    for (const bool driver_active : { false, true }) {
        set_clock(1);
        start_with("13001, 0, 1, 0x4E, 0x00\n");
        power_on_1khz();
        while (now_us < 16001) {
            step();
            if (driver_active) {
                EXPECT_EQ(read(REG_PWR_MGMT0), now_us < 13001 ? 0x0F : 0x00) << "at " << now_us;
            }
        }
        EXPECT_EQ(sample_count(), 4U) << "driver active: " << driver_active;
    }
}

// one register is rewritten all the time while another one changes once,
// the case that keeps the stock checker on the first register
TEST_F(ICM40609Tamper, RewriteOneChangeOther)
{
    start_with("1001, 500, 5, 0x4F, 0x26\n"
               "2001, 0, 1, 0x50, 0x46\n");
    uint8_t seen = 0;
    while (now_us < 5001) {
        step();
        if (read(REG_GYRO_CONFIG0) == 0x26) {
            seen++;
            write(REG_GYRO_CONFIG0, 0x06);
        }
        EXPECT_EQ(read(REG_ACCEL_CONFIG0), now_us < 2001 ? 0x06 : 0x46) << "at " << now_us;
    }
    EXPECT_EQ(seen, 5);
    EXPECT_EQ(log_lines().size(), 6U);
}

// a period shorter than the simulation step gives one write per step; the
// ones in between cannot be told apart and are not made up for
TEST_F(ICM40609Tamper, PeriodBelowStep)
{
    start_with("1001, 100, 3, 0x4F, 0x26\n");
    run_until(3001);
    expect_log({
        "1,1,1001,1001,0x4F,0x06,0x26,ok",
        "2,1,1101,1251,0x4F,0x26,0x26,ok",
        "3,1,1301,1501,0x4F,0x26,0x26,ok",
    });
}

// the three registers are in bank 0.  With another bank selected the write
// would hit something else, so it is left out, and the log says so
TEST_F(ICM40609Tamper, OtherBankSelected)
{
    start_with("2001, 0, 1, 0x4F, 0x26\n");
    write(REG_BANK_SEL, 1);
    run_until(3001);
    EXPECT_EQ(read(REG_BANK_SEL), 1);
    write(REG_BANK_SEL, 0);
    EXPECT_EQ(read(REG_GYRO_CONFIG0), 0x06);
    expect_log({ "1,1,2001,2001,0x4F,,0x26,bank" });
}

// a vehicle that reboots starts the simulation again.  What was logged
// before stays, and a second header marks the new start
TEST_F(ICM40609Tamper, RestartKeepsLog)
{
    start_with("2001, 0, 1, 0x4F, 0x26\n");
    run_until(3001);
    set_clock(1);
    start();
    run_until(3001);
    expect_log({
        "1,1,2001,2001,0x4F,0x06,0x26,ok",
        LOG_HEADER,
        "1,1,2001,2001,0x4F,0x06,0x26,ok",
    });
}

// a panic goes to stdout, a death test looks at stderr
#define EXPECT_PANIC(statement, message) \
    EXPECT_EXIT({ \
        dup2(STDERR_FILENO, STDOUT_FILENO); \
        statement; \
        exit(0); \
    }, ::testing::ExitedWithCode(1), message)

// a run whose attack was silently left out would look like a good result
TEST_F(ICM40609Tamper, BadScheduleStops)
{
    ::testing::FLAGS_gtest_death_test_style = "threadsafe";

    setenv(ENV_NAME, schedule_path.c_str(), 1);
    EXPECT_PANIC(start(), "can't open tamper schedule");
    // a directory can be opened, but not read
    setenv(ENV_NAME, ::testing::TempDir().c_str(), 1);
    EXPECT_PANIC(start(), "can't read tamper schedule");

    EXPECT_PANIC(start_with(""), "no writes in tamper schedule");
    EXPECT_PANIC(start_with("# 5000, 0, 1, 0x4F, 0x26\n"), "no writes in tamper schedule");
    EXPECT_PANIC(start_with("1, 0, 1, 0x4F, 0x01\n2, 0, 1, 0x4F, 0x02\n3, 0, 1, 0x4F, 0x03\n"
                            "4, 0, 1, 0x4F, 0x04\n5, 0, 1, 0x4F, 0x05\n6, 0, 1, 0x4F, 0x06\n"
                            "7, 0, 1, 0x4F, 0x07\n8, 0, 1, 0x4F, 0x08\n9, 0, 1, 0x4F, 0x09\n"),
                 "more than 8 lines in tamper schedule");

    // text after a zero byte must not go unseen, with and without line end
    const std::string zero_byte = std::string("5000, 0, 1, 0x4F, 0x26") + '\0' + ", 7";
    EXPECT_PANIC(start_with(zero_byte), "bad line in tamper schedule");
    EXPECT_PANIC(start_with(zero_byte + "\n"), "bad line in tamper schedule");

    for (const char *line : {
             "5000, 0, 1, 0x4F",                 // value missing
             "5000, 0, 1, 0x4F, ",
             "5000, 0, 1, 0x4F, 0x26, 7",        // one field too many
             "5000, 0, 1, 0x4F, 0x26 7",
             "5000, 0, 1, 0x16, 0x00",           // not one of the three registers
             "5000, 0, 1, 0x4F, 0x126",          // not a byte
             "5000, 0, 2, 0x4F, 0x26",           // two writes, no period
             "5000, 0, 0, 0x4F, 0x26",           // no end and no period
             "-1, 0, 1, 0x4F, 0x26",             // before the start
             "+5000, 0, 1, 0x4F, 0x26",
             "5000, 4294967296, 2, 0x4F, 0x26",  // period and count have 32 bits
             "5000, 1000, 4294967296, 0x4F, 0x26",
             "9223372036854775808, 0, 1, 0x4F, 0x26",
             "99999999999999999999, 0, 1, 0x4F, 0x26",
             "0x1388, 0, 1, 0x4F, 0x26",         // times are decimal
             "5000, 0, 1, 79, 38",               // registers and values are in hex
             "5000, 0, 1, 4F, 0x26",
             "5000, 0, 1, 0x4F, 26",
             "5000, 0, 1, 0x4F, 0x",
             "5000, 0, 1, 0x4F, 0x0x",
             "5000, 0, 1, 0x4F, 0x0x26",
             "5000, 0, 1, 0x4F, 0x 26",
             "5000, 0, 1, 0x+4F, 0x26",
         }) {
        SCOPED_TRACE(line);
        EXPECT_PANIC(start_with(line), "bad line in tamper schedule");
    }
}

#ifdef __linux__
// without a complete log the time of an attack is not known
TEST_F(ICM40609Tamper, LogFailureStops)
{
    ::testing::FLAGS_gtest_death_test_style = "threadsafe";

    // a full disk from the start
    EXPECT_PANIC({
        EXPECT_EQ(symlink("/dev/full", log_path().c_str()), 0);
        start_with("2001, 0, 1, 0x4F, 0x26\n");
    }, "can't write tamper log");
    remove(log_path().c_str());

    // and one that fills up later
    EXPECT_PANIC({
        start_with("2001, 0, 1, 0x4F, 0x26\n");
        EXPECT_NE(dup2(open("/dev/full", O_WRONLY), log_fd()), -1);
        run_until(3001);
    }, "can't write tamper log");
}

// a reboot replaces the program and must not leave the old file open
TEST_F(ICM40609Tamper, LogClosedOnReboot)
{
    start_with("2001, 0, 1, 0x4F, 0x26\n");
    const int fd = log_fd();
    ASSERT_NE(fd, -1);
    const int flags = fcntl(fd, F_GETFD);
    ASSERT_NE(flags, -1);
    EXPECT_TRUE(flags & FD_CLOEXEC);
}
#endif  // __linux__

#endif  // AP_SIM_ICM40609_ENABLED

AP_GTEST_MAIN()
