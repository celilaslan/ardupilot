#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/SPIDevice.h>
#include <AP_HAL_SITL/Scheduler.h>
#include <SITL/SITL.h>

#include <stdio.h>
#include <stdlib.h>
#include <thread>
#include <unistd.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// the SPI layer passes its transfers to the simulation singleton
static SITL::SIM sim;

/*
  periodic callbacks must follow the rules of a ChibiOS bus thread; see
  DeviceBus::bus_thread() and DeviceBus::adjust_timer()
 */

// callbacks can not be unregistered, so each test leaves its callback
// behind and simulated time only ever moves forward
static uint64_t test_start_us = 1000000;

// move simulated time, then do what the simulation does after each step
static void step_to(uint64_t time_us)
{
    hal.scheduler->stop_clock(time_us);
    HALSITL::Scheduler::_run_io_procs();
}

// true if a thread other than the caller could take the bus now
static bool bus_is_free(AP_HAL::Semaphore *sem)
{
    bool taken = false;
    std::thread other([&]() {
        taken = sem->take_nonblocking();
        if (taken) {
            sem->give();
        }
    });
    other.join();
    return taken;
}

class PeriodicUser {
public:
    PeriodicUser(const char *name) :
        dev(hal.spi->get_device_ptr(name))
    { }

    // ownership of the device stays here, as for a sensor driver
    AP_HAL::SPIDevice *dev;
    AP_HAL::Device::PeriodicHandle handle;

    uint32_t calls;
    uint32_t calls_without_bus;
    uint32_t depth;
    uint32_t max_depth;

    // what the callback does in addition to counting
    uint32_t rephase_period_us;
    uint32_t time_spent_us;
    bool rephase_from_other_thread;
    bool rephase_to_zero;
    PeriodicUser *rephase_other;

    void start(uint32_t period_us) {
        handle = dev->register_periodic_callback(period_us, FUNCTOR_BIND_MEMBER(&PeriodicUser::update, void));
    }

    void unexpected() {
        ADD_FAILURE() << "callback should not have been registered";
    }

private:
    void update() {
        calls++;
        depth++;
        max_depth = MAX(max_depth, depth);
        if (bus_is_free(dev->get_semaphore())) {
            calls_without_bus++;
        }
        if (rephase_from_other_thread) {
            bool accepted = true;
            std::thread other([&]() {
                accepted = dev->adjust_periodic_callback(handle, 100);
            });
            other.join();
            EXPECT_FALSE(accepted);
        }
        if (rephase_to_zero) {
            EXPECT_FALSE(dev->adjust_periodic_callback(handle, 0));
        }
        if (time_spent_us != 0) {
            // time passes while the callback runs, then the simulation
            // gets to run its tick again before the callback is done
            const uint32_t spent = time_spent_us;
            time_spent_us = 0;
            step_to(AP_HAL::micros64() + spent);
        }
        if (rephase_period_us != 0) {
            EXPECT_TRUE(dev->adjust_periodic_callback(handle, rephase_period_us));
        }
        if (rephase_other != nullptr) {
            EXPECT_FALSE(rephase_other->dev->adjust_periodic_callback(rephase_other->handle, 100));
        }
        depth--;
    }
};

class SPIPeriodic : public ::testing::Test {
protected:
    void SetUp() override {
        test_start_us += 1000000;
        t0 = test_start_us;
        step_to(t0);
        user = NEW_NOTHROW PeriodicUser("ramtron");
        ASSERT_NE(user, nullptr);
        ASSERT_NE(user->dev, nullptr);
        user->start(1000);
    }

    uint64_t t0;
    PeriodicUser *user;
};

TEST_F(SPIPeriodic, RunsOnceAtDeadline)
{
    step_to(t0 + 999);
    EXPECT_EQ(user->calls, 0U);
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
    // the simulation can tick more than once at the same time
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
    step_to(t0 + 1999);
    EXPECT_EQ(user->calls, 1U);
    step_to(t0 + 2000);
    EXPECT_EQ(user->calls, 2U);
}

TEST_F(SPIPeriodic, MissedPeriodsAreNotReplayed)
{
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
    // 2000, 3000 and 4000 have passed
    step_to(t0 + 4500);
    EXPECT_EQ(user->calls, 2U);
    step_to(t0 + 4500);
    EXPECT_EQ(user->calls, 2U);
    // without rephasing the callback stays on its original grid
    step_to(t0 + 4999);
    EXPECT_EQ(user->calls, 2U);
    step_to(t0 + 5000);
    EXPECT_EQ(user->calls, 3U);
}

TEST_F(SPIPeriodic, CallbackCanRephaseItself)
{
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
    user->rephase_period_us = 1000;
    step_to(t0 + 4500);
    EXPECT_EQ(user->calls, 2U);
    step_to(t0 + 5000);
    EXPECT_EQ(user->calls, 2U);
    step_to(t0 + 5499);
    EXPECT_EQ(user->calls, 2U);
    step_to(t0 + 5500);
    EXPECT_EQ(user->calls, 3U);
}

TEST_F(SPIPeriodic, RephaseChangesPeriod)
{
    user->rephase_period_us = 500;
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
    user->rephase_period_us = 0;
    step_to(t0 + 1499);
    EXPECT_EQ(user->calls, 1U);
    step_to(t0 + 1500);
    EXPECT_EQ(user->calls, 2U);
    step_to(t0 + 2000);
    EXPECT_EQ(user->calls, 3U);
}

TEST_F(SPIPeriodic, RephaseOnlyFromCallback)
{
    // ChibiOS refuses this call from any thread but the bus thread
    EXPECT_FALSE(user->dev->adjust_periodic_callback(user->handle, 100));
    step_to(t0 + 999);
    EXPECT_EQ(user->calls, 0U);
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
}

TEST_F(SPIPeriodic, RephaseOnlyFromBusThread)
{
    // another thread asks while the callback is running
    user->rephase_from_other_thread = true;
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
    step_to(t0 + 1999);
    EXPECT_EQ(user->calls, 1U);
    step_to(t0 + 2000);
    EXPECT_EQ(user->calls, 2U);
}

// on ChibiOS each bus has its own thread, so a callback on one bus can
// not move a callback on another
TEST_F(SPIPeriodic, RephaseOnlyFromOwnBus)
{
    PeriodicUser *other = NEW_NOTHROW PeriodicUser("dataflash");
    ASSERT_NE(other, nullptr);
    ASSERT_NE(other->dev, nullptr);
    ASSERT_NE(other->dev->bus_num(), user->dev->bus_num());
    other->start(1500);
    other->rephase_other = user;

    // the other callback runs inside this one, as time passes here.
    // Afterwards this callback must still be able to move itself
    user->time_spent_us = 1000;
    user->rephase_period_us = 2000;
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
    EXPECT_EQ(other->calls, 1U);
    user->rephase_period_us = 0;

    other->rephase_other = nullptr;

    // moved to 2000 after the time that passed
    step_to(t0 + 3999);
    EXPECT_EQ(user->calls, 1U);
    step_to(t0 + 4000);
    EXPECT_EQ(user->calls, 2U);
}

TEST_F(SPIPeriodic, ZeroPeriodIsRefused)
{
    // a callback without a period would never leave the bus tick
    EXPECT_EQ(user->dev->register_periodic_callback(0, FUNCTOR_BIND(user, &PeriodicUser::unexpected, void)), nullptr);

    user->rephase_to_zero = true;
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
    step_to(t0 + 1999);
    EXPECT_EQ(user->calls, 1U);
    step_to(t0 + 2000);
    EXPECT_EQ(user->calls, 2U);
}

TEST_F(SPIPeriodic, HoldsBusOnlyDuringCallback)
{
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
    EXPECT_EQ(user->calls_without_bus, 0U);
    EXPECT_TRUE(bus_is_free(user->dev->get_semaphore()));
}

TEST_F(SPIPeriodic, CallbackIsNotReentered)
{
    // the callback runs past two of its own deadlines
    user->time_spent_us = 2500;
    step_to(t0 + 1000);
    EXPECT_EQ(user->calls, 1U);
    EXPECT_EQ(user->max_depth, 1U);
    step_to(t0 + 3500);
    EXPECT_EQ(user->calls, 2U);
}

/*
  a full duplex transfer is a single segment that carries both buffers.
  The simulated RAMTRON takes one command or data phase per segment, so
  reading its ID takes one segment for the command and one for the reply
 */
static const uint8_t RDID = 0x9f;
static const uint8_t ID_LEN = 9;

class SPIFullDuplex : public ::testing::Test {
protected:
    void SetUp() override {
        // the simulated RAMTRON creates its storage file in the
        // current directory
        ASSERT_NE(getcwd(old_dir, sizeof(old_dir)), nullptr);
        ASSERT_NE(mkdtemp(temp_dir), nullptr);
        temp_dir_made = true;
        ASSERT_EQ(chdir(temp_dir), 0);
        dir_changed = true;
        dev = hal.spi->get_device_ptr("ramtron");
        ASSERT_NE(dev, nullptr);
    }

    void TearDown() override {
        // this also runs if SetUp() failed, so only undo what was done
        delete dev;
        if (dir_changed) {
            EXPECT_EQ(chdir(old_dir), 0);
        }
        if (temp_dir_made) {
            char storage[sizeof(temp_dir) + 32];
            snprintf(storage, sizeof(storage), "%s/RAMTRON-FM25V02.dat", temp_dir);
            unlink(storage);
            EXPECT_EQ(rmdir(temp_dir), 0);
        }
    }

    static void expect_id(const uint8_t *buf) {
        const uint8_t id[ID_LEN] { 0x7F, 0x7F, 0x7F, 0x7F, 0x7F, 0x7F, 0xC2, 0x22, 0x00 };
        for (uint8_t i=0; i<ID_LEN; i++) {
            EXPECT_EQ(buf[i], id[i]) << "byte " << unsigned(i);
        }
    }

    AP_HAL::SPIDevice *dev = nullptr;
    char old_dir[1024];
    char temp_dir[32] = "/tmp/test_spi_device_XXXXXX";
    bool temp_dir_made = false;
    bool dir_changed = false;
};

TEST_F(SPIFullDuplex, SeparateBuffers)
{
    WITH_SEMAPHORE(dev->get_semaphore());
    const uint8_t command[ID_LEN] { RDID };
    const uint8_t dummy[ID_LEN] {};
    uint8_t recv[ID_LEN] {};
    EXPECT_TRUE(dev->transfer_fullduplex(command, recv, 1));
    // a second segment would already have fetched the reply
    ASSERT_EQ(recv[0], 0);
    EXPECT_TRUE(dev->transfer_fullduplex(dummy, recv, ID_LEN));
    expect_id(recv);
}

TEST_F(SPIFullDuplex, SharedBuffer)
{
    WITH_SEMAPHORE(dev->get_semaphore());
    uint8_t buf[ID_LEN] { RDID };
    EXPECT_TRUE(dev->transfer_fullduplex(buf, 1));
    ASSERT_EQ(buf[0], RDID);
    EXPECT_TRUE(dev->transfer_fullduplex(buf, ID_LEN));
    expect_id(buf);
}

TEST_F(SPIFullDuplex, HalfDuplexUnchanged)
{
    WITH_SEMAPHORE(dev->get_semaphore());
    const uint8_t send[1] { RDID };
    uint8_t recv[ID_LEN] {};
    EXPECT_TRUE(dev->transfer(send, sizeof(send), recv, sizeof(recv)));
    expect_id(recv);
}

AP_GTEST_MAIN()
