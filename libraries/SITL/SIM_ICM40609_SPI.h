/*
  Simulated ICM-40609 on an SPI bus

  The register and FIFO model is shared with the I2C device; this class
  only translates between the two bus protocols.

  It can also play a second master that writes to the registers of the
  sensor behind the driver's back.  The environment variable
  SITL_ICM40609_TAMPER names a schedule, read when the device starts:

      # start_us, period_us, count, register, value
      60000000, 1000, 0, 0x4F, 0x26
      65000000, 0, 1, 0x4E, 0x00

  Times are simulated time since boot.  A period of 0 is a single write, a
  count of 0 goes on for ever.  Only PWR_MGMT0, GYRO_CONFIG0 and
  ACCEL_CONFIG0 can be written.  Each write is logged in the file
  <schedule>.applied.csv.  A mistake in the schedule or a log that can't
  be written stops the simulation.
*/

#pragma once

#include "SIM_config.h"

#if AP_SIM_ICM40609_ENABLED

#include <stdio.h>

#include "SIM_ICM40609.h"
#include "SIM_SPIDevice.h"

namespace SITL {

class ICM40609_SPI : public SPIDevice
{
public:
    void init() override {
        imu.init();
        tamper_init();
    }

    void update(const class Aircraft &aircraft) override {
        tamper_run();
        imu.update(aircraft);
    }

    int rdwr(uint8_t count, SPI::spi_ioc_transfer *&tfrs) override;

private:
    ICM40609 imu;

    // one line of the schedule
    struct TamperRow {
        uint64_t next_us;
        uint32_t period_us;
        uint32_t writes_left;
        bool endless;
        uint8_t reg;
        uint8_t value;
    };
    static const uint8_t max_tamper_rows = 8;
    TamperRow tamper_rows[max_tamper_rows];
    uint8_t num_tamper_rows;
    uint32_t tamper_writes;
    FILE *tamper_log;

    void tamper_init();
    // apply all writes that are due.  Called both when the simulation steps
    // and ahead of each transaction of the driver, so that the time of a
    // write does not depend on what the driver does
    void tamper_run();
    void tamper_write(const TamperRow &row, uint64_t now_us);
    void tamper_log_line(const char *line);
    uint8_t tamper_read_register(uint8_t reg);
};

} // namespace SITL

#endif  // AP_SIM_ICM40609_ENABLED
