/*
  Simulated ICM-40609 on an SPI bus

  The register and FIFO model is shared with the I2C device; this class
  only translates between the two bus protocols.
*/

#pragma once

#include "SIM_config.h"

#if AP_SIM_ICM40609_ENABLED

#include "SIM_ICM40609.h"
#include "SIM_SPIDevice.h"

namespace SITL {

class ICM40609_SPI : public SPIDevice
{
public:
    void init() override {
        imu.init();
    }

    void update(const class Aircraft &aircraft) override {
        imu.update(aircraft);
    }

    int rdwr(uint8_t count, SPI::spi_ioc_transfer *&tfrs) override;

private:
    ICM40609 imu;
};

} // namespace SITL

#endif  // AP_SIM_ICM40609_ENABLED
