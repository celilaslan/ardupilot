#pragma once

#include "SIM_config.h"

#if AP_SIM_ICM40609_ENABLED

#include "SIM_Invensense_v3.h"

namespace SITL {

class ICM40609DevReg : public InvensenseV3DevReg {
public:
};

class ICM40609 : public InvensenseV3
{
public:
    void init() override {
        InvensenseV3::init();

        set_register(ICM40609DevReg::WHOAMI, (uint8_t)0x3b);

        // reset values, DS-000330 Rev 1.2 sections 14.2-14.5 and 15.1-15.3
        user_bank(1).set_register(InvensenseV3Bank1Reg::GYRO_CONFIG_STATIC2, (uint8_t)0x03);
        user_bank(1).set_register(InvensenseV3Bank1Reg::GYRO_CONFIG_STATIC3, (uint8_t)0x3f);
        user_bank(1).set_register(InvensenseV3Bank1Reg::GYRO_CONFIG_STATIC4, (uint8_t)0x81);
        user_bank(1).set_register(InvensenseV3Bank1Reg::GYRO_CONFIG_STATIC5, (uint8_t)0x3f);
        user_bank(2).set_register(InvensenseV3Bank2Reg::ACCEL_CONFIG_STATIC2, (uint8_t)0x7f);
        user_bank(2).set_register(InvensenseV3Bank2Reg::ACCEL_CONFIG_STATIC3, (uint8_t)0x81);
        user_bank(2).set_register(InvensenseV3Bank2Reg::ACCEL_CONFIG_STATIC4, (uint8_t)0x3f);
    }

    float accel_scale() const override { return (GRAVITY_MSS / 1024); }

private:
};

} // namespace SITL

#endif  // AP_SIM_ICM40609_ENABLED
