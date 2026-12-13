/*
 * Copyright (C) 2021  Peter Barker. All rights reserved.
 *
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "SPIDevice.h"

#include <AP_HAL/AP_HAL.h>
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && !defined(HAL_BUILD_AP_PERIPH)

#include <SITL/SITL.h>

extern const AP_HAL::HAL& hal;

using namespace HALSITL;

/*
 * SPIBus
 */
class SPIBus {
    friend class SPIDeviceManager;
public:

    SPIBus(uint8_t _bus) :
        bus{_bus}
        { }

    uint8_t bus;
    Semaphore sem;
    int ioctl(uint8_t cs_pin, uint8_t ioctl_number, void *data) {
        return _ioctl(cs_pin, ioctl_number, data);
    }
    void _timer_tick(); // in lieu of a thread-per-bus
    AP_HAL::Device::PeriodicHandle register_periodic_callback(uint32_t period_usec, AP_HAL::Device::PeriodicCb cb);
    bool adjust_periodic_callback(AP_HAL::Device::PeriodicHandle h, uint32_t period_usec);

    class SPIBus *next;

private:
    int _ioctl(uint8_t cs_pin, uint8_t ioctl_number, void *data);

    struct callback_info {
        struct callback_info *next;
        AP_HAL::Device::PeriodicCb cb;
        uint32_t period_usec;
        uint64_t next_usec;
    } *callbacks = nullptr;

    // only the thread that moves simulated time uses this
    bool in_timer_tick = false;

    // the bus whose callbacks this thread is running, if any.  It stands
    // in for the per-bus threads on ChibiOS
    static thread_local SPIBus *callback_bus;

    static uint8_t spi_buscount;

};

uint8_t SPIBus::spi_buscount;
thread_local SPIBus *SPIBus::callback_bus;

// FIXME: do the whole subdev dance here and get an actual FD to do an ioctl on?
int SPIBus::_ioctl(uint8_t cs_pin, uint8_t ioctl_number, void *data)
{
    SITL::SIM *sitl = AP::sitl();
    return sitl->spi_ioctl(bus, cs_pin, ioctl_number, data);
}

AP_HAL::Device::PeriodicHandle SPIBus::register_periodic_callback(uint32_t period_usec, AP_HAL::Device::PeriodicCb cb)
{
    if (period_usec == 0) {
        // would never leave _timer_tick()
        return nullptr;
    }

    // mostly swiped from ChibiOS:
    SPIBus::callback_info *callback = NEW_NOTHROW SPIBus::callback_info;
    if (callback == nullptr) {
        return nullptr;
    }
    callback->cb = cb;
    callback->period_usec = period_usec;
    callback->next_usec = AP_HAL::micros64() + period_usec;

    // add to linked list of callbacks on thread
    callback->next = callbacks;
    callbacks = callback;
    return callback;
}

// same deadline rules as bus_thread() and adjust_timer() in
// AP_HAL_ChibiOS/Device.cpp.  How often a callback really runs also
// depends on the simulation step, as time only moves in steps
void SPIBus::_timer_tick()
{
    if (in_timer_tick) {
        // a callback is letting simulated time pass
        return;
    }
    in_timer_tick = true;

    // a callback that lets time pass can have other buses run inside it
    SPIBus *outer_bus = callback_bus;
    callback_bus = this;

    const uint64_t now = AP_HAL::micros64();
    for (struct callback_info *ci = callbacks; ci != nullptr; ci = ci->next) {
        if (now >= ci->next_usec) {
            // missed periods are skipped, not replayed
            while (now >= ci->next_usec) {
                ci->next_usec += ci->period_usec;
            }
            WITH_SEMAPHORE(sem);
            ci->cb();
        }
    }

    callback_bus = outer_bus;
    in_timer_tick = false;
}

bool SPIBus::adjust_periodic_callback(AP_HAL::Device::PeriodicHandle h, uint32_t period_usec)
{
    if (callback_bus != this) {
        // ChibiOS only allows this from the bus thread
        return false;
    }
    if (period_usec == 0) {
        return false;
    }

    struct callback_info *ci = static_cast<struct callback_info *>(h);
    ci->period_usec = period_usec;
    ci->next_usec = AP_HAL::micros64() + period_usec;

    return true;
}

/*
 * SPIDeviceManager
 */
SPIBus *SPIDeviceManager::buses;

SPIDeviceManager::SPIDeviceManager()
{
}

static const struct SPIDriverInfo {
    // SPIDriver *driver;
    uint8_t busid; // used for device IDs in parameters
    // uint8_t dma_channel_rx;
    // uint8_t dma_channel_tx;
} spi_devices[] = {
    { 0, },
    { 1, },
    { 2, },
};

// name, bus, cs_pin
SPIDesc SPIDeviceManager::device_table[] = {
    { "ramtron", 0, 0 },
    { "dataflash", 1, 0},
    { "icm40609", 2, 0 },
};

AP_HAL::SPIDevice *
SPIDeviceManager::get_device_ptr(const char *name)
{
    // this was swiped from AP_HAL_ChibiOS

    /* Find the bus description in the table */
    uint8_t i;
    for (i = 0; i<ARRAY_SIZE(device_table); i++) {
        if (strcmp(device_table[i].name, name) == 0) {
            break;
        }
    }
    if (i == ARRAY_SIZE(device_table)) {
        return nullptr;
    }

    SPIDesc &desc = device_table[i];

    // find the bus
    SPIBus *busp;
    for (busp = buses; busp; busp = (SPIBus *)busp->next) {
        if (busp->bus == desc.bus) {
            break;
        }
    }
    if (busp == nullptr) {
        // create a new one
        busp = NEW_NOTHROW SPIBus(desc.bus);
        if (busp == nullptr) {
            return nullptr;
        }
        busp->next = buses;
        busp->bus = desc.bus;

        buses = busp;
    }

    return NEW_NOTHROW SPIDevice(*busp, desc);
}

void SPIDeviceManager::_timer_tick()
{
    for (SPIBus *busp = buses; busp != nullptr; busp = busp->next) {
        busp->_timer_tick();
    }
}

/*
 * SPIDevice
 */

SPIDevice::SPIDevice(SPIBus &_bus, SPIDesc &_device_desc)
    : bus(_bus)
    , device_desc(_device_desc)
{
    if (_bus.bus >= ARRAY_SIZE(spi_devices)) {
        AP_HAL::panic("SPIDevice: bus %u out of range", (unsigned)_bus.bus);
    }
    set_device_bus(spi_devices[_bus.bus].busid);
    set_device_address(_device_desc.cs_pin);
}

AP_HAL::Semaphore *SPIDevice::get_semaphore()
{
    return &bus.sem;
}

/*
  low level transfer function - swiped from the Linux HAL
 */
// this is copied into the SITL SPI layer
struct spi_ioc_transfer {
	uint64_t tx_buf;
	uint64_t rx_buf;

	uint32_t len;
	// uint32_t speed_hz;

	// uint16_t delay_usecs;
	// uint8_t bits_per_word;
	// uint8_t cs_change;
};

#define SPI_TRANSACTION_1LONG 17
#define SPI_TRANSACTION_2LONG 18

bool SPIDevice::transfer(const uint8_t *send, uint32_t send_len,
                         uint8_t *recv, uint32_t recv_len)
{
    bus.sem.check_owner();

    struct spi_ioc_transfer msgs[2] = { };
    unsigned nmsgs = 0;

    if (send && send_len != 0) {
        msgs[nmsgs].tx_buf = (uint64_t) send;
        msgs[nmsgs].rx_buf = 0;
        msgs[nmsgs].len = send_len;
        nmsgs++;
    }

    if (recv && recv_len != 0) {
        msgs[nmsgs].tx_buf = 0;
        msgs[nmsgs].rx_buf = (uint64_t) recv;
        msgs[nmsgs].len = recv_len;
        nmsgs++;
    }

    if (!nmsgs) {
        return false;
    }

    uint8_t ioctl_number;
    switch (nmsgs) {
    case 1:
        ioctl_number = SPI_TRANSACTION_1LONG;
        break;
    case 2:
        ioctl_number = SPI_TRANSACTION_2LONG;
        break;
    default:
        abort();
    }
    const int r = bus.ioctl(device_desc.cs_pin, ioctl_number, &msgs);

    if (r == -1) {
        hal.console->printf("SPIDevice: error transferring data\n");
        return false;
    }

    return true;
}

bool SPIDevice::transfer_fullduplex(const uint8_t *send, uint8_t *recv, uint32_t len)
{
    bus.sem.check_owner();

    // send and receive happen in the same segment, unlike in transfer()
    struct spi_ioc_transfer msg = { };
    msg.tx_buf = (uint64_t) send;
    msg.rx_buf = (uint64_t) recv;
    msg.len = len;

    const int r = bus.ioctl(device_desc.cs_pin, SPI_TRANSACTION_1LONG, &msg);

    if (r == -1) {
        hal.console->printf("SPIDevice: error transferring data\n");
        return false;
    }

    return true;
}

AP_HAL::Device::PeriodicHandle SPIDevice::register_periodic_callback(uint32_t period_usec, AP_HAL::Device::PeriodicCb cb)
{
    return bus.register_periodic_callback(period_usec, cb);
}

bool SPIDevice::adjust_periodic_callback(AP_HAL::Device::PeriodicHandle h, uint32_t period_usec)
{
    return bus.adjust_periodic_callback(h, period_usec);
}

#endif // HAL_BOARD_SITL
