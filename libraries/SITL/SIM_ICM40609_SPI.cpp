#include "SIM_ICM40609_SPI.h"

#if AP_SIM_ICM40609_ENABLED

using namespace SITL;

int ICM40609_SPI::rdwr(uint8_t count, SPI::spi_ioc_transfer *&tfrs)
{
    // all segments of one call share a chip select, so on the wire they
    // are one run of bytes: the address, then data.  Working on a copy
    // also keeps the address when tx_buf and rx_buf are the same memory
    uint8_t frame[1 + 2048];  // the address and a full hardware FIFO
    uint32_t len = 0;
    for (uint8_t i=0; i<count; i++) {
        const SPI::spi_ioc_transfer &tfr = tfrs[i];
        if (tfr.len > sizeof(frame) - len) {
            AP_HAL::panic("ICM40609_SPI: transfer too long");
        }
        if (tfr.tx_buf != 0) {
            memcpy(&frame[len], (const uint8_t*)tfr.tx_buf, tfr.len);
        } else {
            memset(&frame[len], 0, tfr.len);
        }
        len += tfr.len;
    }
    if (len < 2) {
        // DS-000330 section 8.5: an operation takes two or more bytes
        return -1;
    }

    // the first bit is set for a read, the other seven are the register
    const bool is_read = (frame[0] & 0x80) != 0;
    uint8_t reg = frame[0] & 0x7F;

    I2C::i2c_msg msgs[2] {};
    I2C::i2c_rdwr_ioctl_data transaction { msgs, 0 };
    if (is_read) {
        msgs[0].buf = &reg;
        msgs[0].len = 1;
        msgs[1].flags = I2C_M_RD;
        msgs[1].buf = &frame[1];
        msgs[1].len = len - 1;
        transaction.nmsgs = 2;
    } else {
        msgs[0].buf = frame;
        msgs[0].len = len;
        transaction.nmsgs = 1;
    }
    I2C::i2c_rdwr_ioctl_data *data = &transaction;
    if (imu.rdwr(data) == -1) {
        return -1;
    }

    // the device has nothing to say while it receives an address or a
    // write; a driver must not rely on what it sees there
    memset(frame, 0, is_read ? 1 : len);

    uint32_t ofs = 0;
    for (uint8_t i=0; i<count; i++) {
        const SPI::spi_ioc_transfer &tfr = tfrs[i];
        if (tfr.rx_buf != 0) {
            memcpy((uint8_t*)tfr.rx_buf, &frame[ofs], tfr.len);
        }
        ofs += tfr.len;
    }
    return 0;
}

#endif  // AP_SIM_ICM40609_ENABLED
