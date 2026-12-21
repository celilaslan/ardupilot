#include "SIM_ICM40609_SPI.h"

#if AP_SIM_ICM40609_ENABLED

#include <ctype.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>

using namespace SITL;

// read one number of a schedule line and the separator after it.  Decimal,
// or hex with 0x; nothing else that the C library would take for a number
static bool read_field(const char *&text, bool hex, uint64_t max, char separator, uint64_t &value)
{
    static const char *blanks = " \t\r\n";
    text += strspn(text, blanks);
    if (hex) {
        if (strncmp(text, "0x", 2) != 0) {
            return false;
        }
        text += 2;
    }
    const uint8_t base = hex ? 16 : 10;
    const char *first_digit = text;
    value = 0;
    while (hex ? isxdigit((uint8_t)*text) : isdigit((uint8_t)*text)) {
        const uint8_t digit = isdigit((uint8_t)*text) ? *text - '0' : tolower(*text) - 'a' + 10;
        if (value > (max - digit) / base) {
            return false;
        }
        value = value * base + digit;
        text++;
    }
    if (text == first_digit) {
        return false;
    }
    text += strspn(text, blanks);
    return *text++ == separator;
}

void ICM40609_SPI::tamper_init()
{
    const char *path = getenv("SITL_ICM40609_TAMPER");
    if (path == nullptr) {
        return;
    }

    // anything wrong with the schedule stops the simulation: a run without
    // the writes that were asked for must not pass for one with them
    FILE *f = fopen(path, "r");
    if (f == nullptr) {
        AP_HAL::panic("ICM40609_SPI: can't open tamper schedule %s", path);
    }
    char *line = nullptr;
    size_t line_size = 0;
    ssize_t len;
    while ((len = getline(&line, &line_size, f)) != -1) {
        if (strlen(line) != (size_t)len) {
            // a zero byte would hide the rest of the line
            AP_HAL::panic("ICM40609_SPI: bad line in tamper schedule: %s", line);
        }
        char *comment = strchr(line, '#');
        if (comment != nullptr) {
            *comment = '\0';
        }
        const char *text = line;
        if (text[strspn(text, " \t\r\n")] == '\0') {
            continue;
        }
        uint64_t start_us, period_us, count, reg, value;
        if (!read_field(text, false, INT64_MAX, ',', start_us) ||
            !read_field(text, false, UINT32_MAX, ',', period_us) ||
            !read_field(text, false, UINT32_MAX, ',', count) ||
            !read_field(text, true, UINT8_MAX, ',', reg) ||
            !read_field(text, true, UINT8_MAX, '\0', value) ||
            (period_us == 0 && count != 1) ||
            (reg != ICM40609DevReg::PWR_MGMT0 &&
             reg != ICM40609DevReg::GYRO_CONFIG0 &&
             reg != ICM40609DevReg::ACCEL_CONFIG0)) {
            AP_HAL::panic("ICM40609_SPI: bad line in tamper schedule: %s", line);
        }
        if (num_tamper_rows == max_tamper_rows) {
            AP_HAL::panic("ICM40609_SPI: more than %u lines in tamper schedule", (unsigned)max_tamper_rows);
        }
        TamperRow &row = tamper_rows[num_tamper_rows++];
        row.next_us = start_us;
        row.period_us = period_us;
        row.writes_left = count;
        row.endless = count == 0;
        row.reg = reg;
        row.value = value;
    }
    if (ferror(f)) {
        AP_HAL::panic("ICM40609_SPI: can't read tamper schedule %s", path);
    }
    free(line);
    fclose(f);
    if (num_tamper_rows == 0) {
        AP_HAL::panic("ICM40609_SPI: no writes in tamper schedule %s", path);
    }

    // add to an existing log, as a vehicle that reboots comes here again
    char log_path[1024];
    if (snprintf(log_path, sizeof(log_path), "%s.applied.csv", path) >= (int)sizeof(log_path)) {
        AP_HAL::panic("ICM40609_SPI: tamper schedule path too long");
    }
    tamper_log = fopen(log_path, "a");
    if (tamper_log == nullptr) {
        AP_HAL::panic("ICM40609_SPI: can't open tamper log %s", log_path);
    }
    // do not hand the open file to the program that a reboot starts
    if (fcntl(fileno(tamper_log), F_SETFD, FD_CLOEXEC) == -1) {
        AP_HAL::panic("ICM40609_SPI: can't set up tamper log %s", log_path);
    }
    tamper_log_line("seq,row,scheduled_us,applied_us,reg,old,new,result");
    ::printf("ICM40609_SPI: %u lines in tamper schedule %s\n", (unsigned)num_tamper_rows, path);
}

void ICM40609_SPI::tamper_run()
{
    if (num_tamper_rows == 0) {
        return;
    }
    const uint64_t now_us = AP_HAL::micros64();
    while (true) {
        // the earliest write that is due, the first line if there are two
        TamperRow *due = nullptr;
        for (uint8_t i=0; i<num_tamper_rows; i++) {
            TamperRow &row = tamper_rows[i];
            if ((row.endless || row.writes_left > 0) &&
                row.next_us <= now_us &&
                (due == nullptr || row.next_us < due->next_us)) {
                due = &row;
            }
        }
        if (due == nullptr) {
            return;
        }
        tamper_write(*due, now_us);
        if (!due->endless) {
            due->writes_left--;
        }
        if (due->period_us > 0) {
            // times that were missed within this step are skipped
            due->next_us += ((now_us - due->next_us) / due->period_us + 1) * due->period_us;
        }
    }
}

void ICM40609_SPI::tamper_write(const TamperRow &row, uint64_t now_us)
{
    char old_value[5] = "";
    const char *result = "bank";

    // the registers are in bank 0, a write now would hit something else
    if ((tamper_read_register(ICM40609DevReg::BANK_SEL) & 0x07) == 0) {
        snprintf(old_value, sizeof(old_value), "0x%02X", (unsigned)tamper_read_register(row.reg));

        // a write like any other on the bus: samples up to now are taken with
        // the old value, and the sensor reacts as it does to its driver
        uint8_t buf[2] { row.reg, row.value };
        I2C::i2c_msg msg {};
        msg.buf = buf;
        msg.len = sizeof(buf);
        I2C::i2c_rdwr_ioctl_data transaction { &msg, 1 };
        I2C::i2c_rdwr_ioctl_data *data = &transaction;
        if (imu.rdwr(data) != 0) {
            AP_HAL::panic("ICM40609_SPI: tamper write failed");
        }
        result = "ok";
    }

    char line[100];
    snprintf(line, sizeof(line), "%u,%u,%llu,%llu,0x%02X,%s,0x%02X,%s",
             (unsigned)++tamper_writes,
             unsigned(&row - tamper_rows) + 1,
             (unsigned long long)row.next_us,
             (unsigned long long)now_us,
             (unsigned)row.reg, old_value, (unsigned)row.value, result);
    tamper_log_line(line);
}

// each line goes to the file at once, to keep it whatever happens to the
// simulation next.  A run with an incomplete log is worth nothing, so stop
void ICM40609_SPI::tamper_log_line(const char *line)
{
    if (fprintf(tamper_log, "%s\n", line) < 0 || fflush(tamper_log) != 0) {
        AP_HAL::panic("ICM40609_SPI: can't write tamper log");
    }
}

uint8_t ICM40609_SPI::tamper_read_register(uint8_t reg)
{
    uint8_t value = 0;
    I2C::i2c_msg msgs[2] {};
    msgs[0].buf = &reg;
    msgs[0].len = 1;
    msgs[1].flags = I2C_M_RD;
    msgs[1].buf = &value;
    msgs[1].len = 1;
    I2C::i2c_rdwr_ioctl_data transaction { msgs, 2 };
    I2C::i2c_rdwr_ioctl_data *data = &transaction;
    if (imu.rdwr(data) != 0) {
        AP_HAL::panic("ICM40609_SPI: tamper read failed");
    }
    return value;
}

int ICM40609_SPI::rdwr(uint8_t count, SPI::spi_ioc_transfer *&tfrs)
{
    // the second master goes first if both are due
    tamper_run();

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
