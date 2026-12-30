#include "lsm6dso.h"
#include "../../util/i2c_safe.h"
#include "../../util/log.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "imu_sensor.h"
#include "pico/error.h"
#include "pico/time.h"
#include <stdio.h>

#define WHO_AM_I   0x0F
#define CTRL1_XL   0x10
#define CTRL2_G    0x11
#define CTRL3_C    0x12
#define CTRL4_C    0x13
#define CTRL6_C    0x15
#define CTRL8_XL   0x17
#define OUT_TEMP_L 0x20
#define OUTX_L_G   0x22

#define WRITE_MASK 0x7F
#define READ_MASK  0x80

#define LSM6DSO_ID 0x6C
#define LSM6DS3_ID 0x69

#define SENSOR_I2C_BAUDRATE      1000000u
#define LSM6DS3_I2C_BAUDRATE     400000u // the LSM6DS3 is not specified for more
#define I2C_RECOVERY_PULSE_COUNT 9u
#define I2C_RECOVERY_DELAY_US    5u
#define LSM6DSO_I2C_TIMEOUT_US   2000u

static uint i2c_baudrate(const struct imu_sensor *imu) {
    return imu->type == IMU_TYPE_LSM6DS3 ? LSM6DS3_I2C_BAUDRATE : SENSOR_I2C_BAUDRATE;
}

static bool lsm6dso_recover_bus(struct imu_sensor *imu) {
    return i2c_recover_bus(imu->comm.i2c.instance, imu->comm.i2c.sda_gpio, imu->comm.i2c.scl_gpio, i2c_baudrate(imu),
                           I2C_RECOVERY_PULSE_COUNT, I2C_RECOVERY_DELAY_US);
}

static void lsm6dso_maybe_recover_timeout(struct imu_sensor *imu, int rc) {
    if (rc != PICO_ERROR_TIMEOUT) {
        return;
    }

    lsm6dso_recover_bus(imu);
}

static bool write_register(struct imu_sensor *imu, uint8_t reg, uint8_t data) {
    if (imu->protocol == IMU_PROTOCOL_SPI) {
        uint8_t buf[2];
        buf[0] = reg & WRITE_MASK;
        buf[1] = data;
        gpio_put(imu->comm.spi.cs_gpio, 0);
        spi_write_blocking(imu->comm.spi.instance, buf, 2);
        gpio_put(imu->comm.spi.cs_gpio, 1);
    } else {
        uint8_t buf[2] = {reg, data};
        int rc = i2c_write_timeout_bounded_us(imu->comm.i2c.instance, imu->comm.i2c.address, buf, 2, false,
                                              LSM6DSO_I2C_TIMEOUT_US);
        if (rc < 0) {
            lsm6dso_maybe_recover_timeout(imu, rc);
            return false;
        }
    }
    return true;
}

static uint8_t read_register(struct imu_sensor *imu, uint8_t reg) {
    uint8_t buf[1];
    if (imu->protocol == IMU_PROTOCOL_SPI) {
        uint8_t reg_addr = reg | READ_MASK;
        gpio_put(imu->comm.spi.cs_gpio, 0);
        spi_write_blocking(imu->comm.spi.instance, &reg_addr, 1);
        spi_read_blocking(imu->comm.spi.instance, 0, buf, 1);
        gpio_put(imu->comm.spi.cs_gpio, 1);
    } else {
        int rc = i2c_write_timeout_bounded_us(imu->comm.i2c.instance, imu->comm.i2c.address, &reg, 1, true,
                                              LSM6DSO_I2C_TIMEOUT_US);
        if (rc < 0) {
            lsm6dso_maybe_recover_timeout(imu, rc);
            return 0;
        }

        rc = i2c_read_timeout_bounded_us(imu->comm.i2c.instance, imu->comm.i2c.address, buf, 1, false,
                                         LSM6DSO_I2C_TIMEOUT_US);
        if (rc < 0) {
            lsm6dso_maybe_recover_timeout(imu, rc);
            return 0;
        }
    }
    return buf[0];
}

static bool read_registers(struct imu_sensor *imu, uint8_t reg, uint8_t *buf, size_t len) {
    if (imu->protocol == IMU_PROTOCOL_SPI) {
        uint8_t reg_addr = reg | READ_MASK;
        gpio_put(imu->comm.spi.cs_gpio, 0);
        spi_write_blocking(imu->comm.spi.instance, &reg_addr, 1);
        spi_read_blocking(imu->comm.spi.instance, 0, buf, len);
        gpio_put(imu->comm.spi.cs_gpio, 1);
    } else {
        int rc = i2c_write_timeout_bounded_us(imu->comm.i2c.instance, imu->comm.i2c.address, &reg, 1, true,
                                              LSM6DSO_I2C_TIMEOUT_US);
        if (rc < 0) {
            lsm6dso_maybe_recover_timeout(imu, rc);
            return false;
        }

        rc = i2c_read_timeout_bounded_us(imu->comm.i2c.instance, imu->comm.i2c.address, buf, len, false,
                                         LSM6DSO_I2C_TIMEOUT_US);
        if (rc < 0) {
            lsm6dso_maybe_recover_timeout(imu, rc);
            return false;
        }
    }

    return true;
}

void lsm6dso_init(struct imu_sensor *imu) {
    if (imu->protocol == IMU_PROTOCOL_SPI) {
        spi_init(imu->comm.spi.instance, 1000000);
        spi_set_format(imu->comm.spi.instance, 8, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);
        gpio_set_function(imu->comm.spi.sck_gpio, GPIO_FUNC_SPI);
        gpio_set_function(imu->comm.spi.mosi_gpio, GPIO_FUNC_SPI);
        gpio_set_function(imu->comm.spi.miso_gpio, GPIO_FUNC_SPI);

        gpio_init(imu->comm.spi.cs_gpio);
        gpio_set_dir(imu->comm.spi.cs_gpio, GPIO_OUT);
        gpio_put(imu->comm.spi.cs_gpio, 1);
    } else {
        i2c_init(imu->comm.i2c.instance, i2c_baudrate(imu));
        gpio_set_function(imu->comm.i2c.sda_gpio, GPIO_FUNC_I2C);
        gpio_set_function(imu->comm.i2c.scl_gpio, GPIO_FUNC_I2C);
        gpio_pull_up(imu->comm.i2c.sda_gpio);
        gpio_pull_up(imu->comm.i2c.scl_gpio);
    }

    sleep_ms(10);

    LOG("IMU", "LSM6DSO Resetting...\n");
    write_register(imu, CTRL3_C, 0x01);
    sleep_ms(10);

    imu->available = lsm6dso_check_availability(imu);
    if (!imu->available) {
        return;
    }

    if (imu->protocol == IMU_PROTOCOL_I2C) {
        i2c_set_baudrate(imu->comm.i2c.instance, i2c_baudrate(imu));
    }
    LOG("IMU", "Found %s\n", imu->type == IMU_TYPE_LSM6DS3 ? "LSM6DS3" : "LSM6DSO");
    imu_sensor_start(imu, IMU_DEFAULT_SAMPLE_RATE);

    // Set scale factors based on config
    // ±8g (FS_XL=11): 0.244 mg/LSB → 1g = 4096 LSB
    // 1000dps (FS_G=10): 35 mdps/LSB → 1 dps = 28.57 LSB
    imu->accel_lsb_per_g = 4096.0f;
    imu->gyro_lsb_per_dps = 28.57f;
}

struct filter {
    uint16_t cutoff_hz;
    uint8_t bits;
};

// Returns the widest filter that removes everything a recording at this sample rate can't show, or the narrowest one.
// The filters must be sorted from wide to narrow.
static uint8_t select_filter(const struct filter *filters, size_t count, uint16_t sample_rate) {
    size_t i = 0;
    while (i < count - 1 && filters[i].cutoff_hz > sample_rate / 2) { i++; }
    return filters[i].bits;
}
#define SELECT_FILTER(filters, sample_rate) select_filter(filters, sizeof(filters) / sizeof(filters[0]), sample_rate)

// Both chips run faster than the sample rate, so that every sample is recent. Vibrations above half the sample rate
// would show up as slow movements that didn't happen, so the chip has to filter them out.
uint8_t lsm6dso_get_settings(const struct imu_sensor *imu, uint16_t sample_rate, struct imu_setting *settings) {
    // CTRL8_XL: LPF2 bandwidth at 1.66 kHz, from ODR/4 to ODR/800
    static const struct filter dso_accel[] = {{417, 0x00}, {167, 0x20}, {83, 0x40}, {37, 0x60},
                                              {17, 0x80},  {8, 0xA0},   {4, 0xC0},  {2, 0xE0}};
    // CTRL6_C: LPF1 bandwidth at 1.66 kHz
    static const struct filter dso_gyro[] = {{453, 3}, {304, 0}, {221, 1}, {167, 2},
                                             {100, 4}, {50, 5},  {25, 6},  {13, 7}};
    // CTRL1_XL: bandwidth of the analog filter
    static const struct filter ds3_accel[] = {{400, 0}, {200, 1}, {100, 2}, {50, 3}};

    const uint8_t disable_i2c = imu->protocol == IMU_PROTOCOL_SPI ? 0x04 : 0x00;
    uint8_t count = 0;

    settings[count++] = (struct imu_setting){CTRL3_C, 0x44};
    if (imu->type == IMU_TYPE_LSM6DS3) {
        // This chip has no separate gyroscope filter. Its bandwidth is about a third of the output data rate, so use
        // the slowest rate that is still at least twice the sample rate.
        uint8_t gyro_rate = 0x80; // 1.66 kHz
        if (sample_rate <= 104) {
            gyro_rate = 0x50; // 208 Hz
        } else if (sample_rate <= 208) {
            gyro_rate = 0x60; // 416 Hz
        } else if (sample_rate <= 416) {
            gyro_rate = 0x70; // 833 Hz
        }
        settings[count++] = (struct imu_setting){CTRL4_C, 0x80 | disable_i2c}; // use the accelerometer bandwidth below
        settings[count++] = (struct imu_setting){CTRL2_G, gyro_rate | 0x08};   // 1000dps
        settings[count++] =
            (struct imu_setting){CTRL1_XL, 0x8C | SELECT_FILTER(ds3_accel, sample_rate)}; // 1.66kHz ODR, ±8g
    } else {
        settings[count++] = (struct imu_setting){CTRL4_C, 0x02 | disable_i2c}; // use the gyroscope filter below
        settings[count++] = (struct imu_setting){CTRL6_C, SELECT_FILTER(dso_gyro, sample_rate)};
        settings[count++] = (struct imu_setting){CTRL8_XL, SELECT_FILTER(dso_accel, sample_rate)};
        settings[count++] = (struct imu_setting){CTRL2_G, 0x88};  // 1.66kHz ODR, 1000dps
        settings[count++] = (struct imu_setting){CTRL1_XL, 0x8E}; // 1.66kHz ODR, ±8g, second filter on
    }
    return count;
}

bool lsm6dso_write_setting(struct imu_sensor *imu, struct imu_setting setting) {
    return write_register(imu, setting.reg, setting.value);
}

bool lsm6dso_check_availability(struct imu_sensor *imu) {
    uint8_t id = 0;
    for (int i = 0; i < 5; i++) {
        id = read_register(imu, WHO_AM_I);
        if (id == LSM6DSO_ID) {
            return true;
        }
        if (id == LSM6DS3_ID) {
            imu->type = IMU_TYPE_LSM6DS3;
            imu->temp_scale = LSM6DS3_TEMP_SCALE;
            return true;
        }
        sleep_ms(10);
    }
    return false;
}

bool lsm6dso_read_raw(struct imu_sensor *imu, int16_t raw[6]) {
    uint8_t buffer[12] = {0};
    if (!read_registers(imu, OUTX_L_G, buffer, 12)) {
        return false;
    }

    raw[3] = (int16_t)(buffer[1] << 8 | buffer[0]);   // gx
    raw[4] = (int16_t)(buffer[3] << 8 | buffer[2]);   // gy
    raw[5] = (int16_t)(buffer[5] << 8 | buffer[4]);   // gz
    raw[0] = (int16_t)(buffer[7] << 8 | buffer[6]);   // ax
    raw[1] = (int16_t)(buffer[9] << 8 | buffer[8]);   // ay
    raw[2] = (int16_t)(buffer[11] << 8 | buffer[10]); // az
    return true;
}

bool lsm6dso_read_temperature(struct imu_sensor *imu, int16_t *value) {
    uint8_t buffer[2];
    if (!read_registers(imu, OUT_TEMP_L, buffer, 2)) {
        return false;
    }
    *value = (int16_t)(buffer[1] << 8 | buffer[0]);
    return true;
}
