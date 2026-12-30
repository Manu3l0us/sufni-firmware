#include "calibration_storage.h"
#include "../util/log.h"
#include "ff.h"
#include "pico/types.h"

#include <string.h>

#define CALIBRATION_FILENAME      "CALIBRATION"
#define CALIBRATION_TEMP_FILENAME "CALIB.TMP"

#define TRAVEL_SECTION_SIZE 7
#define IMU_SECTION_SIZE    51

// If power was lost after the old file was removed but before the new one was renamed, the complete new file is still
// there under its temporary name.
static void finish_interrupted_save(void) {
    if (f_stat(CALIBRATION_FILENAME, NULL) == FR_NO_FILE && f_stat(CALIBRATION_TEMP_FILENAME, NULL) == FR_OK) {
        f_rename(CALIBRATION_TEMP_FILENAME, CALIBRATION_FILENAME);
    }
}

static bool read_exact(FIL *fil, void *buffer, uint size) {
    uint br = 0;
    return f_read(fil, buffer, size, &br) == FR_OK && br == size;
}

static bool read_sections(FIL *fil, struct calibration_data *data) {
    uint8_t magic;

    // Travel section (mandatory)
    if (!read_exact(fil, &magic, 1) || magic != TRAVEL_MAGIC) {
        LOG("CAL", "Invalid travel section\n");
        return false;
    }
    if (!read_exact(fil, &data->travel.fork_baseline, 2) || !read_exact(fil, &data->travel.fork_inverted, 1) ||
        !read_exact(fil, &data->travel.shock_baseline, 2) || !read_exact(fil, &data->travel.shock_inverted, 1)) {
        LOG("CAL", "Travel section is incomplete\n");
        return false;
    }

    // IMU sections (optional)
    while (!f_eof(fil)) {
        struct imu_cal_data *imu;

        if (!read_exact(fil, &magic, 1)) {
            return false;
        }
        if (magic == IMU_FRAME_MAGIC) {
            imu = &data->imu_frame;
        } else if (magic == IMU_FORK_MAGIC) {
            imu = &data->imu_fork;
        } else if (magic == IMU_REAR_MAGIC) {
            imu = &data->imu_rear;
        } else {
            LOG("CAL", "Unknown magic: 0x%02x\n", magic);
            break;
        }
        if (!read_exact(fil, imu->gyro_bias, 6) || !read_exact(fil, imu->accel_bias, 6) ||
            !read_exact(fil, imu->rotation, 36) || !read_exact(fil, &imu->cal_temperature, 2)) {
            LOG("CAL", "IMU section is incomplete\n");
            return false;
        }
        imu->present = true;
    }

    return true;
}

bool calibration_load(struct calibration_data *data) {
    FIL fil;
    struct calibration_data loaded = {0};
    bool ok = false;

    log_core0_filesystem_enter();
    finish_interrupted_save();
    if (f_open(&fil, CALIBRATION_FILENAME, FA_OPEN_EXISTING | FA_READ) == FR_OK) {
        ok = read_sections(&fil, &loaded);
        f_close(&fil);
    } else {
        LOG("CAL", "No CALIBRATION file found\n");
    }
    log_core0_filesystem_exit();

    if (ok) {
        *data = loaded;
        LOG("CAL", "Travel loaded: fork=0x%04x inv=%d, shock=0x%04x inv=%d\n", data->travel.fork_baseline,
            data->travel.fork_inverted, data->travel.shock_baseline, data->travel.shock_inverted);
    }
    return ok;
}

static uint8_t *append(uint8_t *out, const void *data, size_t size) {
    memcpy(out, data, size);
    return out + size;
}

static uint8_t *append_imu(uint8_t *out, uint8_t magic, const struct imu_cal_data *imu) {
    if (!imu->present) {
        return out;
    }
    *out++ = magic;
    out = append(out, imu->gyro_bias, 6);
    out = append(out, imu->accel_bias, 6);
    out = append(out, imu->rotation, 36);
    return append(out, &imu->cal_temperature, 2);
}

static bool write_temp_file(const uint8_t *contents, uint size) {
    FIL fil;
    uint bw = 0;

    if (f_open(&fil, CALIBRATION_TEMP_FILENAME, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) {
        return false;
    }
    FRESULT write_result = f_write(&fil, contents, size, &bw);
    FRESULT close_result = f_close(&fil);
    return write_result == FR_OK && bw == size && close_result == FR_OK;
}

bool calibration_save(const struct calibration_data *data) {
    uint8_t contents[TRAVEL_SECTION_SIZE + 3 * IMU_SECTION_SIZE];
    uint8_t *end = contents;

    *end++ = TRAVEL_MAGIC;
    end = append(end, &data->travel.fork_baseline, 2);
    end = append(end, &data->travel.fork_inverted, 1);
    end = append(end, &data->travel.shock_baseline, 2);
    end = append(end, &data->travel.shock_inverted, 1);
    end = append_imu(end, IMU_FRAME_MAGIC, &data->imu_frame);
    end = append_imu(end, IMU_FORK_MAGIC, &data->imu_fork);
    end = append_imu(end, IMU_REAR_MAGIC, &data->imu_rear);

    log_core0_filesystem_enter();
    bool ok = write_temp_file(contents, (uint)(end - contents));
    if (ok) {
        // The old calibration is only removed once the new one is safely on the card.
        FRESULT fr = f_unlink(CALIBRATION_FILENAME);
        ok = (fr == FR_OK || fr == FR_NO_FILE) &&
             f_rename(CALIBRATION_TEMP_FILENAME, CALIBRATION_FILENAME) == FR_OK;
    } else {
        f_unlink(CALIBRATION_TEMP_FILENAME);
    }
    log_core0_filesystem_exit();

    LOG("CAL", "Saving calibration: %s\n", ok ? "ok" : "failed");
    return ok;
}
