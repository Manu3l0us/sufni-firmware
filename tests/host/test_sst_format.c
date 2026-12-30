// The app and tools/sstv4.py depend on this exact layout. Changing it needs a new SST version.
#include "test.h"

#include "../../src/fw/sst.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

static void record_layout_is_unchanged(void) {
    CHECK_INT(sizeof(struct sst_header), 16);
    CHECK_INT(offsetof(struct sst_header, version), 3);
    CHECK_INT(offsetof(struct sst_header, timestamp), 8);
    CHECK_INT(sizeof(struct chunk_header), 3);
    CHECK_INT(offsetof(struct chunk_header, length), 1);
    CHECK_INT(sizeof(struct samplerate_record), 3);
    CHECK_INT(sizeof(struct travel_record), 4);
    CHECK_INT(offsetof(struct travel_record, shock_angle), 2);
    CHECK_INT(sizeof(struct imu_record), 12);
    CHECK_INT(offsetof(struct imu_record, gx), 6);
    CHECK_INT(sizeof(struct imu_meta_record), 9);
    CHECK_INT(sizeof(struct temperature_record), 13);
    CHECK_INT(sizeof(struct gps_record), 46);
    CHECK_INT(offsetof(struct gps_record, latitude), 8);
    CHECK_INT(offsetof(struct gps_record, fix_mode), 36);
}

static void chunk_types_are_unchanged(void) {
    CHECK_INT(CHUNK_TYPE_RATES, 0);
    CHECK_INT(CHUNK_TYPE_TRAVEL, 1);
    CHECK_INT(CHUNK_TYPE_MARKER, 2);
    CHECK_INT(CHUNK_TYPE_IMU, 3);
    CHECK_INT(CHUNK_TYPE_IMU_META, 4);
    CHECK_INT(CHUNK_TYPE_GPS, 5);
    CHECK_INT(CHUNK_TYPE_TEMPERATURE, 6);
}

// Writes a recording with 200 Hz travel and IMU, alternating chunks of 20 records each. Returns its size.
static size_t put_recording(int travel_chunks) {
    static uint8_t file[256 * 1024];
    const struct sst_header header = {"SST", 4, 0, 1234};
    const struct chunk_header rates = {CHUNK_TYPE_RATES, 2 * sizeof(struct samplerate_record)};
    const struct samplerate_record rate[2] = {{CHUNK_TYPE_TRAVEL, 200}, {CHUNK_TYPE_IMU, 200}};
    const struct chunk_header travel = {CHUNK_TYPE_TRAVEL, 20 * sizeof(struct travel_record)};
    const struct chunk_header marker = {CHUNK_TYPE_MARKER, 0};
    const struct chunk_header imu = {CHUNK_TYPE_IMU, 4 * sizeof(struct imu_record)};
    size_t size = 0;

    memset(file, 0, sizeof(file));
    memcpy(file, &header, sizeof(header));
    size += sizeof(header);
    memcpy(file + size, &rates, sizeof(rates));
    size += sizeof(rates);
    memcpy(file + size, rate, sizeof(rate));
    size += sizeof(rate);
    for (int i = 0; i < travel_chunks; i++) {
        memcpy(file + size, &travel, sizeof(travel));
        size += sizeof(travel) + travel.length;
        memcpy(file + size, &imu, sizeof(imu));
        size += sizeof(imu) + imu.length;
        if (i % 50 == 0) {
            memcpy(file + size, &marker, sizeof(marker));
            size += sizeof(marker);
        }
    }
    fake_file_put("00001.SST", file, size);
    return size;
}

static void short_recording_has_exact_duration(void) {
    put_recording(200);
    struct sst_file_info info = sst_get_file_info("00001.SST");
    CHECK_INT(info.duration_ms, 200 * 20 * 5);
    CHECK_INT(info.version, 4);
    CHECK_INT(info.timestamp, 1234);
}

static void long_recording_is_estimated_quickly(void) {
    put_recording(1700);
    fake_file_reads = 0;
    struct sst_file_info info = sst_get_file_info("00001.SST");
    CHECK(abs((int)info.duration_ms - 1700 * 20 * 5) < 1700 * 20 * 5 / 100);
    CHECK(fake_file_reads < 520);
}

static void cut_off_recording_has_a_duration(void) {
    size_t size = put_recording(200);
    fake_file_truncate("00001.SST", size - 100);
    CHECK(sst_get_file_info("00001.SST").duration_ms >= 199 * 20 * 5);
    size = put_recording(1700);
    fake_file_truncate("00001.SST", size / 2);
    CHECK(abs((int)sst_get_file_info("00001.SST").duration_ms - 850 * 20 * 5) < 850);
}

static void damaged_recordings_have_no_duration(void) {
    put_recording(5);
    for (size_t size = 0; size < 25; size++) {
        fake_file_truncate("00001.SST", size);
        CHECK_INT(sst_get_file_info("00001.SST").duration_ms, 0);
        put_recording(5);
    }
    CHECK_INT(sst_get_file_info("00002.SST").duration_ms, 0);
}

void sst_format_tests(void) {
    RUN(record_layout_is_unchanged);
    RUN(chunk_types_are_unchanged);
    RUN(short_recording_has_exact_duration);
    RUN(long_recording_is_estimated_quickly);
    RUN(cut_off_recording_has_a_duration);
    RUN(damaged_recordings_have_no_duration);
}
