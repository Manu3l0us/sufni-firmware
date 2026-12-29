// The app and tools/sstv4.py depend on this exact layout. Changing it needs a new SST version.
#include "test.h"

#include "../../src/fw/sst.h"

#include <stddef.h>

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

void sst_format_tests(void) {
    RUN(record_layout_is_unchanged);
    RUN(chunk_types_are_unchanged);
}
