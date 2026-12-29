#include "test.h"

#include "../../src/fw/sst_index.h"

#include <string.h>

static void put(const char *path) { fake_file_put(path, "ride", 4); }

static void set_index(uint16_t index) { fake_file_put("INDEX", &index, 2); }

static void check_next(uint16_t expected) {
    FIL file;
    uint16_t index = 0;
    CHECK_INT(sst_create_next(&file, &index), FR_OK);
    CHECK_INT(index, expected);
    f_close(&file);
}

static void check_index_file(uint16_t expected) {
    uint16_t stored = 0;
    CHECK_INT(fake_file_size("INDEX"), 2);
    if (fake_file_size("INDEX") == 2) {
        memcpy(&stored, fake_file_data("INDEX"), 2);
    }
    CHECK_INT(stored, expected);
}

static void recordings_are_numbered_in_order(void) {
    check_next(1);
    check_next(2);
    CHECK_INT(fake_file_size("00001.SST"), 0);
    CHECK_INT(fake_file_size("00002.SST"), 0);
    check_index_file(2);
}

static void index_file_is_continued(void) {
    set_index(41); // all recordings were deleted on a computer
    check_next(42);
    check_index_file(42);
}

static void missing_index_file_is_rebuilt(void) {
    put("00003.SST");
    put("uploaded/00007.SST");
    put("trash/00005.SST");
    check_next(8);
    check_index_file(8);
}

static void damaged_index_file_is_ignored(void) {
    put("00003.SST");
    fake_file_put("INDEX", "", 0);
    check_next(4);
    fake_file_put("INDEX", "\1", 1);
    check_next(5);
    set_index(2); // too low
    check_next(6);
    set_index(0xffff);
    check_next(7);
}

static void other_files_are_ignored(void) {
    put("00009.TXT");
    put("0000a.SST");
    put("99999.SST"); // beyond the highest possible number
    check_next(1);
}

static void existing_recordings_are_never_replaced(void) {
    FIL file;
    uint16_t index;
    put("65535.SST");
    CHECK(sst_create_next(&file, &index) != FR_OK);
    CHECK_INT(fake_file_size("65535.SST"), 4);
}

static void full_card_does_not_break_numbering(void) {
    FIL file;
    uint16_t index;
    set_index(5);
    fake_disk_space_left = 0;
    CHECK_INT(sst_create_next(&file, &index), FR_OK); // INDEX is now empty
    CHECK_INT(index, 6);
    f_close(&file);
    fake_disk_space_left = -1;
    check_next(7);
}

void sst_index_tests(void) {
    RUN(recordings_are_numbered_in_order);
    RUN(index_file_is_continued);
    RUN(missing_index_file_is_rebuilt);
    RUN(damaged_index_file_is_ignored);
    RUN(other_files_are_ignored);
    RUN(existing_recordings_are_never_replaced);
    RUN(full_card_does_not_break_numbering);
}
