#include "test.h"

#include "../../src/rtc/clock_save.h"

#include <string.h>

// A DS3231 that can fail its next transfers
static struct {
    uint8_t regs[16];
    uint8_t pointer;
    int writes;
    int failing_writes; // reported as failed
    int lost_writes;    // reported as fine, but the time doesn't change
    int failing_reads;
    bool request_during_write;
} chip;

static struct ds3231 rtc;
static time_t now;
static int now_step; // seconds that pass whenever the time is read

static time_t get_now(void) {
    time_t t = now;
    now += now_step;
    return t;
}

static int chip_write(PIO pio, uint sm, uint8_t addr, const uint8_t *data, uint len) {
    CHECK_INT(addr, 0x68);
    if (len == 1) {
        chip.pointer = data[0];
        return chip.failing_writes > 0 ? -1 : 0;
    }
    if (data[0] == 0x0f) {
        CHECK_INT(len, 2);
        chip.regs[0x0f] = data[1];
        return 0;
    }
    CHECK_INT(len, 8);
    chip.writes++;
    if (chip.request_during_write) {
        chip.request_during_write = false;
        now += 3600;
        clock_save_request();
    }
    if (chip.failing_writes > 0) {
        chip.failing_writes--;
        return -1;
    }
    if (chip.lost_writes > 0) {
        chip.lost_writes--;
        return 0;
    }
    memcpy(chip.regs, data + 1, 7);
    return 0;
}

static int chip_read(PIO pio, uint sm, uint8_t addr, uint8_t *data, uint len) {
    if (chip.failing_reads > 0) {
        chip.failing_reads--;
        return -1;
    }
    memcpy(data, chip.regs + chip.pointer, len);
    return 0;
}

static void setup(void) {
    memset(&chip, 0, sizeof(chip));
    now = 1798761599; // 2026-12-31 23:59:59 UTC
    now_step = 0;
    ds3231_init(&rtc, NULL, 0, chip_write, chip_read);
}

static bool chip_shows(const char *expected) {
    char text[32];
    struct tm tm;
    ds3231_get_datetime(&rtc, &tm);
    strftime(text, sizeof(text), "%Y-%m-%d %H:%M:%S", &tm);
    if (strcmp(text, expected) != 0) {
        printf("    clock shows %s\n", text);
        return false;
    }
    return true;
}

static void clock_is_saved_once_per_request(void) {
    setup();
    clock_save_service(&rtc, get_now);
    CHECK_INT(chip.writes, 0);
    clock_save_request();
    CHECK_INT(chip.writes, 0); // the caller never uses the bus
    clock_save_service(&rtc, get_now);
    clock_save_service(&rtc, get_now);
    CHECK_INT(chip.writes, 1);
    CHECK(chip_shows("2026-12-31 23:59:59"));
}

static void failed_clock_write_is_repeated(void) {
    setup();
    now_step = 1;
    chip.failing_writes = 1;
    chip.lost_writes = 1;
    clock_save_request();
    clock_save_service(&rtc, get_now);
    CHECK_INT(chip.writes, 3);
    CHECK(chip_shows("2027-01-01 00:00:01")); // the time of the last attempt
}

static void missing_clock_is_given_up(void) {
    setup();
    chip.failing_writes = chip.failing_reads = 1000;
    clock_save_request();
    clock_save_service(&rtc, get_now);
    clock_save_service(&rtc, get_now);
    CHECK_INT(chip.writes, 3);
}

static void time_set_during_a_write_is_not_lost(void) {
    setup();
    chip.request_during_write = true;
    clock_save_request();
    clock_save_service(&rtc, get_now);
    clock_save_service(&rtc, get_now);
    CHECK(chip_shows("2027-01-01 00:59:59"));
}

static void stopped_clock_is_reported_until_it_is_set(void) {
    setup();
    CHECK(!ds3231_has_stopped(&rtc));
    chip.regs[0x0f] = 0x88; // stopped, 32 kHz output on
    CHECK(ds3231_has_stopped(&rtc));

    chip.lost_writes = 3; // the time couldn't be set
    clock_save_request();
    clock_save_service(&rtc, get_now);
    CHECK(ds3231_has_stopped(&rtc));

    clock_save_request();
    clock_save_service(&rtc, get_now);
    CHECK(!ds3231_has_stopped(&rtc));
    CHECK_INT(chip.regs[0x0f], 0x08); // the other settings stay

    chip.regs[0x0f] = 0x80;
    chip.failing_reads = 1;
    CHECK(!ds3231_has_stopped(&rtc)); // a missing clock is not a stopped one
}

void clock_tests(void) {
    RUN(clock_is_saved_once_per_request);
    RUN(failed_clock_write_is_repeated);
    RUN(missing_clock_is_given_up);
    RUN(time_set_during_a_write_is_not_lost);
    RUN(stopped_clock_is_reported_until_it_is_set);
}
