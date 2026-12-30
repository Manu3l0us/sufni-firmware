#include "test.h"

#include "../../src/fw/helpers.h"

static void battery_percentage_stays_in_range(void) {
    CHECK_INT(battery_percentage(3.3f), 0);
    CHECK_INT(battery_percentage(3.75f), 50);
    CHECK_INT(battery_percentage(4.3f), 100);
    CHECK_INT(battery_percentage(3.29f), 0); // used to show as a large number
    CHECK_INT(battery_percentage(0), 0);
}

void helpers_tests(void) { RUN(battery_percentage_stays_in_range); }
