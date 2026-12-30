#include "test.h"

#include <unistd.h>

int test_failures;
static int passed, failed, known;

void run_test(const char *name, void (*fn)(void), int known_issue) {
    fakes_reset();
    test_failures = 0;
    alarm(10); // a test that hangs kills the run
    fn();
    alarm(0);

    if (known_issue && test_failures) {
        known++;
        printf("KNOWN #%-3d %s\n", known_issue, name);
    } else if (known_issue) {
        failed++;
        printf("FIXED? #%-2d %s now passes: change KNOWN_ISSUE to RUN\n", known_issue, name);
    } else if (test_failures) {
        failed++;
        printf("FAIL       %s\n", name);
    } else {
        passed++;
        printf("ok         %s\n", name);
    }
}

int main(void) {
    setvbuf(stdout, NULL, _IONBF, 0);
    travel_tests();
    sst_index_tests();
    imu_tests();
    config_tests();
    recording_tests();
    calibration_storage_tests();
    calibration_flow_tests();
    sst_format_tests();
    helpers_tests();
    gps_tests();
    clock_tests();
    printf("\n%d passed, %d failed, %d known issues\n", passed, failed, known);
    return failed ? 1 : 0;
}
