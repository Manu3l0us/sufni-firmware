#pragma once
#include "fakes.h"

#include <stdio.h>

// Set by a failed check; read by the runner after each test.
extern int test_failures;

#define CHECK(cond)                                                                                                    \
    do {                                                                                                               \
        if (!(cond)) {                                                                                                 \
            test_failures++;                                                                                           \
            printf("    %s:%d: check failed: %s\n", __FILE__, __LINE__, #cond);                                        \
        }                                                                                                              \
    } while (0)

#define CHECK_INT(actual, expected)                                                                                    \
    do {                                                                                                               \
        long long a_ = (actual), e_ = (expected);                                                                      \
        if (a_ != e_) {                                                                                                \
            test_failures++;                                                                                           \
            printf("    %s:%d: %s is %lld, expected %lld\n", __FILE__, __LINE__, #actual, a_, e_);                     \
        }                                                                                                              \
    } while (0)

#define CHECK_NEAR(actual, expected, tolerance)                                                                        \
    do {                                                                                                               \
        double a_ = (actual), e_ = (expected);                                                                         \
        if (!(a_ >= e_ - (tolerance) && a_ <= e_ + (tolerance))) {                                                     \
            test_failures++;                                                                                           \
            printf("    %s:%d: %s is %g, expected %g\n", __FILE__, __LINE__, #actual, a_, e_);                         \
        }                                                                                                              \
    } while (0)

// RUN: must pass.
// KNOWN_ISSUE: describes the correct behaviour for a bug that is still open. It must fail; once the bug is fixed
// the run stops with an error until the line is changed to RUN, so the test then protects the fix.
#define RUN(fn)                run_test(#fn, fn, 0)
#define KNOWN_ISSUE(issue, fn) run_test(#fn, fn, issue)
void run_test(const char *name, void (*fn)(void), int known_issue);

void travel_tests(void);
void sst_index_tests(void);
void imu_tests(void);
void config_tests(void);
void recording_tests(void);
void calibration_storage_tests(void);
void calibration_flow_tests(void);
void sst_format_tests(void);
void helpers_tests(void);
void gps_tests(void);
void clock_tests(void);
