// Runs the real recording code of both cores: this thread is core 0, a second thread is core 1.
#include "test.h"

#include "../../src/fw/core1_worker.h"
#include "../../src/fw/data_acquisition.h"
#include "../../src/fw/data_storage.h"
#include "../../src/fw/fw_state.h"
#include "../../src/fw/sensor_setup.h"
#include "../../src/fw/storage_queue.h"
#include "../../src/sensor/travel/travel_sensor.h"
#include "pico/multicore.h"

#include <pthread.h>
#include <sched.h>
#include <string.h>

volatile enum state state;
volatile bool marker_pending;
static ssd1306_t disp;

time_t rtc_timestamp(void) { return 1700000000; }
void pico_get_unique_board_id_string(char *id, unsigned int len) { snprintf(id, len, "0123456789ABCDEF"); }

// ----------------------------------------------------------------------------
// The two message queues between the cores

static struct {
    uint32_t words[8];
    int count;
} fifo[2]; // indexed by receiving core
static pthread_mutex_t fifo_lock = PTHREAD_MUTEX_INITIALIZER;
static _Thread_local int core;

bool multicore_fifo_rvalid(void) {
    pthread_mutex_lock(&fifo_lock);
    bool valid = fifo[core].count > 0;
    pthread_mutex_unlock(&fifo_lock);
    return valid;
}

void multicore_fifo_push_blocking(uint32_t data) {
    for (bool done = false; !done; sched_yield()) {
        pthread_mutex_lock(&fifo_lock);
        if (fifo[!core].count < 8) {
            fifo[!core].words[fifo[!core].count++] = data;
            done = true;
        }
        pthread_mutex_unlock(&fifo_lock);
    }
}

uint32_t multicore_fifo_pop_blocking(void) {
    while (!multicore_fifo_rvalid()) { sched_yield(); }
    pthread_mutex_lock(&fifo_lock);
    uint32_t data = fifo[core].words[0];
    fifo[core].count--;
    memmove(fifo[core].words, fifo[core].words + 1, sizeof(uint32_t) * 7);
    pthread_mutex_unlock(&fifo_lock);
    return data;
}

// ----------------------------------------------------------------------------
// Same message sequence as core1_worker.c, which can't be compiled here because it also contains the network code

static void send_event(enum core1_dispatch_event event, int32_t status) {
    multicore_fifo_push_blocking(CORE1_FIFO_WORD(CORE1_FIFO_FAMILY_DISPATCH_EVENT, event));
    multicore_fifo_push_blocking((uint32_t)status);
}

static void *core1_main(void *arg) {
    (void)arg;
    core = 1;
    while (true) {
        multicore_fifo_pop_blocking(); // enter storage mode
        send_event(CORE1_DISPATCH_EVENT_STORAGE_READY, 0);
        int status = storage_session_run();
        send_event(status < 0 ? CORE1_DISPATCH_EVENT_BACKEND_ERROR : CORE1_DISPATCH_EVENT_BACKEND_COMPLETE, status);
    }
    return NULL;
}

bool core1_request_mode(enum core1_mode mode) {
    CHECK_INT(mode, CORE1_MODE_STORAGE);
    CHECK(!multicore_fifo_rvalid()); // nothing may be left over from the previous recording
    multicore_fifo_push_blocking(CORE1_FIFO_WORD(CORE1_FIFO_FAMILY_DISPATCH_CMD, 1));
    return true;
}

bool core1_wait_for_event(enum core1_dispatch_event expected_event, int32_t *event_data) {
    uint32_t word = multicore_fifo_pop_blocking();
    *event_data = (int32_t)multicore_fifo_pop_blocking();
    return core1_fifo_is_family(word, CORE1_FIFO_FAMILY_DISPATCH_EVENT) && CORE1_FIFO_ID(word) == expected_event;
}

// ----------------------------------------------------------------------------
// What the main loop does

static bool read_raw(struct imu_sensor *imu, int16_t raw[6]) {
    (void)imu;
    for (int i = 0; i < 6; i++) { raw[i] = (int16_t)i; }
    return true;
}

static void start(void) {
    if (!storage_card_ready()) {
        state = REC_ERROR; // with CARD ERR on the display
        return;
    }
    recording_reset_buffers();
    fork_sensor.start(&fork_sensor, 1000, false);
    shock_sensor.start(&shock_sensor, 500, false);
    state = RECORD;
    recording_start(&disp);
}

static void run(int samples) {
    for (int i = 0; i < samples && state == RECORD; i++) {
        fake_run_timers();
        recording_service();
    }
}

static void stop(void) {
    state = IDLE;
    recording_stop();
}

static void wait_for_error(void) {
    while (state == RECORD) { // a hang here is ended by the test runner
        recording_service();
        sched_yield();
    }
    CHECK_INT(state, REC_ERROR);
    CHECK_INT(fake_active_timers(), 0);
}

static void setup(void) {
    static bool core1_running = false;
    if (!core1_running) {
        pthread_t thread;
        pthread_create(&thread, NULL, core1_main, NULL);
        core1_running = true;
    }
    fake_as5600[0].angle = 1300;
    fake_adc[1] = 900;
    imu_fork = (struct imu_sensor){.available = true,
                                   .read_raw = read_raw,
                                   .calibration = IMU_CALIBRATION_DEFAULT,
                                   .accel_lsb_per_g = 4096,
                                   .gyro_lsb_per_dps = 28.57f};
    state = IDLE;
    storage_card_ready(); // forget errors from the previous test
}

// Counts samples and checks that the file consists of complete, correct chunks.
static void check_file_start(const char *path, int size, int *travel, int *imu) {
    const uint8_t *data = fake_file_data(path);
    int pos = sizeof(struct sst_header);
    *travel = *imu = 0;
    CHECK(size >= pos && memcmp(data, "SST", 3) == 0);
    while (pos < size) {
        struct chunk_header chunk;
        memcpy(&chunk, data + pos, sizeof(chunk));
        pos += sizeof(chunk);
        if (chunk.type == CHUNK_TYPE_TRAVEL) {
            for (int i = 0; i < chunk.length; i += sizeof(struct travel_record)) {
                struct travel_record record;
                memcpy(&record, data + pos + i, sizeof(record));
                if (record.fork_angle != 300 || record.shock_angle != 400) {
                    CHECK(!"wrong travel sample");
                    return;
                }
                (*travel)++;
            }
        } else if (chunk.type == CHUNK_TYPE_IMU) {
            *imu += chunk.length / (int)sizeof(struct imu_record);
        }
        pos += chunk.length;
    }
    CHECK_INT(pos, size);
}

static void check_file(const char *path, int *travel, int *imu) {
    check_file_start(path, fake_file_size(path), travel, imu);
}

static void check_can_record(const char *path) {
    int travel, imu;
    start();
    CHECK_INT(state, RECORD);
    run(100);
    stop();
    CHECK_INT(state, IDLE);
    check_file(path, &travel, &imu);
    CHECK_INT(travel, 100);
}

// ----------------------------------------------------------------------------

static void all_samples_are_saved(void) {
    int travel, imu;
    setup();
    start();
    for (int i = 0; i < 9000; i += 100) {
        run(100);
        while (storage_queue_has_pending_submit()) { sched_yield(); } // on the device, core 1 has plenty of time
        sleep_ms(500);
    }
    stop();
    CHECK_INT(state, IDLE);
    CHECK_INT(fake_active_timers(), 0);
    check_file("00001.SST", &travel, &imu);
    CHECK_INT(travel, 9000);
    CHECK_INT(imu, 9000);
    check_can_record("00002.SST");
}

static void display_shows_the_recording_time(void) {
    setup();
    start();
    CHECK(fake_display_showed("file 1, 0 s"));
    sleep_ms(500);
    run(1);
    CHECK(!fake_display_showed("file 1, 1 s"));
    sleep_ms(600); // waiting threads also let some simulated time pass
    run(1);
    CHECK(fake_display_showed("file 1, 1 s"));
    stop();
    start();
    CHECK(fake_display_showed("file 2, 0 s"));
    stop();
}

static void removed_card_is_reported_while_recording(void) {
    setup();
    start();
    run(100);
    fake_card_present = false;
    marker_pending = true; // makes core 1 write right away
    run(1);
    wait_for_error();
    CHECK(fake_display_showed("SD ERR"));

    // Without a card, recording doesn't start.
    start();
    CHECK_INT(state, REC_ERROR);

    // Card back in: works again without a restart of the device
    fake_card_present = true;
    check_can_record("00002.SST");
}

static void removed_card_is_reported_when_stopping(void) {
    setup();
    start();
    run(100);
    fake_card_present = false;
    stop();
    CHECK_INT(state, REC_ERROR);
    CHECK(fake_display_showed("SD ERR"));
    fake_card_present = true;
    check_can_record("00002.SST");
}

// Core 1 has already given up, but the main loop hasn't noticed when stop is pressed.
static void stop_right_after_card_error_does_not_freeze(void) {
    setup();
    start();
    run(100);
    fake_card_present = false;
    marker_pending = true;
    fake_run_timers();
    while (!multicore_fifo_rvalid()) { sched_yield(); }
    stop();
    CHECK_INT(state, REC_ERROR);
    CHECK(fake_display_showed("SD ERR"));
    fake_card_present = true;
    check_can_record("00002.SST");
}

static void full_buffers_do_not_block_the_timers(void) {
    int travel, imu;
    setup();
    start();
    fake_card_blocked = true;
    for (int i = 0; i < 10000; i++) { fake_run_timers(); } // would hang if a timer waited for core 1
    CHECK_INT(fake_active_timers(), 0);
    CHECK_INT(state, RECORD);
    fake_card_blocked = false;
    wait_for_error();
    CHECK(fake_display_showed("BUF ERR"));
    check_file("00001.SST", &travel, &imu); // what was written is still readable
    check_can_record("00002.SST");
}

static void stop_with_full_buffers_does_not_freeze(void) {
    setup();
    start();
    fake_card_blocked = true;
    for (int i = 0; i < 10000; i++) { fake_run_timers(); }
    fake_card_blocked = false;
    stop();
    CHECK_INT(state, REC_ERROR);
    CHECK(fake_display_showed("BUF ERR"));
    check_can_record("00002.SST");
}

static void stopping_twice_does_not_freeze(void) {
    setup();
    start();
    run(100);
    fake_card_present = false;
    stop();
    CHECK_INT(state, REC_ERROR);
    recording_service();
    recording_stop();
    fake_card_present = true;
    check_can_record("00002.SST");
}

static void power_failure_loses_at_most_5_seconds(void) {
    int travel, imu;
    int most_lost = 0;
    setup();
    start();
    for (int i = 1; i <= 60 * 200; i++) { // one minute at 200 Hz
        run(1);
        sleep_ms(5);
        while (storage_queue_has_pending_submit()) { sched_yield(); }
        for (int loops = fake_idle_loops; fake_idle_loops - loops < 2;) { sched_yield(); } // core 1 may sync now
        if (i % 50 == 0) {
            check_file_start("00001.SST", fake_file_synced_size("00001.SST"), &travel, &imu);
            int saved = travel < imu ? travel : imu;
            most_lost = i - saved > most_lost ? i - saved : most_lost;
        }
    }
    stop();
    CHECK_INT(state, IDLE);
    if (most_lost > 5 * 200) {
        CHECK_INT(most_lost, 5 * 200);
    }
}

static void card_removed_while_idle_is_noticed(void) {
    setup();
    check_can_record("00001.SST");
    fake_card_present = false;
    CHECK(!storage_card_ready());
    fake_card_present = true;
    CHECK(storage_card_ready());
    check_can_record("00002.SST");
}

static void card_swapped_while_idle_is_restarted(void) {
    setup();
    check_can_record("00001.SST");
    fake_card_present = false;
    f_stat("INDEX", NULL); // the simulated card notices the removal when it is used
    fake_card_present = true;
    check_can_record("00002.SST");
}

static void unusable_card_is_reported_at_start(void) {
    setup();
    fake_disk_space_left = 0;
    start();
    CHECK_INT(state, REC_ERROR);
    CHECK(fake_display_showed("FILE ERR"));
    fake_disk_space_left = -1;
    check_can_record("00001.SST");
}

static void full_card_is_reported(void) {
    int travel, imu;
    setup();
    start();
    fake_disk_space_left = 1000;
    run(3000);
    if (state == RECORD) {
        wait_for_error();
    }
    CHECK_INT(state, REC_ERROR);
    CHECK(fake_display_showed("SD ERR"));
    check_file("00001.SST", &travel, &imu);
    fake_disk_space_left = -1;
    check_can_record("00002.SST");
}

void recording_tests(void) {
    RUN(all_samples_are_saved);
    RUN(display_shows_the_recording_time);
    RUN(removed_card_is_reported_while_recording);
    RUN(removed_card_is_reported_when_stopping);
    RUN(stop_right_after_card_error_does_not_freeze);
    RUN(full_buffers_do_not_block_the_timers);
    RUN(stop_with_full_buffers_does_not_freeze);
    RUN(stopping_twice_does_not_freeze);
    RUN(power_failure_loses_at_most_5_seconds);
    RUN(card_removed_while_idle_is_noticed);
    RUN(card_swapped_while_idle_is_restarted);
    RUN(unusable_card_is_reported_at_start);
    RUN(full_card_is_reported);
}
