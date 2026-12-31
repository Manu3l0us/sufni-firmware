#include <stdint.h>
#include <stdio.h>
#include <time.h>

#ifndef USB_UART_DEBUG
#include "bsp/board.h"
#endif

#include "ff.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pll.h"
#include "hardware/rosc.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/cyw43_arch.h"
#include "pico/multicore.h"
#include "pico/platform.h"
#include "pico/runtime_init.h"
#include "pico/time.h"
#include "pico/types.h"

// For scb_hw so we can enable deep sleep
#include "hardware/structs/scb.h"

#include "../net/tcpserver.h"
#include "../net/wifi.h"
#include "../ntp//ntp.h"
#include "../rtc/clock_save.h"
#include "../rtc/ds3231.h"
#include "../sensor/travel/travel_sensor.h"
#include "../ui/pushbutton.h"
#include "../util/config.h"
#include "../util/list.h"
#include "../util/log.h"
#include "calibration_flow.h"
#include "core1_worker.h"
#include "data_acquisition.h"
#include "data_storage.h"
#include "display.h"
#include "fw_init.h"
#include "fw_state.h"
#include "helpers.h"
#include "live_core0_session.h"
#include "sensor_setup.h"
#include "sst.h"
#include "state_views.h"

#include "../net/management_protocol.h"

#include "hardware_config.h"

volatile enum state state;
volatile bool marker_pending = false;
#if HAS_GPS
// Left press in GPS_WAIT is phase-dependent: before fix it skips GPS, after fix it confirms recording with GPS.
volatile bool skip_gps_recording = false;
static volatile bool gps_fix_ready = false;
static volatile bool confirm_gps_recording = false;
volatile uint8_t gps_last_satellites = 0;
volatile float gps_last_epe = 0.0f;
#endif

static struct fw_power_state power_state;

static ssd1306_t disp;
static volatile bool tcp_session_stop_requested = false;

struct ds3231 rtc;

static struct calibration_ctx cal_ctx;

// ----------------------------------------------------------------------------
// State handlers

// Enter a new recording session by resetting per-session state, reapplying calibration, and branching into GPS_WAIT or
// RECORD.
static void on_rec_start() {
    LOG("REC", "Starting recording session\n");
#if HAS_GPS
    skip_gps_recording = false;
    gps_fix_ready = false;
    confirm_gps_recording = false;
    gps_last_satellites = 0;
    gps_last_epe = 0.0f;
#endif
    recording_reset_buffers();

    // The card may have been taken out, put back or swapped since it was last used.
    if (!storage_card_ready()) {
        display_error(&disp, "CARD ERR", "press a button");
        state = REC_ERROR;
        return;
    }

    display_message(&disp, "Sensors...");
    if (!calibration_apply_to_sensors(&cal_ctx)) {
        LOG("REC", "No sensors available\n");
        display_message(&disp, "No sensors");
        sleep_ms(1000);
        state = IDLE;
        return;
    }

#if HAS_GPS
    if (gps.available) {
        LOG("REC", "GPS available, entering GPS wait state\n");
        if (!gps_sensor_power_on(&gps)) {
            LOG("REC", "GPS power on failed\n");
        }
        state = GPS_WAIT;
        recording_start_gps_timer(&disp);
        return;
    }
#endif

    state = RECORD;
    recording_start(&disp);
}

#if HAS_GPS
static void on_gps_wait() {
    static absolute_time_t display_timeout = {0};

    // User pressed left while waiting for fix - skip GPS and record without it
    if (skip_gps_recording) {
        LOG("REC", "GPS skipped, starting recording without GPS\n");
        recording_stop_gps_timer();
        gps_sensor_power_off(&gps);
        LOG("REC", "GPS powered off\n");
        state = RECORD;
        recording_start(&disp);
        return;
    }

    // Check if fix just became ready
    if (gps_sensor_fix_ready(&gps) && !gps_fix_ready) {
        LOG("REC", "GPS fix ready, waiting for user confirmation\n");
        gps_fix_ready = true;
    }

    // User confirmed GPS fix - start recording with GPS
    if (gps_fix_ready && confirm_gps_recording) {
        LOG("REC", "GPS confirmed, starting recording with GPS\n");
        recording_stop_gps_timer();
        state = RECORD;
        recording_start(&disp);
        return;
    }

    // Update display
    if (absolute_time_diff_us(get_absolute_time(), display_timeout) < 0) {
        display_timeout = make_timeout_time_ms(200);
        display_gps_wait_view(&disp, gps_fix_ready, gps_last_satellites, gps_last_epe);
    }
}
#endif

static void show_read_errors(bool available, uint32_t errors, const char *message) {
    // Don't cover up an error message from saving the recording.
    if (state == IDLE && available && errors > 0) {
        char count[22];
        snprintf(count, sizeof(count), "%lu bad samples", (unsigned long)errors);
        display_message_with_subtitle(&disp, message, count);
        sleep_ms(3000);
    }
}

static void on_rec_stop() {
    LOG("REC", "Stopping recording\n");
    state = IDLE;
    display_message(&disp, "Saving...");
    recording_stop();

    show_read_errors(fork_sensor.available, fork_sensor.read_errors, "Fork error");
    show_read_errors(shock_sensor.available, shock_sensor.read_errors, "Shock error");
#if HAS_IMU
    show_read_errors(imu_frame.available, imu_frame.read_errors, "Frame IMU");
    show_read_errors(imu_fork.available, imu_fork.read_errors, "Fork IMU");
    show_read_errors(imu_rear.available, imu_rear.read_errors, "Rear IMU");
#endif
}

static bool button_was_used(void) { return state != IDLE; }

static void on_idle() {
    // No MSC if there is no USB cable connected, so checking
    // tud is not necessary.
    bool battery = on_battery();
    if (!battery && msc_present(button_was_used)) {
        soft_reset();
    }
    if (button_was_used()) {
        return;
    }

    static absolute_time_t timeout = {0};
    if (absolute_time_diff_us(get_absolute_time(), timeout) < 0) {
        timeout = make_timeout_time_ms(500);

        uint8_t voltage_percentage = battery_percentage(read_voltage());
        static struct tm tz_tm;
        time_t t = rtc_timestamp();
        localtime_r(&t, &tz_tm);

        struct idle_view_model view_model = {
            .battery_power = battery,
            .voltage_percentage = voltage_percentage,
            .time_known = tz_tm.tm_year >= 2020 - 1900, // the clock starts in 2000 until it has been set
            .hour = (uint8_t)tz_tm.tm_hour,
            .minute = (uint8_t)tz_tm.tm_min,
        };
        fork_sensor.check_availability(&fork_sensor);
        shock_sensor.check_availability(&shock_sensor);
        recording_get_sensor_view(&view_model.sensors);
#if HAS_IMU
        // Only IMUs found at startup are recorded, and they may have been unplugged since then.
        view_model.sensors.imus_available = (imu_frame.available && imu_sensor_available(&imu_frame)) +
                                            (imu_fork.available && imu_sensor_available(&imu_fork)) +
                                            (imu_rear.available && imu_sensor_available(&imu_rear));
#endif

        display_idle_view(&disp, &view_model);
    }
}

static bool any_button_pressed(void) { return !gpio_get(BUTTON_LEFT) || !gpio_get(BUTTON_RIGHT); }

// Leaves only the crystal running, which also keeps the time. sleep_run_from_xosc() can't be used, because it also
// sets up the default UART, which may belong to the GPS.
static void run_from_crystal(void) {
    clock_configure(clk_ref, CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC, 0, XOSC_HZ, XOSC_HZ);
    clock_configure(clk_sys, CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLK_REF, 0, XOSC_HZ, XOSC_HZ);
    clock_configure(clk_peri, 0, CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLK_SYS, XOSC_HZ, XOSC_HZ);
    clock_stop(clk_adc);
    clock_stop(clk_usb);
#if PICO_RP2040
    clock_configure(clk_rtc, 0, CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_XOSC_CLKSRC, XOSC_HZ, 46875);
#else
    clock_stop(clk_hstx);
#endif
    pll_deinit(pll_sys);
    pll_deinit(pll_usb);
    rosc_disable();
}

static void on_sleep() {
    LOG("POWER", "Entering sleep mode\n");
    log_close();
    display_message(&disp, "Sleep...");
    sleep_ms(500);
    ssd1306_poweroff(&disp);

    disable_button(BUTTON_LEFT, true);
    disable_button(BUTTON_RIGHT, true);
    wifi_chip_stop();
    core1_pause();
    run_from_crystal();

    // While both cores sleep, only the time and the detection of button presses keep running.
#if PICO_RP2040
    clocks_hw->sleep_en0 = CLOCKS_SLEEP_EN0_CLK_RTC_RTC_BITS | CLOCKS_SLEEP_EN0_CLK_SYS_IO_BITS;
#else
    clocks_hw->sleep_en0 = CLOCKS_SLEEP_EN0_CLK_REF_POWMAN_BITS | CLOCKS_SLEEP_EN0_CLK_SYS_IO_BITS;
#endif
    clocks_hw->sleep_en1 = 0x0;
    scb_hw->scr = power_state.scb_orig | ARM_CPU_PREFIXED(SCR_SLEEPDEEP_BITS);

    bool pressed = false;
    while (!pressed) {
        // A press between the check and __wfi() still ends __wfi(), although interrupts are off.
        uint32_t interrupts = save_and_disable_interrupts();
        pressed = any_button_pressed();
        if (!pressed) {
            __wfi();
        }
        restore_interrupts(interrupts);
    }
    state = WAKING;
}

static void on_waking() {
    scb_hw->scr = power_state.scb_orig;
    clocks_hw->sleep_en0 = power_state.clock0_orig;
    clocks_hw->sleep_en1 = power_state.clock1_orig;
    rosc_write(&rosc_hw->ctrl, ROSC_CTRL_ENABLE_BITS);
    runtime_init_clocks();
    core1_resume();
    LOG("POWER", "Waking from sleep\n");

    ssd1306_poweron(&disp);
    init_wifi_chip();

    // Releasing the button that woke the device must not start a recording or the next sleep.
    while (any_button_pressed()) { tight_loop_contents(); }
    sleep_ms(20); // contact bounce
    enable_button(BUTTON_LEFT);
    enable_button(BUTTON_RIGHT);
    state = IDLE;
}

static void on_msc() {
    if (!msc_present(NULL)) {
        soft_reset();
    }
    tud_task();
}

// GPS_WAIT is unreachable when GPS support is compiled out, but its enum slot still exists in the handler table.
static void on_disabled_gps() { tight_loop_contents(); }

// Samples are taken by timers after recording_start, so the main loop only watches for errors.
static void on_rec() {
    recording_service();
    tight_loop_contents();
}

static void on_rec_error() { tight_loop_contents(); }

static const char *tcp_session_status_subtitle(enum network_client_status client_status) {
    switch (client_status) {
        case NETWORK_CLIENT_CONNECTED:
            return "connected"; // to the network, or a device joined ours. The app comes after that.
        case NETWORK_CLIENT_LIVE:
            return "live preview";
        case NETWORK_CLIENT_MANAGEMENT:
            return "app connected";
        default:
            return "not connected";
    }
}

// The app may have uploaded a new CONFIG. The other settings are read when they are needed, except for the GPS rate, which
// is only set at startup.
static void apply_new_settings(const struct config *old) {
    while (core1_get_mode() != CORE1_MODE_IDLE) { sleep_ms(1); } // core 1 may still be switching Wi-Fi off

    if (strcmp(config.timezone, old->timezone) != 0) {
        apply_timezone();
    }
    if (config.country != old->country) {
        wifi_chip_stop(); // the country can only be set when the chip starts
        init_wifi_chip();
    }
}

static void run_tcp_session(void) {
    struct core1_network_session_config session_request = {
        .run_ntp = true,
        .enable_mdns = true,
    };
    struct core1_network_session_status session_status = {0};
    uint32_t request_generation = 0;
    bool session_running = false;
    bool startup_failed = false;
    enum network_client_status displayed_client_status = NETWORK_CLIENT_NONE;

    tcp_session_stop_requested = false;
    session_request.config_snapshot = config;
    if (!wifi_chip_works()) {
        display_message_with_subtitle(&disp, "No Wi-Fi", "Wi-Fi chip broken?");
        sleep_ms(3000);
        state = IDLE;
        return;
    }
    display_message(&disp, "Connecting");
    if (!core1_request_network_session_start(&session_request, &request_generation)) {
        display_message(&disp, "Wi-Fi busy");
        sleep_ms(1000);
        state = IDLE;
        return;
    }

    while (state == SERVE_TCP) {
        live_stream_core0_service();
        clock_save_service(&rtc, rtc_timestamp);

        if (core1_read_network_session_status(&session_status) &&
            session_status.request_generation == request_generation) {
            if (!session_running && session_status.phase == NETWORK_SESSION_PHASE_RUNNING) {
                displayed_client_status = session_status.client_status;
                display_wifi_view(&disp, tcp_session_status_subtitle(displayed_client_status));
                session_running = true;
            }

            if (session_running && session_status.phase == NETWORK_SESSION_PHASE_RUNNING) {
                if (session_status.client_status != displayed_client_status) {
                    displayed_client_status = session_status.client_status;
                    display_wifi_view(&disp, tcp_session_status_subtitle(displayed_client_status));
                }
            }

            if (session_status.phase == NETWORK_SESSION_PHASE_COMPLETED ||
                session_status.phase == NETWORK_SESSION_PHASE_CANCELLED ||
                session_status.phase == NETWORK_SESSION_PHASE_ERROR) {
                startup_failed = !session_running && session_status.phase == NETWORK_SESSION_PHASE_ERROR;
                break;
            }
        }

        if (tcp_session_stop_requested) {
            live_stream_core0_stop();
            if (session_status.request_generation == request_generation && session_status.session_id != 0 &&
                core1_request_network_session_stop(session_status.session_id, NULL)) {
                tcp_session_stop_requested = false;
            }
        }

        tight_loop_contents();
        sleep_ms(1);
    }

    if (startup_failed) {
        display_message(&disp, session_status.error_code == NETWORK_SESSION_ERR_WIFI_START ? "No Wi-Fi" : "Wi-Fi error");
        sleep_ms(1000);
    }

    live_stream_core0_stop();
    apply_new_settings(&session_request.config_snapshot);
    state = IDLE;
}

static void on_serve_tcp() { run_tcp_session(); }

static void (*state_handlers[STATES_COUNT])() = {
    on_idle,      /* IDLE */
    on_sleep,     /* SLEEP */
    on_waking,    /* WAKING */
    on_rec_start, /* REC_START */
#if HAS_GPS
    on_gps_wait, /* GPS_WAIT */
#else
    on_disabled_gps, /* GPS_WAIT */
#endif
    on_rec,       /* RECORD */
    on_rec_stop,  /* REC_STOP */
    on_serve_tcp, /* SERVE_TCP */
    on_msc,       /* MSC */
    on_rec_error, /* REC_ERROR */
};

// ----------------------------------------------------------------------------
// Button handlers

static void on_left_press(void *user_data) {
    switch (state) {
        case IDLE:
            state = REC_START;
            break;
        case RECORD:
            state = REC_STOP;
            break;
        case REC_ERROR:
            state = IDLE;
            break;
#if HAS_GPS
        case GPS_WAIT:
            if (gps_fix_ready) {
                confirm_gps_recording = true;
            } else {
                skip_gps_recording = true;
            }
            break;
#endif
        default:
            break;
    }
}

static void on_right_press(void *user_data) {
    switch (state) {
        case IDLE:
            state = SLEEP;
            break;
        case RECORD:
            marker_pending = true;
            LOG("REC", "Marker set\n");
            break;
        case SERVE_TCP:
            tcp_session_stop_requested = true;
            break;
        case REC_ERROR:
            state = IDLE;
            break;
        default:
            break;
    }
}

static void on_right_longpress(void *user_data) {
    switch (state) {
        case IDLE:
            state = SERVE_TCP;
            break;
        default:
            break;
    }
}

// ----------------------------------------------------------------------------
// Entry point

int main() {
    const struct fw_button_handlers button_handlers = {
        .on_left_press = on_left_press,
        .on_right_press = on_right_press,
        .on_right_longpress = on_right_longpress,
    };

    state = fw_init(&disp, &rtc, &cal_ctx, &power_state, &button_handlers);

    while (true) {
        clock_save_service(&rtc, rtc_timestamp);
        state_handlers[state]();
    }

    return 0;
}
