#include "test.h"

#include "../../src/sensor/gps/lc76g.h"

#include "hardware/irq.h"
#include "hardware/uart.h"
#include "pico/time.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Behaves like a real LC76G: only some fix rates are allowed, it refuses to save right after being switched off, and
// it misses commands right after saving.
static struct {
    bool connected;
    int ignored_commands;        // doesn't answer these, for example while it starts
    int refuse_saves;            // answers "not executed"
    int missed_after_save;       // commands lost after saving
    bool rejects_pqtm;
    int interval_ms;
    int commands;
    char answers[4096];
    size_t written;
    size_t read;
    void (*irq)(void);
} module;

struct gps_sensor gps = {
    .type = GPS_TYPE_LC76G,
    .protocol = GPS_PROTOCOL_UART,
    .comm.uart = {.instance = uart0, .tx_gpio = 0, .rx_gpio = 1, .baudrate = 115200},
    .init = lc76g_init,
    .configure = lc76g_configure,
    .process = lc76g_process,
    .send_command = lc76g_send_command,
    .power_on = lc76g_power_on,
    .power_off = lc76g_power_off,
};

uint uart_init(uart_inst_t *uart, uint baudrate) { return baudrate; }
void uart_set_fifo_enabled(uart_inst_t *uart, bool enabled) {}
void uart_set_irq_enables(uart_inst_t *uart, bool rx, bool tx) {}
void irq_set_exclusive_handler(uint num, void (*handler)(void)) { module.irq = handler; }
void irq_set_enabled(uint num, bool enabled) {}
bool uart_is_readable(uart_inst_t *uart) { return module.read < module.written; }
char uart_getc(uart_inst_t *uart) { return module.answers[module.read++]; }

static void answer(const char *text) {
    uint8_t checksum = 0;
    for (const char *c = text; *c; c++) { checksum ^= (uint8_t)*c; }
    if (module.read == module.written) {
        module.read = module.written = 0;
    }
    module.written += (size_t)snprintf(module.answers + module.written, sizeof(module.answers) - module.written,
                                       "$%s*%02X\r\n", text, checksum);
    module.irq();
}

static void acknowledge(int command, int result) {
    char text[32];
    snprintf(text, sizeof(text), "PAIR001,%03d,%d", command, result);
    answer(text);
}

static bool interval_is_supported(int ms) {
    return ms == 1000 || ms == 500 || ms == 250 || ms == 200 || ms == 125 || ms == 100;
}

void uart_write_blocking(uart_inst_t *uart, const uint8_t *src, size_t len) {
    char command[128];
    CHECK(len > 6 && len < sizeof(command));
    memcpy(command, src + 1, len - 6); // without "$" and "*XX\r\n"
    command[len - 6] = 0;
    module.commands++;

    if (!module.connected) {
        return;
    }
    if (module.ignored_commands > 0) {
        module.ignored_commands--;
        return;
    }
    if (strncmp(command, "PAIR", 4) == 0) {
        int id = atoi(command + 4);
        int result = 0;
        if (id == 50) {
            int ms = atoi(command + 8);
            result = interval_is_supported(ms) ? 0 : 4;
            if (result == 0) {
                module.interval_ms = ms;
            }
        } else if (id == 513) {
            if (module.refuse_saves > 0) {
                module.refuse_saves--;
                result = 2;
            } else {
                module.ignored_commands = module.missed_after_save;
            }
        }
        if (result == 0) {
            acknowledge(id, 1); // still working on it
        }
        acknowledge(id, result);
    } else if (strncmp(command, "PQTMCFGMSGRATE", 14) == 0) {
        answer(module.rejects_pqtm ? "PQTMCFGMSGRATE,ERROR,1" : "PQTMCFGMSGRATE,OK");
    } else if (strcmp(command, "PQTMSAVEPAR") == 0) {
        answer("PQTMSAVEPAR,OK");
    }
}

static void setup(void) {
    memset(&module, 0, sizeof(module));
    module.connected = true;
    gps.available = false;
}

static bool start(uint16_t interval_ms) {
    return gps_sensor_init(&gps) && gps_sensor_configure(&gps, interval_ms, true, true, true, true, false);
}

static void gps_that_answers_is_available(void) {
    setup();
    CHECK(start(1000));
    CHECK(gps.available);
    CHECK_INT(module.interval_ms, 1000);
}

static void missing_gps_is_not_available(void) {
    setup();
    module.connected = false;
    CHECK(!start(1000));
    CHECK(!gps.available);
    int commands = module.commands;
    CHECK(!gps_sensor_configure(&gps, 1000, true, true, true, true, false));
    CHECK_INT(module.commands, commands);
}

static void gps_that_starts_slowly_is_found(void) {
    setup();
    module.ignored_commands = 5;
    CHECK(start(1000));
}

static void every_configurable_gps_rate_works(void) {
    static const int expected[] = {0, 1000, 500, 250, 250, 200, 125, 125, 125, 100, 100};
    for (int hz = 1; hz <= 10; hz++) {
        setup();
        CHECK(start(1000 / hz));
        CHECK_INT(module.interval_ms, expected[hz]);
    }
    setup();
    CHECK(start(50));
    CHECK_INT(module.interval_ms, 100);
}

static void busy_gps_is_asked_again(void) {
    setup();
    module.refuse_saves = 2;
    module.missed_after_save = 1;
    CHECK(start(250));
    CHECK(gps.available);
}

static void gps_with_failed_setup_is_not_available(void) {
    setup();
    module.rejects_pqtm = true;
    CHECK(!start(250));
    CHECK(!gps.available);
    setup();
    module.refuse_saves = 1000;
    CHECK(!start(250));
    CHECK(!gps.available);
}

void gps_tests(void) {
    RUN(gps_that_answers_is_available);
    RUN(missing_gps_is_not_available);
    RUN(gps_that_starts_slowly_is_found);
    RUN(every_configurable_gps_rate_works);
    RUN(busy_gps_is_asked_again);
    RUN(gps_with_failed_setup_is_not_available);
}
