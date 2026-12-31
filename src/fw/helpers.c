#include "helpers.h"

#include "hardware/adc.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/cyw43_arch.h"
#include "pico/time.h"
#ifndef USB_UART_DEBUG
#include "device/dcd.h"
#include "tusb.h"
#endif

void soft_reset(void) {
    watchdog_enable(1, 1);
    while (1);
}

#define WL_GPIO_USB_POWER 2

static bool wifi_chip_running;

bool wifi_chip_start(uint32_t country) {
    bool usb_power;

    if (cyw43_arch_init_with_country(country) != 0) {
        return false; // already cleaned up
    }
    // The chip is only contacted when it is used for the first time.
    if (cyw43_gpio_get(&cyw43_state, WL_GPIO_USB_POWER, &usb_power) != 0) {
        cyw43_arch_deinit();
        return false;
    }
    wifi_chip_running = true;
    return true;
}

void wifi_chip_stop(void) {
    if (wifi_chip_running) {
        wifi_chip_running = false;
        cyw43_arch_deinit(); // also switches the chip off
    }
}

bool wifi_chip_works(void) { return wifi_chip_running; }

bool on_battery(void) {
    if (!wifi_chip_running) {
        return true;
    }
    cyw43_thread_enter();
    bool ret = !cyw43_arch_gpio_get(WL_GPIO_USB_POWER);
    cyw43_thread_exit();
    return ret;
}

float read_voltage(void) {
    // The chip uses the same pin for its data transfers.
    if (wifi_chip_running) {
        cyw43_thread_enter();
    }
    sleep_ms(1);
    adc_gpio_init(29);
    uint32_t vsys = 0;
    // While recording, interrupts read the linear travel sensors with the same ADC.
    uint32_t interrupts = save_and_disable_interrupts();
    adc_select_input(3);
    for (int i = 0; i < 3; i++) { vsys += adc_read(); }
    restore_interrupts(interrupts);
    if (wifi_chip_running) {
        cyw43_thread_exit();
    }
    const float conversion_factor = 3.3f / (1 << 12);
    return vsys * conversion_factor;
}

#ifndef USB_UART_DEBUG
#define USB_DETECT_US    1000000 // until a computer sends its first request
#define USB_ENUMERATE_US 5000000 // until the computer has set up the drive

void usb_disconnect(void) {
    tud_disconnect();
    // Without this, TinyUSB would still believe in the old connection the next time.
    dcd_event_bus_signal(BOARD_DEVICE_RHPORT_NUM, DCD_EVENT_UNPLUGGED, false);
    tud_task();
}
#endif

bool msc_present(bool (*give_up)(void)) {
#ifdef USB_UART_DEBUG
    return false;
#else
    if (tud_ready()) {
        return true;
    }
    tud_connect();
    uint32_t t = time_us_32();
    while (!tud_ready()) {
        // Once a computer has answered, it must not be interrupted.
        bool stop = !tud_connected() && give_up != NULL && give_up();
        if (stop || time_us_32() - t > (tud_connected() ? USB_ENUMERATE_US : USB_DETECT_US)) {
            usb_disconnect();
            return false;
        }
        tud_task();
    }
    return true;
#endif
}
