#include "fakes.h"

#include "as5600.h"
#include "diskio.h"
#include "ff.h"
#include "ff_stdio.h"
#include "hardware/adc.h"
#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hw_config.h"
#include "pico/error.h"
#include "pico/stdlib.h"
#include "ssd1306.h"

#include "../../../src/fw/display.h"
#include "../../../src/fw/hardware_config.h"
#include "../../../src/fw/helpers.h"
#include "../../../src/util/i2c_safe.h"

#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define I2C_ERROR PICO_ERROR_GENERIC

// ----------------------------------------------------------------------------
// Time and buttons

static _Atomic absolute_time_t now_us;
absolute_time_t get_absolute_time(void) { return now_us; }
absolute_time_t make_timeout_time_ms(uint32_t ms) { return now_us + ms * 1000ull; }
int64_t absolute_time_diff_us(absolute_time_t from, absolute_time_t to) { return (int64_t)(to - from); }
void sleep_ms(uint32_t ms) { now_us += ms * 1000ull; }
uint64_t time_us_64(void) { return now_us; }
volatile int fake_idle_loops;

void tight_loop_contents(void) {
    now_us += 1;
    fake_idle_loops++;
    sched_yield();
}

#define MAX_TIMERS 8
static repeating_timer_t *timers[MAX_TIMERS];

bool add_repeating_timer_us(int64_t delay_us, repeating_timer_callback_t callback, void *user_data,
                            repeating_timer_t *timer) {
    (void)delay_us;
    for (int i = 0; i < MAX_TIMERS; i++) {
        if (timers[i] == NULL) {
            timer->callback = callback;
            timer->user_data = user_data;
            timers[i] = timer;
            return true;
        }
    }
    return false;
}

bool cancel_repeating_timer(repeating_timer_t *timer) {
    for (int i = 0; i < MAX_TIMERS; i++) {
        if (timers[i] == timer) {
            timers[i] = NULL;
            return true;
        }
    }
    return false;
}

void fake_run_timers(void) {
    for (int i = 0; i < MAX_TIMERS; i++) {
        repeating_timer_t *timer = timers[i];
        if (timer != NULL && !timer->callback(timer)) {
            timers[i] = NULL;
        }
    }
}

int fake_active_timers(void) {
    int count = 0;
    for (int i = 0; i < MAX_TIMERS; i++) { count += timers[i] != NULL; }
    return count;
}

void (*fake_on_press)(int press);
bool fake_press_right;
bool fake_buttons_idle;
static bool right_pressed;
static int button_reads;

void gpio_init(uint gpio) { (void)gpio; }
void gpio_set_function(uint gpio, int function) { (void)gpio, (void)function; }
void gpio_pull_up(uint gpio) { (void)gpio; }
void gpio_set_dir(uint gpio, bool out) { (void)gpio, (void)out; }
void gpio_put(uint gpio, bool value) { (void)gpio, (void)value; }

// Pins are active low. Reads of the left button alternate: released, pressed, released, pressed, ...
bool gpio_get(uint gpio) {
    if (fake_buttons_idle) {
        return true;
    }
    if (gpio == BUTTON_RIGHT) {
        right_pressed = !right_pressed && fake_press_right;
        return !right_pressed;
    }
    if (gpio != BUTTON_LEFT) {
        return true;
    }
    bool pressed = button_reads++ % 2 == 1;
    if (pressed && fake_on_press) {
        fake_on_press(button_reads / 2);
    }
    return !pressed;
}

// ----------------------------------------------------------------------------
// Analog

uint16_t fake_adc[5];
int fake_adc_noise;
static uint adc_input;
static int adc_reads;
void adc_gpio_init(uint gpio) { (void)gpio; }
void adc_select_input(uint input) { adc_input = input; }
uint16_t adc_read(void) {
    int value = fake_adc[adc_input] + (adc_reads++ % 2 == 0 ? fake_adc_noise : -fake_adc_noise);
    return (uint16_t)(value < 0 ? 0 : value > 4095 ? 4095 : value);
}

bool on_battery(void) { return true; }
float read_voltage(void) { return 3.9f; }

// ----------------------------------------------------------------------------
// I2C with an AS5600 on each bus and an LSM6DSO on the first

i2c_inst_t fake_i2c[2] = {{0}, {1}};
struct fake_as5600 fake_as5600[2];

static uint8_t as5600_reg(struct fake_as5600 *dev, uint8_t reg) {
    uint16_t zero = (uint16_t)((dev->regs[0x01] << 8 | dev->regs[0x02]) & 0xfff);
    uint16_t scaled = (dev->angle - zero) & 0xfff;
    switch (reg) {
        case 0x0b:
            return dev->magnet ? 0x20 : 0x00;
        case 0x0c:
            return dev->angle >> 8;
        case 0x0d:
            return dev->angle & 0xff;
        case 0x0e:
            return scaled >> 8;
        case 0x0f:
            return scaled & 0xff;
        default:
            return dev->regs[reg];
    }
}

struct fake_lsm6dso fake_lsm6dso;

static uint8_t lsm6dso_reg(uint8_t reg) {
    if (reg == 0x0f) {
        return fake_lsm6dso.id;
    }
    if (reg >= 0x28 && reg <= 0x2d) {
        // Counts per g for the FS_XL bits of CTRL1_XL: 2, 16, 4 and 8 g
        static const float counts_per_g[4] = {16384, 2048, 8192, 4096};
        float value = fake_lsm6dso.accel_g[(reg - 0x28) / 2] * counts_per_g[fake_lsm6dso.regs[0x10] >> 2 & 3];
        if (fake_lsm6dso.regs[0x10] >> 4 == 0) {
            value = 0; // switched off, as after a power loss
        }
        int16_t counts = (int16_t)(value > 32767 ? 32767 : value < -32768 ? -32768 : value);
        return (reg & 1) ? (uint16_t)counts >> 8 : counts & 0xff;
    }
    return fake_lsm6dso.regs[reg];
}

static int lsm6dso_transfer(const uint8_t *src, uint8_t *dst, size_t len) {
    if (!fake_lsm6dso.connected) {
        return I2C_ERROR;
    }
    if (dst) {
        for (size_t i = 0; i < len; i++) { dst[i] = lsm6dso_reg(fake_lsm6dso.pointer++); }
    } else {
        fake_lsm6dso.pointer = src[0];
        for (size_t i = 1; i < len; i++) { fake_lsm6dso.regs[fake_lsm6dso.pointer++] = src[i]; }
    }
    return (int)len;
}

uint spi_init(spi_inst_t *spi, uint baudrate) {
    (void)spi;
    return baudrate;
}
void spi_set_format(spi_inst_t *spi, uint data_bits, int cpol, int cpha, int order) {
    (void)spi, (void)data_bits, (void)cpol, (void)cpha, (void)order;
}
int spi_write_blocking(spi_inst_t *spi, const uint8_t *src, size_t len) {
    (void)spi, (void)src, (void)len;
    abort();
}
int spi_read_blocking(spi_inst_t *spi, uint8_t repeated_tx_data, uint8_t *dst, size_t len) {
    (void)spi, (void)repeated_tx_data, (void)dst, (void)len;
    abort();
}

uint fake_i2c_baudrate[2];

uint i2c_set_baudrate(i2c_inst_t *i2c, uint baudrate) { return fake_i2c_baudrate[i2c->index] = baudrate; }
uint i2c_init(i2c_inst_t *i2c, uint baudrate) { return i2c_set_baudrate(i2c, baudrate); }

// Lets the cable or the bus fail in the middle of a sequence.
static void count_transfer(struct fake_as5600 *dev) {
    if (dev->stuck_after > 0 && --dev->stuck_after == 0) {
        dev->stuck = true;
    }
    if (dev->lost_after > 0 && --dev->lost_after == 0) {
        dev->connected = false;
        memset(dev->regs, 0, sizeof(dev->regs));
    }
}

static void check_not_stuck(const struct fake_as5600 *dev) {
    if (dev->stuck) {
        fprintf(stderr, "a blocking I2C call would freeze the device\n");
        abort();
    }
}

static int write_transfer(i2c_inst_t *i2c, uint8_t addr, const uint8_t *src, size_t len) {
    struct fake_as5600 *dev = &fake_as5600[i2c->index];
    if (i2c == i2c0 && addr == 0x6b && len > 0) {
        return lsm6dso_transfer(src, NULL, len);
    }
    if (addr != 0x36 || !dev->connected || len == 0) {
        return I2C_ERROR;
    }
    dev->pointer = src[0];
    for (size_t i = 1; i < len; i++) { dev->regs[dev->pointer++] = src[i]; }
    return (int)len;
}

static int read_transfer(i2c_inst_t *i2c, uint8_t addr, uint8_t *dst, size_t len) {
    struct fake_as5600 *dev = &fake_as5600[i2c->index];
    if (i2c == i2c0 && addr == 0x6b) {
        return lsm6dso_transfer(NULL, dst, len);
    }
    if (addr != 0x36 || !dev->connected) {
        return I2C_ERROR; // dst is left untouched, like the SDK
    }
    for (size_t i = 0; i < len; i++) { dst[i] = as5600_reg(dev, dev->pointer++); }
    return (int)len;
}

int i2c_write_blocking(i2c_inst_t *i2c, uint8_t addr, const uint8_t *src, size_t len, bool nostop) {
    (void)nostop;
    count_transfer(&fake_as5600[i2c->index]);
    check_not_stuck(&fake_as5600[i2c->index]);
    return write_transfer(i2c, addr, src, len);
}

int i2c_read_blocking(i2c_inst_t *i2c, uint8_t addr, uint8_t *dst, size_t len, bool nostop) {
    (void)nostop;
    count_transfer(&fake_as5600[i2c->index]);
    check_not_stuck(&fake_as5600[i2c->index]);
    return read_transfer(i2c, addr, dst, len);
}

int i2c_write_timeout_bounded_us(i2c_inst_t *i2c, uint8_t addr, const uint8_t *src, size_t len, bool nostop,
                                 uint timeout_us) {
    (void)timeout_us, (void)nostop;
    count_transfer(&fake_as5600[i2c->index]);
    if (fake_as5600[i2c->index].stuck) {
        return PICO_ERROR_TIMEOUT;
    }
    return write_transfer(i2c, addr, src, len);
}

int i2c_read_timeout_bounded_us(i2c_inst_t *i2c, uint8_t addr, uint8_t *dst, size_t len, bool nostop,
                                uint timeout_us) {
    (void)timeout_us, (void)nostop;
    count_transfer(&fake_as5600[i2c->index]);
    if (fake_as5600[i2c->index].stuck) {
        return PICO_ERROR_TIMEOUT;
    }
    return read_transfer(i2c, addr, dst, len);
}

bool i2c_recover_bus(i2c_inst_t *i2c, uint sda_gpio, uint scl_gpio, uint baudrate, uint pulse_count, uint delay_us) {
    (void)sda_gpio, (void)scl_gpio, (void)baudrate, (void)pulse_count, (void)delay_us;
    fake_as5600[i2c->index].recoveries++;
    fake_as5600[i2c->index].stuck = fake_as5600[i2c->index].stays_stuck;
    return fake_as5600[i2c->index].connected;
}

// ----------------------------------------------------------------------------
// Display

static char display_log[65536];

static void display_record(const char *text) {
    size_t used = strlen(display_log);
    snprintf(display_log + used, sizeof(display_log) - used, "%s\n", text);
}

bool fake_display_showed(const char *message) {
    char line[64];
    snprintf(line, sizeof(line), "%s\n", message);
    return strstr(display_log, line) != NULL;
}

void display_message(ssd1306_t *disp, const char *message) {
    (void)disp;
    display_record(message);
}
void display_message_with_subtitle(ssd1306_t *disp, const char *message, const char *subtitle) {
    display_message(disp, message);
    display_record(subtitle);
}
void display_error(ssd1306_t *disp, const char *code, const char *hint) {
    display_message_with_subtitle(disp, code, hint);
}
void display_calibration_step(ssd1306_t *disp, const struct calibration_step_view *view) {
    char text[32];
    snprintf(text, sizeof(text), "%u/%u %s", view->number, view->total, view->title);
    display_message(disp, text);
}
void display_calibration_problem(ssd1306_t *disp, const struct calibration_problem_view *view) {
    display_message_with_subtitle(disp, view->title, view->line1);
}
void display_recording_view(ssd1306_t *disp, const struct recording_view_model *model) {
    char text[32];
    (void)disp;
    snprintf(text, sizeof(text), "file %u, %lu s", model->file_index, (unsigned long)model->elapsed_seconds);
    display_record(text);
}
void ssd1306_clear(ssd1306_t *disp) { (void)disp; }
void ssd1306_show(ssd1306_t *disp) { (void)disp; }
void ssd1306_draw_string(ssd1306_t *disp, uint32_t x, uint32_t y, uint32_t scale, const char *text) {
    (void)disp, (void)x, (void)y, (void)scale;
    display_record(text);
}

// ----------------------------------------------------------------------------
// SD card

#define MAX_FILES 16
#define MAX_SIZE  (256 * 1024)
#define FIL_MAGIC 0x46414b45u

static struct {
    bool exists;
    char name[32];
    uint8_t data[MAX_SIZE];
    size_t size;
    _Atomic size_t synced_size;
} files[MAX_FILES];

int fake_disk_space_left;
volatile bool fake_card_present;
volatile bool fake_card_blocked;
static bool card_lost;
static sd_card_t sd_card;

sd_card_t *sd_get_by_num(size_t num) { return num == 0 ? &sd_card : NULL; }

static bool card_works(void) {
    card_lost = card_lost || !fake_card_present;
    return !card_lost;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, uint32_t sector, UINT count) {
    (void)pdrv, (void)sector;
    memset(buff, 0, count * FF_MAX_SS);
    return card_works() ? RES_OK : RES_ERROR;
}

FRESULT f_mount(FATFS *fs, const char *path, BYTE now) {
    (void)fs, (void)path, (void)now;
    if (!fake_card_present) {
        return FR_NOT_READY;
    }
    if (sd_card.state.m_Status & STA_NOINIT) {
        sd_card.state.m_Status = 0;
        card_lost = false;
    }
    return card_works() ? FR_OK : FR_DISK_ERR;
}

static int find_file(const char *path) {
    for (int i = 0; i < MAX_FILES; i++) {
        if (files[i].exists && strcmp(files[i].name, path) == 0) {
            return i;
        }
    }
    return -1;
}

static int create_file(const char *path) {
    for (int i = 0; i < MAX_FILES; i++) {
        if (!files[i].exists) {
            memset(&files[i], 0, sizeof(files[i]));
            files[i].exists = true;
            snprintf(files[i].name, sizeof(files[i].name), "%s", path);
            return i;
        }
    }
    fprintf(stderr, "fake SD card: too many files\n");
    abort();
}

void fake_file_put(const char *path, const void *data, size_t len) {
    int i = find_file(path);
    if (i < 0) {
        i = create_file(path);
    }
    if (len > MAX_SIZE) {
        abort();
    }
    memcpy(files[i].data, data, len);
    files[i].size = len;
}

int fake_file_synced_size(const char *path) {
    int i = find_file(path);
    return i < 0 ? -1 : (int)files[i].synced_size;
}

int fake_file_size(const char *path) {
    int i = find_file(path);
    return i < 0 ? -1 : (int)files[i].size;
}

const uint8_t *fake_file_data(const char *path) {
    int i = find_file(path);
    return i < 0 ? NULL : files[i].data;
}

void fake_file_truncate(const char *path, size_t len) {
    int i = find_file(path);
    if (i < 0 || len > files[i].size) {
        abort();
    }
    files[i].size = len;
}

FRESULT f_open(FIL *fp, const char *path, BYTE mode) {
    int i = find_file(path);
    fp->magic = 0;
    if (!card_works()) {
        return FR_DISK_ERR;
    }
    if (i >= 0 && (mode & FA_CREATE_NEW)) {
        return FR_EXIST;
    }
    if (i < 0) {
        if (!(mode & (FA_CREATE_NEW | FA_CREATE_ALWAYS | FA_OPEN_ALWAYS))) {
            return FR_NO_FILE;
        }
        i = create_file(path);
    }
    if (mode & FA_CREATE_ALWAYS) {
        files[i].size = 0;
    }
    *fp = (FIL){.magic = FIL_MAGIC, .file = i, .pos = 0, .mode = mode};
    return FR_OK;
}

FRESULT f_close(FIL *fp) {
    if (fp->magic != FIL_MAGIC) {
        return FR_INVALID_OBJECT;
    }
    FRESULT fr = f_sync(fp);
    fp->magic = 0;
    return fr;
}

int fake_file_reads;
FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br) {
    fake_file_reads++;
    *br = 0;
    if (fp->magic != FIL_MAGIC || !(fp->mode & FA_READ)) {
        return FR_INVALID_OBJECT;
    }
    if (!card_works()) {
        return FR_DISK_ERR;
    }
    size_t left = files[fp->file].size - fp->pos;
    UINT n = btr < left ? btr : (UINT)left;
    memcpy(buff, files[fp->file].data + fp->pos, n);
    fp->pos += n;
    *br = n;
    return FR_OK;
}

// Like FatFs, a full card gives FR_OK with fewer bytes written than requested.
FRESULT f_write(FIL *fp, const void *buff, UINT btw, UINT *bw) {
    *bw = 0;
    if (fp->magic != FIL_MAGIC || !(fp->mode & FA_WRITE)) {
        return FR_INVALID_OBJECT;
    }
    while (fake_card_blocked) { sched_yield(); }
    if (!card_works()) {
        return FR_DISK_ERR;
    }
    UINT n = btw;
    if (fake_disk_space_left >= 0 && n > (UINT)fake_disk_space_left) {
        n = (UINT)fake_disk_space_left;
    }
    if (fp->pos > MAX_SIZE || n > MAX_SIZE - fp->pos) {
        abort();
    }
    memcpy(files[fp->file].data + fp->pos, buff, n);
    fp->pos += n;
    if (fp->pos > files[fp->file].size) {
        files[fp->file].size = fp->pos;
    }
    if (fake_disk_space_left >= 0) {
        fake_disk_space_left -= (int)n;
    }
    *bw = n;
    return FR_OK;
}

FRESULT f_lseek(FIL *fp, FSIZE_t ofs) {
    if (fp->magic != FIL_MAGIC || ofs > files[fp->file].size) {
        return FR_INVALID_OBJECT;
    }
    fp->pos = ofs;
    return FR_OK;
}

FRESULT f_sync(FIL *fp) {
    if (fp->magic != FIL_MAGIC) {
        return FR_INVALID_OBJECT;
    }
    if (!card_works()) {
        return FR_DISK_ERR;
    }
    files[fp->file].synced_size = files[fp->file].size;
    return FR_OK;
}

FSIZE_t f_tell(FIL *fp) { return fp->pos; }

FRESULT f_truncate(FIL *fp) {
    if (!card_works()) {
        return FR_DISK_ERR;
    }
    files[fp->file].size = fp->pos;
    return FR_OK;
}

FRESULT f_mkdir(const char *path) {
    (void)path;
    return FR_OK;
}

FSIZE_t f_size(FIL *fp) { return files[fp->file].size; }

FRESULT f_stat(const char *path, FILINFO *fno) {
    int i = find_file(path);
    if (i < 0) {
        return FR_NO_FILE;
    }
    if (fno) {
        fno->fsize = files[i].size;
    }
    return FR_OK;
}

FRESULT f_unlink(const char *path) {
    int i = find_file(path);
    if (i < 0) {
        return FR_NO_FILE;
    }
    files[i].exists = false;
    return FR_OK;
}

FRESULT f_rename(const char *from, const char *to) {
    int i = find_file(from);
    if (i < 0) {
        return FR_NO_FILE;
    }
    if (find_file(to) >= 0) {
        return FR_EXIST;
    }
    snprintf(files[i].name, sizeof(files[i].name), "%s", to);
    return FR_OK;
}

int ff_rename(const char *from, const char *to, int overwrite) {
    if (overwrite && find_file(from) >= 0) {
        f_unlink(to);
    }
    return f_rename(from, to) == FR_OK ? 0 : -1;
}

FRESULT f_opendir(DIR *dp, const char *path) {
    snprintf(dp->path, sizeof(dp->path), "%s%s", path, path[0] ? "/" : "");
    dp->next = 0;
    return card_works() ? FR_OK : FR_DISK_ERR;
}

FRESULT f_readdir(DIR *dp, FILINFO *fno) {
    size_t prefix = strlen(dp->path);
    fno->fname[0] = 0;
    while (dp->next < MAX_FILES && fno->fname[0] == 0) {
        int i = dp->next++;
        if (files[i].exists && strncmp(files[i].name, dp->path, prefix) == 0 && !strchr(files[i].name + prefix, '/')) {
            snprintf(fno->fname, sizeof(fno->fname), "%s", files[i].name + prefix);
        }
    }
    return FR_OK;
}

FRESULT f_closedir(DIR *dp) {
    (void)dp;
    return FR_OK;
}

char *f_gets(char *buff, int len, FIL *fp) {
    int n = 0;
    UINT br;
    while (n < len - 1 && f_read(fp, &buff[n], 1, &br) == FR_OK && br == 1) {
        if (buff[n++] == '\n') {
            break;
        }
    }
    buff[n] = 0;
    return n > 0 ? buff : NULL;
}

// ----------------------------------------------------------------------------

void fakes_reset(void) {
    now_us = 1;
    button_reads = 0;
    fake_on_press = NULL;
    fake_press_right = right_pressed = fake_buttons_idle = false;
    adc_input = 0;
    memset(fake_adc, 0, sizeof(fake_adc));
    fake_adc_noise = 0;
    adc_reads = 0;
    memset(fake_as5600, 0, sizeof(fake_as5600));
    for (int i = 0; i < 2; i++) { fake_as5600[i].connected = fake_as5600[i].magnet = true; }
    memset(&fake_lsm6dso, 0, sizeof(fake_lsm6dso));
    fake_lsm6dso.connected = true;
    fake_lsm6dso.id = 0x6c;
    display_log[0] = 0;
    memset(files, 0, sizeof(files));
    fake_disk_space_left = -1;
    fake_card_present = true;
    fake_card_blocked = card_lost = false;
    sd_card.state.m_Status = 0;
    memset(timers, 0, sizeof(timers));
}

int f_eof(FIL *fp) { return fp->pos >= files[fp->file].size; }
