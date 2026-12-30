#include "sst_index.h"

#include "../util/log.h"

#include <stdio.h>
#include <string.h>

#define INDEX_FILENAME "INDEX"

// Returns the number in a name like 00042.SST, or 0 for any other name.
static uint16_t index_from_name(const char *name) {
    uint32_t index = 0;

    if (strlen(name) != 9 || strcmp(name + 5, ".SST") != 0) {
        return 0;
    }
    for (int i = 0; i < 5; i++) {
        if (name[i] < '0' || name[i] > '9') {
            return 0;
        }
        index = index * 10 + (uint32_t)(name[i] - '0');
    }
    return index <= UINT16_MAX ? (uint16_t)index : 0;
}

static FRESULT find_highest_in(const char *path, uint16_t *highest) {
    DIR dir;
    FILINFO info;
    FRESULT fr = f_opendir(&dir, path);

    if (fr == FR_NO_PATH) {
        return FR_OK;
    }
    if (fr != FR_OK) {
        return fr;
    }
    while ((fr = f_readdir(&dir, &info)) == FR_OK && info.fname[0] != 0) {
        uint16_t index = index_from_name(info.fname);
        if (index > *highest) {
            *highest = index;
        }
    }
    f_closedir(&dir);
    return fr;
}

static uint16_t read_index_file(void) {
    FIL file;
    uint16_t index = 0;
    UINT br = 0;

    if (f_open(&file, INDEX_FILENAME, FA_OPEN_EXISTING | FA_READ) != FR_OK) {
        return 0;
    }
    FRESULT fr = f_read(&file, &index, sizeof(index), &br);
    f_close(&file);
    return fr == FR_OK && br == sizeof(index) ? index : 0;
}

static FRESULT write_index_file(uint16_t index) {
    FIL file;
    UINT bw = 0;
    FRESULT fr = f_open(&file, INDEX_FILENAME, FA_CREATE_ALWAYS | FA_WRITE);

    if (fr != FR_OK) {
        return fr;
    }
    fr = f_write(&file, &index, sizeof(index), &bw);
    FRESULT close_fr = f_close(&file);
    if (fr != FR_OK) {
        return fr;
    }
    return bw == sizeof(index) ? close_fr : FR_DENIED;
}

FRESULT sst_create_next(FIL *file, uint16_t *index) {
    static const char *const directories[] = {"", "uploaded", "trash"};
    uint16_t highest = 0;

    for (size_t i = 0; i < sizeof(directories) / sizeof(directories[0]); i++) {
        FRESULT fr = find_highest_in(directories[i], &highest);
        if (fr != FR_OK) {
            LOG("STORAGE", "Reading directory '%s' failed: %d\n", directories[i], fr);
            return fr;
        }
    }

    // INDEX also remembers recordings that were deleted on a computer, but a damaged one must not use up all numbers.
    uint16_t stored = read_index_file();
    if (stored > highest && stored < UINT16_MAX) {
        highest = stored;
    }
    if (highest == UINT16_MAX) {
        LOG("STORAGE", "No file numbers left\n");
        return FR_DENIED;
    }

    char filename[10];
    *index = highest + 1;
    snprintf(filename, sizeof(filename), "%05u.SST", (unsigned)*index);
    LOG("STORAGE", "Creating file: %s\n", filename);
    FRESULT fr = f_open(file, filename, FA_CREATE_NEW | FA_WRITE);
    if (fr != FR_OK) {
        LOG("STORAGE", "Failed to open %s: %d\n", filename, fr);
        return fr;
    }

    // The next number is found without INDEX too, so failing to update it doesn't stop the recording.
    FRESULT index_fr = write_index_file(*index);
    if (index_fr != FR_OK) {
        LOG("STORAGE", "Failed to update INDEX: %d\n", index_fr);
    }
    return FR_OK;
}
