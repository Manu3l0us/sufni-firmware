#pragma once
// In-memory stand-in for the parts of FatFs used by the code under test.
#include <stdint.h>

typedef unsigned int UINT;
typedef uint64_t FSIZE_t;
typedef uint8_t BYTE;

typedef enum {
    FR_OK = 0,
    FR_DISK_ERR = 1,
    FR_INT_ERR = 2,
    FR_NOT_READY = 3,
    FR_NO_FILE = 4,
    FR_NO_PATH = 5,
    FR_DENIED = 7,
    FR_EXIST = 8,
    FR_INVALID_OBJECT = 9,
} FRESULT;

typedef struct {
    uint32_t magic;
    int file;
    FSIZE_t pos;
    BYTE mode;
} FIL;

typedef struct {
    FSIZE_t fsize;
    char fname[32];
} FILINFO;

typedef struct {
    char path[32];
    int next;
} DIR;

typedef struct {
    int unused;
} FATFS;

#define FA_READ          0x01
#define FA_WRITE         0x02
#define FA_OPEN_EXISTING 0x00
#define FA_CREATE_NEW    0x04
#define FA_CREATE_ALWAYS 0x08
#define FA_OPEN_ALWAYS   0x10

FRESULT f_open(FIL *fp, const char *path, BYTE mode);
FRESULT f_close(FIL *fp);
FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br);
FRESULT f_write(FIL *fp, const void *buff, UINT btw, UINT *bw);
FRESULT f_lseek(FIL *fp, FSIZE_t ofs);
FRESULT f_sync(FIL *fp);
FSIZE_t f_tell(FIL *fp);
FRESULT f_truncate(FIL *fp);
FRESULT f_mkdir(const char *path);
FRESULT f_mount(FATFS *fs, const char *path, BYTE now);
FRESULT f_stat(const char *path, FILINFO *fno);
FRESULT f_unlink(const char *path);
FRESULT f_rename(const char *from, const char *to);
int f_eof(FIL *fp);
FSIZE_t f_size(FIL *fp);
FRESULT f_opendir(DIR *dp, const char *path);
FRESULT f_readdir(DIR *dp, FILINFO *fno);
FRESULT f_closedir(DIR *dp);
char *f_gets(char *buff, int len, FIL *fp);
