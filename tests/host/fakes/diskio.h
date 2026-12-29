#pragma once
#include "ff.h"
#define FF_MAX_SS 512
typedef enum { RES_OK, RES_ERROR, RES_WRPRT, RES_NOTRDY, RES_PARERR } DRESULT;
DRESULT disk_read(BYTE pdrv, BYTE *buff, uint32_t sector, UINT count);
