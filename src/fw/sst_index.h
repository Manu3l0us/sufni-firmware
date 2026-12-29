#ifndef SST_INDEX_H
#define SST_INDEX_H

#include "ff.h"

#include <stdint.h>

// Create the next recording, e.g. 00042.SST, and open it for writing.
// Its number is higher than that of any recording on the card, including those in uploaded/ and trash/, even if the
// INDEX file is missing or damaged. Existing files are never replaced.
FRESULT sst_create_next(FIL *file, uint16_t *index);

#endif // SST_INDEX_H
