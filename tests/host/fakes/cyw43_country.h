#pragma once
#define CYW43_COUNTRY(A, B, REV) ((unsigned char)(A) | ((unsigned char)(B) << 8) | ((REV) << 16))
#define CYW43_COUNTRY_HUNGARY    CYW43_COUNTRY('H', 'U', 0)
