/*
    The MIT License
    Copyright (c) 2025 ElmueSoft / Nakanishi Kiyomaro / Normadotcom
    https://netcult.ch/elmue/CANable Firmware Update
*/

// This file is compiled on every build (see Build/GCC_Rules.mk), so __DATE__ and __TIME__ are always the time of the build.
// GIT_REV is passed by the makefile only if git is available ("d7f1a58" or "d7f1a58-dirty" with uncommitted changes).

#include <stdio.h>
#include <string.h>
#include "build_info.h"

// Returns the firmware version, the build date / time and the git commit as one line for the debug output.
const char* build_info_get()
{
    static char info[80];
    if (info[0])
        return info;

    // __DATE__ = "Nov 13 2026" --> "2026-11-13"
    const char* date   = __DATE__;
    const char* months = "JanFebMarAprMayJunJulAugSepOctNovDec";
    const char* found  = strstr(months, (char[]){ date[0], date[1], date[2], 0 });
    int month = found ? (int)(found - months) / 3 + 1 : 0;
    int day   = (date[4] == ' ' ? 0 : date[4] - '0') * 10 + (date[5] - '0');

    // FIRMWARE_VERSION_BCD = 0x261001 --> "26.10.01"
    int len = sprintf(info, "Firmware %02X.%02X.%02X, built %.4s-%02d-%02d %s",
                      (FIRMWARE_VERSION_BCD >> 16) & 0xFF, (FIRMWARE_VERSION_BCD >> 8) & 0xFF, FIRMWARE_VERSION_BCD & 0xFF,
                      date + 7, month, day, __TIME__);
#ifdef GIT_REV
    snprintf(info + len, sizeof(info) - len, ", git %s", GIT_REV);
#else
    (void)len;
#endif
    return info;
}
