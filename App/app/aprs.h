/* Copyright 2026 Sean, N7SIX
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 *     Unless required by applicable law or agreed to in writing, software
 *     distributed under the License is distributed on an "AS IS" BASIS,
 *     WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *     See the License for the specific language governing permissions and
 *     limitations under the License.
 */

/*
 * UV-K10 Pro resident APRS transmitter (core firmware, not an overlay app):
 * the APRS menu settings, the AX.25 UI position frame and the Bell-202 AFSK
 * beacon (manual from the menu, or on a timer from the 500 ms slice).
 *
 * Reception, the log ring (0x0E1000) and the main-screen station lines stay
 * in app/k10_aprs.c, the single owner of the log: a frame sent here is
 * logged through K10_APRS_Log().
 */

#ifndef APP_APRS_H
#define APP_APRS_H

#include <stdbool.h>
#include <stdint.h>

#define CALL_MAX          6u     /* callsign characters, without the SSID */
#define APRS_COMMENT_MAX  24u
#define APRS_POS_DIGITS   13u    /* DDMMhh DDDMMhh */

/* Resident APRS TX settings, stored in the K10 data sector at 0x0E0000
 * (shared with the time zone and Si4732 records at 0x0E0F00 and above). */
typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  lvl;        /* tone level 10-127 */
    int8_t   tw;         /* twist -4..+8 */
    uint8_t  iv;         /* beacon interval index 0-5 (0 = off) */
    uint8_t  call_len;   /* 0 = use the boot-message callsign */
    char     call[CALL_MAX];
    uint8_t  ssid;       /* callsign SSID 0-15 */
    uint8_t  path;       /* 0 DIRECT, 1 WIDE1-1, 2 WIDE1-1,WIDE2-1, 3 ARISS */
    uint8_t  sym[2];     /* symbol table + code characters */
    uint8_t  hemi;       /* bit 0 south, bit 1 west */
    uint8_t  pos[APRS_POS_DIGITS];   /* stored (FIX) position digits */
    uint16_t rsvd;
    uint8_t  cmt_len;    /* comment length 0..APRS_COMMENT_MAX */
    char     cmt[APRS_COMMENT_MAX];  /* comment appended after the symbol */
} aprs_cfg_t;

/* Resident APRS configuration (stored in flash). */
extern aprs_cfg_t gCfg;

/* APRS TX position source (menu APRSPs; same values as K10_APRS_POS_*). */
enum {
    APRS_POS_GNSS = 0,   /* built-in GNSS fix */
    APRS_POS_FIX  = 1,   /* stored position (menu APPos) */
    APRS_POS_BT   = 2,   /* phone position over BLE */
};

void     APRS_Init(void);                /* loads the settings from flash */
void     APRS_Service500ms(void);        /* beacon interval timer */
void     APRS_SaveConfig(void);          /* persist gCfg */

/* Send one frame now (side key APRS). False when it cannot go out: no callsign
 * or position, TX not allowed, or the channel busy. */
bool     APRS_SendManual(void);

/* Beacon interval: index into {off, 1, 5, 15, 30, 60} minutes. */
uint8_t  APRS_BeaconIntervalGet(void);
void     APRS_BeaconIntervalSet(uint8_t iv);

/* Tone level (deviation gain 10-127, default 66) and twist (-4..+8). */
uint8_t  APRS_ToneLevelGet(void);
void     APRS_ToneLevelSet(uint8_t lvl);
int8_t   APRS_TwistGet(void);
void     APRS_TwistSet(int8_t tw);

/* Callsign: 3 to CALL_MAX letters/digits, upper-cased. CallSet(_, 0) clears it
 * (the boot-message callsign is used). CallGet: out holds CALL_MAX + 1.
 * CallEffective: the callsign the beacon sends (stored, else the boot
 * message's first word); returns its length, 0 when there is none. */
uint8_t  APRS_CallLenGet(void);
void     APRS_CallGet(char *out);
bool     APRS_CallSet(const char *call, uint8_t len);
uint8_t  APRS_CallEffective(char *out);

uint8_t  APRS_SsidGet(void);
void     APRS_SsidSet(uint8_t ssid);
uint8_t  APRS_PathGet(void);
void     APRS_PathSet(uint8_t path);

/* Symbol table (byte 0) and symbol code (byte 1). */
void     APRS_SymGet(uint8_t *sym);
void     APRS_SymSet(uint8_t a, uint8_t b);

/* Comment after the symbol; printable ASCII, '|' and '~' are dropped (APRS
 * reserves them). CommentGet copies at most size - 1 characters. */
uint8_t  APRS_CommentLenGet(void);
void     APRS_CommentGet(char *out, uint8_t size);
void     APRS_CommentSet(const char *cmt, uint8_t len);

/* Stored (FIX) position, used when the APRSPs source is FIX; all digits 0 means
 * none stored. Entered by hand (menu APPos) as text, one coordinate each:
 * latitude "DDMMhhN" (N/S), longitude "DDDMMhhE" (E/W); DD degrees, MM minutes,
 * hh hundredths of a minute. `out` holds 9 characters.
 * PositionText: the stored coordinate; PositionFix: the current GNSS fix (false
 * without one). PositionValid: whether the text is a valid coordinate.
 * PositionSet: stores both; false (nothing changed) when either is invalid. */
void     APRS_PositionText(bool longitude, char *out);
bool     APRS_PositionFix(bool longitude, char *out);
bool     APRS_PositionValid(bool longitude, const char *text);
bool     APRS_PositionSet(const char *lat, const char *lon);

#endif /* APP_APRS_H */
