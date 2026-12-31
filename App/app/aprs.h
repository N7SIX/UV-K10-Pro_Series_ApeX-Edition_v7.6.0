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
 * UV-K10 Pro resident APRS - consolidated daily feature (core firmware,
 * not an overlay app).
 *
 * Combines the formerly split resident APRS (log, parsers, last stations,
 * view, position source) from app/k10_aprs.c with the APRS TX beacon (AX.25
 * frame build, Bell-202 AFSK send, beacon interval timer) ported from the
 * App/apps/aprstx overlay app. Everything runs from the core 10 ms / 500 ms
 * slices, reusing the existing GNSS fix (K10_GPS_*), clock (K10_Clock_*),
 * radio (BK4819_*, RADIO_*) and flash log ring (0x0E1000) - no duplicated
 * drivers, no conflicts with the standby demodulator.
 *
 * The legacy K10_APRS_* names in app/k10_aprs.h remain as thin compat
 * wrappers so existing overlay apps and call sites keep compiling.
 */

#ifndef APP_APRS_H
#define APP_APRS_H

#include <stdbool.h>
#include <stdint.h>

/* Resident APRS TX settings stored in flash: 32 bytes at 0x00D000. */
typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  lvl;        /* tone level 10-127 */
    int8_t   tw;         /* twist -4..+8 */
    uint8_t  iv;         /* beacon interval index 0-5 (0 = off) */
    uint8_t  call_len;
    char     call[6];
    uint8_t  ssid;       /* callsign SSID 0-15 */
    uint8_t  path;       /* 0 DIRECT,1 WIDE1-1,2 WIDE1-1,WIDE2-1,3 ARISS */
    uint8_t  sym[2];     /* symbol table + code characters */
    uint8_t  hemi;       /* bit 0 south, bit 1 west */
    uint8_t  pos[13];    /* stored position digits DDMMhh DDDMMhh */
} aprs_cfg_t;

/* Resident APRS configuration (stored in flash). */
extern aprs_cfg_t gCfg;

/* APRS TX position source (mirrors K10_APRS_POS_* in k10_aprs.h). */
enum {
    APRS_POS_GNSS = 0,   /* built-in GNSS fix */
    APRS_POS_FIX  = 1,   /* fixed/stored position (app keeps its own) */
    APRS_POS_BT   = 2,   /* phone position over BLE */
};

/* Public APRS API. */
void     APRS_Init(void);                    /* finds the newest log record */
void     APRS_Service10ms(void);             /* drains decoded frames + beacon timer */
void     APRS_Service500ms(void);            /* beacon interval housekeeping + clock */
void     APRS_Log(char dir, const uint8_t *f, uint16_t n);   /* 'R' / 'T', without FCS */
uint16_t APRS_LogCount(void);
bool     APRS_LastRow(uint8_t k, char *call, char *dist);    /* k 0 = newest */

/* Position the TX beacon should use (per menu APRSPs source). Returns true
 * when a position is available; writes centi-arcseconds (360000/degree). */
bool     APRS_Position(int32_t *lat_cas, int32_t *lon_cas);

/* The APRS Log popup: a frame received on the main screen waits to pop up;
 * ViewStart before launching the viewer (popup or log), ViewDone after. */
bool     APRS_ViewPending(void);
void     APRS_ViewStart(bool popup);
void     APRS_ViewDone(void);

/* Side-key action "APRS": send one frame now and return to the main screen. */
void     APRS_SetOneshot(bool on);           /* send one frame on next opportunity */
void     APRS_SendOneshot(void);             /* transmit one frame immediately */

/* Beacon interval: index into {0,1,5,15,30,60} minutes; 0 = beacon off. */
uint8_t  APRS_BeaconIntervalGet(void);
void     APRS_BeaconIntervalSet(uint8_t iv);

/* Tone level (deviation gain, 10-127, default 66) for the AFSK beacon. */
uint8_t  APRS_ToneLevelGet(void);
void     APRS_ToneLevelSet(uint8_t lvl);

/* Tone twist: signed value applied to mark/space deviation asymmetry. */
int8_t   APRS_TwistGet(void);
void     APRS_TwistSet(int8_t tw);

/* Callsign: up to CALL_MAX (5) chars. */
#define CALL_MAX 6u

uint8_t  APRS_CallLenGet(void);
void     APRS_CallGet(char *out);
void     APRS_CallSet(const char *call, uint8_t len);

/* SSID (0-15), digipeat path index into the path table. */
uint8_t  APRS_SsidGet(void);
void     APRS_SsidSet(uint8_t ssid);
uint8_t  APRS_PathGet(void);
void     APRS_PathSet(uint8_t path);

/* Symbol table (byte 0) and symbol code (byte 1). */
void     APRS_SymGet(uint8_t *sym);
void     APRS_SymSet(uint8_t a, uint8_t b);

/* Stored position: centi-arcseconds (360000/degree). */
bool     APRS_PositionSet(int32_t lat_cas, int32_t lon_cas);
void     APRS_PositionGet(int32_t *lat_cas, int32_t *lon_cas);

/* Is the resident APRS feature enabled (ENABLE_K10 build)? */
bool     APRS_IsEnabled(void);

/* Legacy compat names (thin wrappers, see app/k10_aprs.c). */
#define K10_APRS_POS_GNSS APRS_POS_GNSS
#define K10_APRS_POS_FIX  APRS_POS_FIX
#define K10_APRS_POS_BT   APRS_POS_BT

#endif /* APP_APRS_H */