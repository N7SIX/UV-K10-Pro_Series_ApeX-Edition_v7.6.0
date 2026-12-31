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
 * The legacy K10_APRS_* names in app/k10_aprs.c remain as thin compat
 * wrappers so existing overlay apps and call sites keep compiling.
 */

#include <string.h>
#include "app/aprs.h"
#include "app/k10_aprs_rx.h"
#include "app/k10_clock.h"
#include "app/k10_gps.h"
#include "app/uart.h"
#include "apps/app_api.h"
#include "driver/bk4819.h"
#include "driver/py25q16.h"
#include "driver/system.h"
#include "external/printf/printf.h"
#include "functions.h"
#include "misc.h"
#include "radio.h"
#include "settings.h"
#include "ui/ui.h"

/* --------------------------------------------------------------------- log */
/* Own ring in the K10 data area: 0x0E1000 + (seq % 240) * 256, 15 sectors up
 * to 0x0EFFFF (user, 2026-12-09: 240 records rather than stock's 64). The
 * record layout is stock 8.02.16's (as the K10 BLE branch keeps it at stock
 * 0x22000); a frame we sent has 'T' in the first padding byte (stock: 0x00). */
#define LOG_BASE   0x0E1000u
#define LOG_SLOT   256u
#define LOG_SLOTS  240u
#define LOG_FRAME  (LOG_SLOT - 0x18u - 1u)

/* ----------------------------------------------------------------- config */
/* Resident APRS TX settings stored in flash: 32 bytes at 0x00D000,
 * right after the boot-logo sector (0x00C000-0x00D000). Erased flash
 * = factory defaults. */
#define APRS_CFG_ADDR   0x00D000u
#define APRS_CFG_MAGIC  0x58545352u   /* "RTSX" */
#define APRS_CFG_LEN    32u
#define LVL_MIN         10u
#define LVL_MAX         127u
#define LVL_DEF         66u

typedef struct __attribute__((packed)) {
    uint32_t seq;           /* 0, 1, 2 ... (0xFFFFFFFF = empty) */
    uint32_t utc;           /* Unix seconds, 0 without a clock */
    char     call[12];      /* source "CALL-SS" */
    uint8_t  dir;           /* 0x00 received (stock), 'T' sent */
    uint8_t  pad[3];        /* FF FF FF */
    uint8_t  frame[LOG_SLOT - 0x18u];   /* AX.25 without FCS, 0x00-terminated */
} log_rec_t;
_Static_assert(sizeof(log_rec_t) == LOG_SLOT, "log record must fill a 256 B slot");

static log_rec_t gRec;      /* the one record buffer: log, last stations, screens */
static uint32_t gLogSeq;    /* seq of the newest record */
static uint16_t gLogCount;
static bool     gOneshot;
static uint8_t  gView;      /* 1 a frame to pop up, 2 the viewer runs as a popup */
static uint16_t gViewAge;   /* 10 ms ticks a pending popup still waits for an idle radio */

/* Beacon interval and tone level are stored in gCfg. */

static uint8_t addr_text(const uint8_t *a, char *o)
{
    uint8_t k = 0;
    for (uint8_t i = 0; i < 6; i++) {
        const char c = (char)(a[i] >> 1);
        if (c != ' ') o[k++] = c;
    }
    const uint8_t ssid = (a[6] >> 1) & 0x0F;
    if (ssid) {
        o[k++] = '-';
        if (ssid >= 10) o[k++] = '1';
        o[k++] = (char)('0' + ssid % 10);
    }
    o[k] = 0;
    return k;
}

static void build(void);
static void applyLivePosition(void);
aprs_cfg_t gCfg;
static void cfgLoad(void);

/* ------------------------------------------------------- TX beacon constants */
#define TAIL_FLAGS    3u
#define PATH_HOPS     2u
#define PATH_ARISS    3u
#define PATH_MAX      PATH_ARISS
#define F_MARK      12389u
#define F_SPACE     22714u
#define INFO_LEN    (1u + 8u + 1u + 9u + 1u + 24u)
#define FRAME_MAX   (7u + 7u + PATH_HOPS * 7u + 2u + INFO_LEN + 2u)
#define POS_DIGITS  13u
#define LAT_DIGITS  6u

static const uint8_t IV_MIN[] = {0u, 1u, 5u, 15u, 30u, 60u};
#define IV_COUNT    (sizeof IV_MIN)

enum { ST_IDLE = 0, ST_TX, ST_DENIED, ST_NOCALL, ST_NOEDIT };
#define TXDELAY_FLAGS 40u

static struct {
    uint8_t  flen, space, ones, lvl, status;
    int8_t   tw;
    uint8_t  hemi, ssid, path, sym[2];
    uint16_t sent;
    uint32_t tPrev, tCyc, next;
    uint8_t  pos[POS_DIGITS];
    char     call[CALL_MAX + 1];
    uint8_t  callLen;
    uint8_t  frm[FRAME_MAX];
} g;

void APRS_Init(void)
{
    gLogSeq = 0;
    gLogCount = 0;
    bool any = false;
    for (uint16_t i = 0; i < LOG_SLOTS; i++) {
        uint32_t seq;
        PY25Q16_ReadBuffer(LOG_BASE + (uint32_t)i * LOG_SLOT, &seq, sizeof(seq));
        if (seq == 0xFFFFFFFFu || (seq % LOG_SLOTS) != i)
            continue;
        gLogCount++;
        if (!any || seq > gLogSeq) { gLogSeq = seq; any = true; }
    }
    cfgLoad();
    g.lvl = gCfg.lvl; g.tw = gCfg.tw;
    g.ssid = gCfg.ssid; g.path = gCfg.path;
    g.sym[0] = gCfg.sym[0]; g.sym[1] = gCfg.sym[1];
    g.hemi = gCfg.hemi;
    memcpy(g.call, gCfg.call, CALL_MAX); g.callLen = gCfg.call_len;
    memcpy(g.pos, gCfg.pos, POS_DIGITS);
    applyLivePosition();
    build();
}

uint16_t APRS_LogCount(void) { return gLogCount; }

void APRS_Log(char dir, const uint8_t *f, uint16_t n)
{
    log_rec_t *const rp = &gRec;
    #define r (*rp)
    if (n < 16)
        return;
    memset(&r, 0xFF, sizeof(r));
    uint16_t k = 0;
    while (k < n && k < LOG_FRAME && (k < 16 || f[k] != 0))
        k++;
    r.seq = gLogCount ? gLogSeq + 1u : 0u;
    r.utc = K10_Clock_Valid() ? K10_Clock_Utc() : 0;
    memset(r.call, 0, sizeof(r.call));
    addr_text(f + 7, r.call);
    r.dir = dir == 'T' ? (uint8_t)'T' : 0u;
    memcpy(r.frame, f, k);
    r.frame[k] = 0;
    const uint16_t slot = (uint16_t)(r.seq % LOG_SLOTS);
    if ((slot % (4096u / LOG_SLOT)) == 0) {
        PY25Q16_SectorErasePhysical(LOG_BASE + (uint32_t)slot * LOG_SLOT);
        if (gLogCount > LOG_SLOTS - 4096u / LOG_SLOT)
            gLogCount = LOG_SLOTS - 4096u / LOG_SLOT;
    }
    PY25Q16_WriteBufferPhysical(LOG_BASE + (uint32_t)slot * LOG_SLOT, &r, sizeof(r));
    gLogSeq = r.seq;
    if (gLogCount < LOG_SLOTS) gLogCount++;
    #undef r
}

static bool log_get(uint16_t i, log_rec_t *r, uint16_t *len)
{
    if (i >= gLogCount || i > gLogSeq)
        return false;
    const uint32_t seq = gLogSeq - i;
    PY25Q16_ReadBuffer(LOG_BASE + (seq % LOG_SLOTS) * LOG_SLOT, r, sizeof(*r));
    if (r->seq != seq)
        return false;
    uint16_t nn = 0;
    while (nn < LOG_FRAME && r->frame[nn] != 0)
        nn++;
    *len = nn;
    return nn >= 16;
}

/* ------------------------------------------------------- config load/save */

static void cfgLoad(void)
{
    memset(&gCfg, 0xFF, sizeof(gCfg));
    PY25Q16_ReadBuffer(APRS_CFG_ADDR, &gCfg, sizeof(gCfg));
    if (gCfg.magic != APRS_CFG_MAGIC ||
        gCfg.lvl < LVL_MIN || gCfg.lvl > LVL_MAX ||
        gCfg.tw < -4 || gCfg.tw > 8 ||
        gCfg.iv > 5u ||
        gCfg.call_len > CALL_MAX ||
        gCfg.ssid > 15u ||
        gCfg.path > PATH_MAX) {
        /* factory defaults */
        gCfg.magic = APRS_CFG_MAGIC;
        gCfg.lvl = LVL_DEF;
        gCfg.tw = 0;
        gCfg.iv = 0;
        gCfg.call_len = 0;
        gCfg.ssid = 7;
        gCfg.path = 0;
        gCfg.sym[0] = '/';
        gCfg.sym[1] = '[';
        gCfg.hemi = 0;
        memset(gCfg.pos, 0, sizeof(gCfg.pos));
    }
}

static void cfgSave(void)
{
    PY25Q16_SectorErasePhysical(APRS_CFG_ADDR);
    PY25Q16_WriteBufferPhysical(APRS_CFG_ADDR, &gCfg, sizeof(gCfg));
}

/* ------------------------------------------------------------------ parse */
/* microdegrees, north / east positive */
static bool parse_plain(const char *s, int32_t *lat, int32_t *lon)
{
    for (int i = 0; i < 8; i++) if (!s[i]) return false;
    if (s[4] != '.' || (s[7] != 'N' && s[7] != 'S')) return false;
    if (s[14] != '.' || (s[17] != 'E' && s[17] != 'W')) return false;
    char t[19];
    memcpy(t, s, 18); t[18] = 0;
    for (int i = 0; i < 18; i++) if (t[i] == ' ') t[i] = '0';
    #define D(c) ((c) - '0')
    const int32_t la = (D(t[0]) * 10 + D(t[1])) * 1000000 +
        ((D(t[2]) * 1000 + D(t[3]) * 100 + D(t[5]) * 10 + D(t[6])) * 10000) / 60;
    const int32_t lo = (D(t[9]) * 100 + D(t[10]) * 10 + D(t[11])) * 1000000 +
        ((D(t[12]) * 1000 + D(t[13]) * 100 + D(t[15]) * 10 + D(t[16])) * 10000) / 60;
    #undef D
    *lat = t[7] == 'S' ? -la : la;
    *lon = t[17] == 'W' ? -lo : lo;
    return true;
}

static bool parse_compressed(const char *s, int32_t *lat, int32_t *lon)
{
    uint32_t y = 0, x = 0;
    for (int i = 1; i <= 4; i++) {
        if (s[i] < '!' || s[i] > '{' || s[i + 4] < '!' || s[i + 4] > '{') return false;
        y = y * 91 + (uint32_t)(s[i] - 33);
        x = x * 91 + (uint32_t)(s[i + 4] - 33);
    }
    const int32_t ly = (int32_t)(y / 380926u) * 1000000 + (int32_t)((y % 380926u) * 10000u / 380926u) * 100;
    const int32_t lx = (int32_t)(x / 190463u) * 1000000 + (int32_t)((x % 190463u) * 10000u / 190463u) * 100;
    *lat = 90000000 - ly;
    *lon = -180000000 + lx;
    return true;
}

static bool parse_mice(const uint8_t *dst, const char *info, uint16_t n, int32_t *lat, int32_t *lon)
{
    uint8_t d[6];
    for (int i = 0; i < 6; i++) {
        const char c = (char)(dst[i] >> 1);
        if (c >= '0' && c <= '9')      d[i] = (uint8_t)(c - '0');
        else if (c >= 'A' && c <= 'J') d[i] = (uint8_t)(c - 'A');
        else if (c >= 'P' && c <= 'Y') d[i] = (uint8_t)(c - 'P');
        else if (c == 'K' || c == 'L' || c == 'Z' || c == ' ') d[i] = 0;
        else return false;
    }
    const bool north = (char)(dst[3] >> 1) >= 'P';
    const bool lon100 = (char)(dst[4] >> 1) >= 'P';
    const bool west = (char)(dst[5] >> 1) >= 'P';
    const int32_t la = (d[0] * 10 + d[1]) * 1000000 +
        ((d[2] * 1000 + d[3] * 100 + d[4] * 10 + d[5]) * 10000) / 60;
    if (n < 4) return false;
    int deg = (uint8_t)info[1] - 28;
    if (lon100) deg += 100;
    if (deg >= 180 && deg <= 189) deg -= 80;
    else if (deg >= 190 && deg <= 199) deg -= 190;
    int min = (uint8_t)info[2] - 28;
    if (min >= 60) min -= 60;
    const int hun = (uint8_t)info[3] - 28;
    const int32_t lo = deg * 1000000 + ((min * 100 + hun) * 10000) / 60;
    *lat = north ? la : -la;
    *lon = west ? -lo : lo;
    return true;
}

static bool decode_pos(const uint8_t *f, uint16_t n, int32_t *lat, int32_t *lon)
{
    uint16_t p = 14;
    if (!(f[13] & 1)) {
        while (p + 7 <= n) { const bool last = f[p + 6] & 1; p += 7; if (last) break; }
    }
    p += 2;
    if (p >= n) return false;
    const char *info = (const char *)f + p;
    const uint16_t ilen = (uint16_t)(n - p);
    const char *pos = 0;
    switch (info[0]) {
        case '!': case '=': pos = info + 1; break;
        case '/': case '@': if (ilen > 8) pos = info + 8; break;
        case ';':           if (ilen > 18) pos = info + 18; break;
        case '`': case '\\': return parse_mice(f, info, ilen, lat, lon);
        default:  return false;
    }
    if (!pos || (uint16_t)(pos - info) + 10 > ilen)
        return false;
    if (pos[0] >= '0' && pos[0] <= '9')
        return (uint16_t)(pos - info) + 19 <= ilen && parse_plain(pos, lat, lon);
    return parse_compressed(pos, lat, lon);
}

/* --------------------------------------------------------------- distance */
static uint32_t isqrt(uint32_t v)
{
    uint32_t r = 0, b = 1u << 30;
    while (b > v) b >>= 2;
    while (b) { if (v >= r + b) { v -= r + b; r = (r >> 1) + b; } else r >>= 1; b >>= 2; }
    return r;
}

static int32_t cos_q15(int32_t lat_ude)
{
    if (lat_ude < 0) lat_ude = -lat_ude;
    const int32_t hi = (lat_ude / 1000) * 572;
    const int32_t x = hi / 1000 + ((hi % 1000) * 1000 + (lat_ude % 1000) * 572) / 1000000;
    const int32_t x2 = (x * x) >> 15;
    const int32_t x4 = (x2 * x2) >> 15;
    int32_t c = 32768 - x2 / 2 + x4 / 24 - ((x4 * x2) >> 15) / 720;
    return c < 0 ? 0 : c;
}

static void dist_bear(int32_t la1, int32_t lo1, int32_t la2, int32_t lo2, uint32_t *m, uint16_t *deg)
{
    const int32_t dy = (la2 - la1) / 100;
    int32_t dlo = lo2 - lo1;
    if (dlo > 180000000) dlo -= 360000000;
    if (dlo < -180000000) dlo += 360000000;
    const int32_t c = cos_q15((la1 + la2) / 2);
    const int32_t q = dlo / 100, aq = q < 0 ? -q : q;
    const int32_t lo = (aq & 0x7FFF) * c;
    const int32_t dx = q < 0 ? -((aq >> 15) * c + ((lo + 0x7FFF) >> 15)) : (aq >> 15) * c + (lo >> 15);
    const uint32_t ax = (uint32_t)(dx < 0 ? -dx : dx), ay = (uint32_t)(dy < 0 ? -dy : dy);
    uint32_t d4;
    if (ax < 46000u && ay < 46000u) d4 = isqrt(ax * ax + ay * ay);
    else d4 = isqrt((ax / 16) * (ax / 16) + (ay / 16) * (ay / 16)) * 16;
    *m = d4 * 11u + d4 * 1195u / 10000u;
    const uint32_t t = ax <= ay ? (ay ? ax * 1000u / ay : 0) : (ax ? ay * 1000u / ax : 0);
    const uint32_t corr = 156u * t / 10000u * (1000u - t) / 100u;
    const uint32_t big = ax <= ay ? ay : ax, sml = ax <= ay ? ax : ay;
    const uint32_t lin = big ? t * 45u + (sml * 1000u - t * big) * 45u / big : 0;
    const uint32_t a = ax <= ay ? lin + corr : 90000u - lin - corr;
    const uint32_t b = a / 1000u;
    if (dx >= 0 && dy >= 0)      *deg = (uint16_t)b;
    else if (dx >= 0 && dy < 0)  *deg = (uint16_t)(180u - b);
    else if (dx < 0 && dy < 0)   *deg = (uint16_t)(180u + b);
    else                         *deg = (uint16_t)((360u - b) % 360u);
}

static void dist_text(int32_t la, int32_t lo, char *dist)
{
    static const char *const cp[8] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
    int32_t ola, olo;
    dist[0] = 0;
    if (!K10_GPS_Pos(&ola, &olo) && !K10_GPS_PhonePos(&ola, &olo))
        return;
    uint32_t m; uint16_t deg;
    dist_bear(ola, olo, la, lo, &m, &deg);
    const char *c = cp[((deg + 22u) / 45u) % 8u];
    if (m < 1000u)          sprintf(dist, "%s%um", c, (unsigned)m);
    else if (m < 100000u)   sprintf(dist, "%s%u.%ukm", c, (unsigned)(m / 1000u), (unsigned)(m / 100u % 10u));
    else                    sprintf(dist, "%s%ukm", c, (unsigned)(m / 1000u));
}

/* ------------------------------------------- last two stations (main screen) */
static struct { bool seeded; uint8_t n; char call[2][12]; int32_t la[2], lo[2]; } gLast;

static void last_take(const char *call, int32_t la, int32_t lo)
{
    if (!gLast.n || strcmp(call, gLast.call[0]) != 0) {
        memcpy(gLast.call[1], gLast.call[0], 12);
        gLast.la[1] = gLast.la[0]; gLast.lo[1] = gLast.lo[0];
        if (gLast.n < 2) gLast.n++;
    }
    strcpy(gLast.call[0], call);
    gLast.la[0] = la; gLast.lo[0] = lo;
}

bool APRS_LastRow(uint8_t k, char *call, char *dist)
{
    if (!gLast.seeded) {
        log_rec_t *const rp = &gRec;
        #define r (*rp)
        gLast.seeded = true;
        uint16_t n;
        for (uint16_t i = 0; i < gLogCount && gLast.n < 2u && i < 64u; i++) {
            int32_t la, lo;
            if (!log_get(i, &r, &n))
                break;
            if (r.dir == 'T' || !decode_pos(r.frame, n, &la, &lo) ||
                (gLast.n && strcmp(r.call, gLast.call[0]) == 0))
                continue;
            memcpy(gLast.call[gLast.n], r.call, 11); gLast.call[gLast.n][11] = 0;
            gLast.la[gLast.n] = la; gLast.lo[gLast.n] = lo;
            gLast.n++;
        }
        #undef r
    }
    if (k >= gLast.n)
        return false;
    strcpy(call, gLast.call[k]);
    dist_text(gLast.la[k], gLast.lo[k], dist);
    return true;
}

/* ---------------------------------------------------------------------- RX */
void APRS_Service10ms(void)
{
    if (gView == 1 && gViewAge && --gViewAge == 0)
        gView = 0;
    const uint16_t n = ARX_Pending();
    if (!n)
        return;
    const uint8_t *f = ARX_Frame();
    if (n >= 18u) {
        const uint16_t len = (uint16_t)(n - 2u);
        UART_K10_ForwardAprs(f, len);
        APRS_Log('R', f, len);
        int32_t la, lo;
        if (decode_pos(f, len, &la, &lo)) {
            char c[12];
            addr_text(f + 7, c);
            last_take(c, la, lo);
        }
        gUpdateDisplay = true;
        if (gScreenToDisplay == DISPLAY_MAIN) {
            gView = 1;
            gViewAge = 1000;
        }
    }
    ARX_Release();
}

/* -------------------------------------------------------- app services */
void APRS_SetOneshot(bool on) { gOneshot = on; }

bool APRS_ViewPending(void) { return gView == 1; }

void APRS_ViewStart(bool popup)
{
    gView = popup ? 2 : 0;
}

void APRS_ViewDone(void)
{
    gView = 0;
}

/* Position the TX beacon should use (per menu APRSPs source).
 * Returns true when a position is available; writes centi-arcseconds (360000/degree). */
bool APRS_Position(int32_t *lat_cas, int32_t *lon_cas)
{
#ifdef ENABLE_K10
    int32_t la, lo;
    const bool ok = gSetting_k10_aprs_pos == APRS_POS_GNSS ? K10_GPS_Pos(&la, &lo)
                  : gSetting_k10_aprs_pos == APRS_POS_BT   ? K10_GPS_PhonePos(&la, &lo)
                  : false;
    if (!ok) {
        if (gSetting_k10_aprs_pos == APRS_POS_FIX) {
            APRS_PositionGet(lat_cas, lon_cas);
            return true;
        }
        return false;
    }
    *lat_cas = la / 25 * 9 + (la % 25) * 9 / 25;      /* x 0.36 without overflow */
    *lon_cas = lo / 25 * 9 + (lo % 25) * 9 / 25;
    return true;
#else
    (void)lat_cas;
    (void)lon_cas;
    return false;
#endif
}

bool APRS_IsEnabled(void)
{
#ifdef ENABLE_K10
    return true;
#else
    return false;
#endif
}

/* SysTick cycle counter at 48 MHz; one bit = 40000 cycles at 1200 baud. */
#define SYST_LOAD   (*(volatile uint32_t *)0xE000E014u)
#define SYST_VAL    (*(volatile uint32_t *)0xE000E018u)
#define CYC_PER_BIT (48000000u / 1200u)

static void clkStart(void){ g.tPrev = SYST_VAL; g.tCyc = 0; }
static uint32_t clkCyc(void){
    uint32_t v = SYST_VAL;
    g.tCyc += (v <= g.tPrev) ? g.tPrev - v : g.tPrev + (SYST_LOAD + 1u - v);
    g.tPrev = v;
    return g.tCyc;
}

static uint8_t *putCoord(uint8_t *o, const uint8_t *d, uint8_t n, char h)
{
    for (uint8_t i = 0; i < n; i++) { if (i == n - 2u) *o++ = '.'; *o++ = (uint8_t)('0' + d[i]); }
    *o++ = (uint8_t)h;
    return o;
}

static bool __attribute__((unused)) posOk(const uint8_t *d)
{
    uint8_t la = (uint8_t)(d[0] * 10u + d[1]), lam = (uint8_t)(d[2] * 10u + d[3]);
    uint8_t lom = (uint8_t)(d[9] * 10u + d[10]);
    uint16_t lo = (uint16_t)(d[6] * 100u + d[7] * 10u + d[8]);
    for (uint8_t i = 0; i < POS_DIGITS; i++) if (d[i] > 9u) return false;
    if (la > 90u || lam > 59u || lo > 180u || lom > 59u) return false;
    if (la == 90u && (lam | d[4] | d[5])) return false;
    if (lo == 180u && (lom | d[11] | d[12])) return false;
    return true;
}

static void coordDigits(uint8_t *d, uint32_t cas, bool longitude)
{
    uint32_t units = (cas + 30u) / 60u;
    uint32_t degrees = units / 6000u, minutes = units % 6000u;
    if (longitude) {
        d[0] = (uint8_t)(degrees / 100u);
        d[1] = (uint8_t)((degrees / 10u) % 10u);
        d[2] = (uint8_t)(degrees % 10u);
        d += 3;
    } else {
        d[0] = (uint8_t)(degrees / 10u);
        d[1] = (uint8_t)(degrees % 10u);
        d += 2;
    }
    d[0] = (uint8_t)(minutes / 1000u);
    d[1] = (uint8_t)((minutes / 100u) % 10u);
    d[2] = (uint8_t)((minutes / 10u) % 10u);
    d[3] = (uint8_t)(minutes % 10u);
}

static void applyLivePosition(void)
{
    int32_t lat_cas, lon_cas;
    if (!APRS_Position(&lat_cas, &lon_cas))
        return;
    uint32_t la = lat_cas < 0 ? (uint32_t)(-lat_cas) : (uint32_t)lat_cas;
    uint32_t lo = lon_cas < 0 ? (uint32_t)(-lon_cas) : (uint32_t)lon_cas;
    coordDigits(g.pos, la, false);
    coordDigits(g.pos + LAT_DIGITS, lo, true);
    g.hemi = (uint8_t)((lat_cas < 0 ? 1u : 0u) | (lon_cas < 0 ? 2u : 0u));
}

/* ---- the frame: dest, source (profile/boot callsign + SSID), path, UI, info, FCS ---- */
static void build(void)
{
    uint8_t *f = g.frm;
    uint8_t k = 0;
    char call[12];
    uint8_t n = g.callLen;

    if (n == 0) {
        /* fall back to the boot-message callsign */
        uint8_t raw[12];
        PY25Q16_ReadBuffer(SETTINGS_BOOT_MESSAGE_LINE1_ADDR, raw, sizeof(raw));
        n = 0;
        for (uint8_t i = 0; i < sizeof(raw) && n < CALL_MAX; i++) {
            char c = raw[i];
            if (c == '\0' || (uint8_t)c == 0xFFu) break;
            if (c >= 'a' && c <= 'z') c -= 32;
            if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '/')
                call[n++] = c;
        }
        call[n] = '\0';
    } else {
        memcpy(call, g.call, n);
        call[n] = '\0';
    }
    if (n == 0 || n > CALL_MAX) { g.flen = 0; return; }
    for (uint8_t i = 0; i < n; i++)
        if (!((call[i] >= 'A' && call[i] <= 'Z') || (call[i] >= '0' && call[i] <= '9'))) { g.flen = 0; return; }

    /* destination: "APZK5", shifted per AX.25 */
    static const char dest_call[6] = "APZK5";
    for (uint8_t i = 0; i < 6; i++) {
        char c = i < 5 ? dest_call[i] : ' ';
        f[k++] = (uint8_t)(c << 1);
    }
    f[k++] = (uint8_t)(0x60u | (0 << 1));   /* dest SSID = 0 */

    /* source */
    for (uint8_t i = 0; i < 6; i++)
        f[k++] = (uint8_t)((i < n ? call[i] : ' ') << 1);
    f[k++] = (uint8_t)(0x60u | (gCfg.ssid << 1) | (gCfg.path ? 0u : 1u));

    /* path: 0 = DIRECT (none), 1 = WIDE1-1, 2 = WIDE2-1, 3 = ARISS */
    uint8_t hops = 0, at = 0;
    const uint8_t path_table[PATH_MAX][7] = {
        { 0xD6u,0x4Eu,0x4Cu,0x4Eu,0x48u,0x50u,0x60u }, /* WIDE1-1 */
        { 0xD6u,0x4Eu,0x4Cu,0x4Eu,0x48u,0x50u,0x61u }, /* WIDE2-1 */
        { 0x82u,0x42u,0x94u,0x48u,0x50u,0x40u,0x62u }  /* ARISS */
    };
    if (gCfg.path == PATH_ARISS) { hops = 1u; at = PATH_HOPS * 7u; }          /* ARISS */
    else if (gCfg.path > 0u) { hops = 1u; at = (gCfg.path - 1u) * 7u; }       /* WIDE1-1 or WIDE2-1 */
    k = (uint8_t)(14u + hops * 7u);
    if (hops) { memcpy(f + 14, path_table[at / 7u], (uint8_t)(k - 14u)); f[k - 1] |= 1u; }

    f[k++] = 0x03; f[k++] = 0xF0;   /* UI frame, PID 0xF0 */

    /* info: position + symbol (no comment stored in resident config) */
    f[k++] = '!';
    k = (uint8_t)(putCoord(f + k, g.pos, LAT_DIGITS, (g.hemi & 1u) ? 'S' : 'N') - f);
    f[k++] = g.sym[0];
    k = (uint8_t)(putCoord(f + k, g.pos + LAT_DIGITS, POS_DIGITS - LAT_DIGITS,
                             (g.hemi & 2u) ? 'W' : 'E') - f);
    f[k++] = g.sym[1];

    /* FCS: CRC-16/X.25 over everything so far */
    uint16_t c = 0xFFFFu;
    for (uint8_t i = 0; i < k; i++) {
        c ^= f[i];
        for (uint8_t b = 0; b < 8u; b++)
            c = (c & 1u) ? (uint16_t)((c >> 1) ^ 0x8408u) : (uint16_t)(c >> 1);
    }
    c ^= 0xFFFFu;
    f[k++] = (uint8_t)c; f[k++] = (uint8_t)(c >> 8);
    g.flen = k;
}

/* ---- AFSK: mark = 1200 Hz, space = 2200 Hz, NRZI, one bit per CYC_PER_BIT ---- */
static void setTone(void)
{
    uint32_t v = g.lvl;
    if (g.space) { v = (v * (uint32_t)(8 + g.tw)) >> 3; if (v > LVL_MAX) v = LVL_MAX; }
    BK4819_WriteRegister(BK4819_REG_71, (uint16_t)(g.space ? F_SPACE : F_MARK));
    BK4819_WriteRegister(BK4819_REG_70, (uint16_t)(0x8000u | (v << 8)));
}

static void sendBit(uint8_t b)
{
    while ((int32_t)(clkCyc() - g.next) < 0) {}
    if (!b) { g.space ^= 1u; setTone(); }
    g.next += CYC_PER_BIT;
}

static void sendByte(uint8_t v, bool stuff)
{
    for (uint8_t i = 0; i < 8u; i++) {
        uint8_t b = (uint8_t)(v & 1u);
        v >>= 1;
        sendBit(b);
        if (stuff) {
            if (!b) g.ones = 0;
            else if (++g.ones == 5u) { sendBit(0); g.ones = 0; }
        }
    }
}

/* ---- one frame on the air ---- */
static void send(void)
{
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, false);
    RADIO_SetTxParameters();
    BK4819_WriteRegister(BK4819_REG_51, 0);   /* no CTCSS/DCS under the AFSK */
    BK4819_TransmitTone(false, 1200);          /* tone path on, mic off */
    BK4819_ExitTxMute();

    g.space = 0;
    setTone();
    clkStart();
    g.next = CYC_PER_BIT;

    for (uint8_t i = 0; i < TXDELAY_FLAGS; i++) sendByte(0x7Eu, false);
    g.ones = 0;
    for (uint8_t i = 0; i < g.flen; i++) sendByte(g.frm[i], true);
    for (uint8_t i = 0; i < TAIL_FLAGS; i++) sendByte(0x7Eu, false);
    while ((int32_t)(clkCyc() - g.next) < 0) {}   /* last bit plays out */

    BK4819_EnterTxMute();
    BK4819_ToggleGpioOut(BK4819_GPIO1_PIN29_PA_ENABLE, false);
    RADIO_SetupRegisters(true);                 /* back to RX */

    if (g.sent < 9999u) g.sent++;
    g.status = ST_IDLE;

    /* log the sent frame (without FCS) */
    if (g.flen > 2u)
        APRS_Log('T', g.frm, (uint16_t)(g.flen - 2u));
}

/* ---- public API ----------------------------------------------------- */
void APRS_SendOneshot(void)
{
    if (!APRS_IsEnabled()) return;
    if (g.status != ST_IDLE) return;
    if (g.flen == 0) { applyLivePosition(); build(); }
    if (g.flen == 0) return;
    g.status = ST_TX;
    send();
    g.status = ST_IDLE;
}

uint8_t APRS_BeaconIntervalGet(void) { return gCfg.iv; }
void  APRS_BeaconIntervalSet(uint8_t iv) { gCfg.iv = iv > 5u ? 0u : iv; cfgSave(); }

uint8_t APRS_ToneLevelGet(void) { return gCfg.lvl; }
void  APRS_ToneLevelSet(uint8_t lvl)
{
    if (lvl < LVL_MIN || lvl > LVL_MAX) return;
    gCfg.lvl = lvl; cfgSave();
}

int8_t  APRS_TwistGet(void)       { return gCfg.tw; }
void    APRS_TwistSet(int8_t tw)
{
    if (tw < -4 || tw > 8) return;
    gCfg.tw = tw; cfgSave();
}

/* Callsign: up to CALL_MAX (5) chars, null-terminated in call[]. */
uint8_t APRS_CallLenGet(void)       { return gCfg.call_len; }
void    APRS_CallGet(char *out)
{
    uint8_t len = gCfg.call_len;
    if (len > CALL_MAX) len = CALL_MAX;
    memcpy(out, gCfg.call, len);
    out[len] = '\0';
}
void    APRS_CallSet(const char *call, uint8_t len)
{
    if (len > CALL_MAX) len = CALL_MAX;
    gCfg.call_len = len;
    memset(gCfg.call, 0, sizeof(gCfg.call));
    memcpy(gCfg.call, call, len);
    gCfg.call[len] = '\0';
    cfgSave();
}

uint8_t APRS_SsidGet(void)          { return gCfg.ssid; }
void    APRS_SsidSet(uint8_t ssid)
{
    if (ssid > 15u) return;
    gCfg.ssid = ssid; cfgSave();
}

uint8_t APRS_PathGet(void)          { return gCfg.path; }
void    APRS_PathSet(uint8_t path)
{
    if (path > PATH_MAX) return;
    gCfg.path = path; cfgSave();
}

void    APRS_SymGet(uint8_t *sym)
{
    sym[0] = gCfg.sym[0];
    sym[1] = gCfg.sym[1];
}

void    APRS_SymSet(uint8_t a, uint8_t b)
{
    gCfg.sym[0] = a;
    gCfg.sym[1] = b;
    cfgSave();
}

/* Position in centi-arcseconds (360000/degree). Stores raw digits into
 * gCfg.pos (13 digits: DDMMhh DDDMMhh) and hemisphere into gCfg.hemi. */
bool    APRS_PositionSet(int32_t lat_cas, int32_t lon_cas)
{
    if (lat_cas < -90000000ll || lat_cas >  90000000ll ||
        lon_cas < -180000000ll || lon_cas > 180000000ll)
        return false;
    const uint32_t la = lat_cas < 0 ? (uint32_t)(-lat_cas) : (uint32_t)lat_cas;
    const uint32_t lo = lon_cas < 0 ? (uint32_t)(-lon_cas) : (uint32_t)lon_cas;
    coordDigits(gCfg.pos,     la, false);
    coordDigits(gCfg.pos + LAT_DIGITS, lo, true);
    gCfg.hemi = (uint8_t)((lat_cas < 0 ? 1u : 0u) | (lon_cas < 0 ? 2u : 0u));
    cfgSave();
    return true;
}

void  APRS_PositionGet(int32_t *lat_cas, int32_t *lon_cas)
{
    if (lat_cas) {
        int32_t la = gCfg.pos[0] * 10u + gCfg.pos[1];   /* DD */
        la = (la * 60u + gCfg.pos[2] * 1000u + gCfg.pos[3] * 100u
                  + gCfg.pos[4] * 10u + gCfg.pos[5]) * 100u;   /* DDMMhh x 100 */
        *lat_cas = (gCfg.hemi & 1u) ? -la : la;
    }
    if (lon_cas) {
        int32_t lo = gCfg.pos[6] * 100u + gCfg.pos[7] * 10u + gCfg.pos[8];   /* DDD */
        lo = (lo * 60u + gCfg.pos[9] * 1000u + gCfg.pos[10] * 100u
                  + gCfg.pos[11] * 10u + gCfg.pos[12]) * 100u;
        *lon_cas = (gCfg.hemi & 2u) ? -lo : lo;
    }
}

static uint16_t gBeaconTick;  /* 500 ms ticks since the last beacon frame */

void APRS_Service500ms(void)
{
    if (!APRS_IsEnabled()) return;
    if (gCfg.iv == 0) { gBeaconTick = 0; return; }
    if (g.status != ST_IDLE) return;
    if (++gBeaconTick >= (uint16_t)IV_MIN[gCfg.iv] * 120u) {  /* 120 x 500 ms = 60 s per index */
        gBeaconTick = 0;
        applyLivePosition();
        build();
        if (g.flen > 0)
            send();
    }
}



