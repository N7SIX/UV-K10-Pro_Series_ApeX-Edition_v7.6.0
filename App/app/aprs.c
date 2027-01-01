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
 * UV-K10 Pro resident APRS transmitter, see app/aprs.h.
 *
 * The frame is built from the settings at each transmission (never cached),
 * sent as Bell-202 AFSK through the BK4819 tone generator, and logged through
 * K10_APRS_Log(). It reuses the existing GNSS fix (K10_GPS_*), the boot-message
 * callsign and the TX VFO: no driver of its own.
 */

#include <string.h>
#include "app/aprs.h"
#include "app/chFrScanner.h"
#include "app/k10_aprs.h"
#include "app/k10_gps.h"
#include "driver/bk4819.h"
#include "driver/gpio.h"
#include "driver/k10_ble.h"
#include "driver/py25q16.h"
#include "frequencies.h"
#include "functions.h"
#include "helper/battery.h"
#include "misc.h"
#include "radio.h"
#include "settings.h"

/* ----------------------------------------------------------------- config */
/* Settings in the K10 data sector: 0x0E0000-0x0E003A, clear of the time zone
 * (0x0E0F00) and Si4732 (0x0E0F10) records in the same sector. PY25Q16_WriteBuffer
 * rewrites the sector around them and skips the erase when no bit needs to go
 * back to 1. Erased flash = factory defaults. */
#define APRS_CFG_ADDR   0x0E0000u
#define APRS_CFG_MAGIC  0x58545352u   /* "RTSX" */
_Static_assert(sizeof(aprs_cfg_t) <= 0xF00u, "APRS settings must stay below the time zone record");

#define LVL_MIN     10u
#define LVL_MAX     127u
#define LVL_DEF     66u               /* BK4819_TransmitTone's tone gain */
#define TW_MIN      (-4)              /* 2200 Hz gain x 0.5 */
#define TW_MAX      8                 /* 2200 Hz gain x 2 */
#define IV_MAX      5u
#define PATH_ARISS  3u
#define POS_DIGITS  APRS_POS_DIGITS
#define LAT_DIGITS  6u

aprs_cfg_t gCfg;

static const uint8_t IV_MIN[] = {0u, 1u, 5u, 15u, 30u, 60u};

static void cfgLoad(void)
{
    PY25Q16_ReadBuffer(APRS_CFG_ADDR, &gCfg, sizeof(gCfg));
    bool ok = gCfg.magic == APRS_CFG_MAGIC &&
              gCfg.lvl >= LVL_MIN && gCfg.lvl <= LVL_MAX &&
              gCfg.tw >= TW_MIN && gCfg.tw <= TW_MAX &&
              gCfg.iv <= IV_MAX &&
              gCfg.call_len <= CALL_MAX &&
              gCfg.ssid <= 15u &&
              gCfg.path <= PATH_ARISS &&
              gCfg.hemi <= 3u &&
              gCfg.cmt_len <= APRS_COMMENT_MAX;
    for (uint8_t i = 0; ok && i < POS_DIGITS; i++)
        ok = gCfg.pos[i] <= 9u;
    if (!ok) {
        memset(&gCfg, 0, sizeof(gCfg));
        gCfg.magic = APRS_CFG_MAGIC;
        gCfg.lvl = LVL_DEF;
        gCfg.ssid = 7;                  /* -7: walkie-talkie */
        gCfg.sym[0] = '/';
        gCfg.sym[1] = '[';              /* person */
    }
}

static void cfgSave(void)
{
    PY25Q16_WriteBuffer(APRS_CFG_ADDR, &gCfg, sizeof(gCfg), false);
}

void APRS_Init(void)
{
    cfgLoad();
}

void APRS_SaveConfig(void) { cfgSave(); }

/* ------------------------------------------------------------ setters */
uint8_t APRS_BeaconIntervalGet(void) { return gCfg.iv; }
void    APRS_BeaconIntervalSet(uint8_t iv)
{
    if (iv > IV_MAX) return;
    gCfg.iv = iv; cfgSave();
}

uint8_t APRS_ToneLevelGet(void) { return gCfg.lvl; }
void    APRS_ToneLevelSet(uint8_t lvl)
{
    if (lvl < LVL_MIN || lvl > LVL_MAX) return;
    gCfg.lvl = lvl; cfgSave();
}

int8_t  APRS_TwistGet(void) { return gCfg.tw; }
void    APRS_TwistSet(int8_t tw)
{
    if (tw < TW_MIN || tw > TW_MAX) return;
    gCfg.tw = tw; cfgSave();
}

uint8_t APRS_SsidGet(void) { return gCfg.ssid; }
void    APRS_SsidSet(uint8_t ssid)
{
    if (ssid > 15u) return;
    gCfg.ssid = ssid; cfgSave();
}

uint8_t APRS_PathGet(void) { return gCfg.path; }
void    APRS_PathSet(uint8_t path)
{
    if (path > PATH_ARISS) return;
    gCfg.path = path; cfgSave();
}

void APRS_SymGet(uint8_t *sym)
{
    sym[0] = gCfg.sym[0];
    sym[1] = gCfg.sym[1];
}

void APRS_SymSet(uint8_t a, uint8_t b)
{
    if (a <= ' ' || a > '~' || b <= ' ' || b > '~') return;
    gCfg.sym[0] = a;
    gCfg.sym[1] = b;
    cfgSave();
}

/* ---------------------------------------------------------- callsign */
static char callChar(char c)    /* upper-case letter or digit, else 0 */
{
    if (c >= 'a' && c <= 'z') c -= 32;
    return ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) ? c : 0;
}

uint8_t APRS_CallLenGet(void) { return gCfg.call_len; }

void APRS_CallGet(char *out)
{
    memcpy(out, gCfg.call, gCfg.call_len);
    out[gCfg.call_len] = '\0';
}

bool APRS_CallSet(const char *call, uint8_t len)
{
    char c[CALL_MAX];
    if (len > CALL_MAX || (len && len < 3u))
        return false;
    for (uint8_t i = 0; i < len; i++)
        if (!(c[i] = callChar(call[i])))
            return false;
    memset(gCfg.call, 0, sizeof(gCfg.call));
    memcpy(gCfg.call, c, len);
    gCfg.call_len = len;
    cfgSave();
    return true;
}

uint8_t APRS_CallEffective(char *out)
{
    uint8_t n = gCfg.call_len;
    if (n) {
        memcpy(out, gCfg.call, n);
    } else {
        /* no stored callsign: the boot message's first word (CALL + 1 to see an overlong one) */
        char raw[CALL_MAX + 1u];
        PY25Q16_ReadBuffer(SETTINGS_BOOT_MESSAGE_LINE1_ADDR, raw, sizeof(raw));
        while (n < sizeof(raw) && (out[n] = callChar(raw[n])))
            n++;
        if (n < 3u || n > CALL_MAX)
            n = 0;
    }
    out[n] = '\0';
    return n;
}

/* ----------------------------------------------------------- comment */
uint8_t APRS_CommentLenGet(void) { return gCfg.cmt_len; }

void APRS_CommentGet(char *out, uint8_t size)
{
    const uint8_t n = gCfg.cmt_len < size ? gCfg.cmt_len : (uint8_t)(size - 1u);
    memcpy(out, gCfg.cmt, n);
    out[n] = '\0';
}

void APRS_CommentSet(const char *cmt, uint8_t len)
{
    uint8_t n = 0;
    for (uint8_t i = 0; i < len && n < APRS_COMMENT_MAX; i++)
        if (cmt[i] >= ' ' && cmt[i] < '~' && cmt[i] != '|')
            gCfg.cmt[n++] = cmt[i];
    memset(gCfg.cmt + n, 0, sizeof(gCfg.cmt) - n);
    gCfg.cmt_len = n;
    cfgSave();
}

/* ---------------------------------------------------------- position */
/* Digits DDMMhh / DDDMMhh from centi-arcseconds (360000 per degree): 100 units
 * per arc-minute, 6000 per degree, 60 centi-arcseconds per unit. */
static void putDec(uint8_t *d, uint32_t v, uint8_t n)   /* v as n decimal digits */
{
    while (n--) {
        d[n] = (uint8_t)(v % 10u);
        v /= 10u;
    }
}

static void __attribute__((noinline)) coordDigits(uint8_t *d, uint32_t cas, bool longitude)
{
    const uint32_t units = (cas + 30u) / 60u;
    const uint8_t degDigits = longitude ? 3u : 2u;
    putDec(d, units / 6000u, degDigits);
    putDec(d + degDigits, units % 6000u, 4);
}

/* A GNSS / phone position (microdegrees) as digits and hemisphere bits. */
static void udeDigits(uint8_t *pos, uint8_t *hemi, int32_t la, int32_t lo)
{
    const uint32_t a = (uint32_t)(la < 0 ? -la : la), b = (uint32_t)(lo < 0 ? -lo : lo);
    coordDigits(pos, a / 25u * 9u + (a % 25u) * 9u / 25u, false);      /* x 0.36 without overflow */
    coordDigits(pos + LAT_DIGITS, b / 25u * 9u + (b % 25u) * 9u / 25u, true);
    *hemi = (uint8_t)((la < 0 ? 1u : 0u) | (lo < 0 ? 2u : 0u));
}

/* The position the beacon sends, per the APRSPs source. False when that
 * source has none (no fix; nothing stored: all digits 0). */
static bool framePosition(uint8_t *pos, uint8_t *hemi)
{
    int32_t la, lo;
    if (gSetting_k10_aprs_pos == APRS_POS_FIX) {
        uint8_t any = 0;
        for (uint8_t i = 0; i < POS_DIGITS; i++)
            any |= gCfg.pos[i];
        memcpy(pos, gCfg.pos, POS_DIGITS);
        *hemi = gCfg.hemi;
        return any != 0;
    }
    if (!(gSetting_k10_aprs_pos == APRS_POS_BT ? K10_GPS_PhonePos(&la, &lo) : K10_GPS_Pos(&la, &lo)))
        return false;
    udeDigits(pos, hemi, la, lo);
    return true;
}

/* One coordinate of pos/hemi as "DDMMhhN" / "DDDMMhhE". */
static void coordText(const uint8_t *pos, uint8_t hemi, bool longitude, char *out)
{
    const uint8_t len = longitude ? POS_DIGITS - LAT_DIGITS : LAT_DIGITS;
    const uint8_t *d = pos + (longitude ? LAT_DIGITS : 0u);
    for (uint8_t i = 0; i < len; i++)
        out[i] = (char)('0' + d[i]);
    out[len] = (longitude ? "EW" : "NS")[(hemi >> longitude) & 1u];
    out[len + 1u] = '\0';
}

void APRS_PositionText(bool longitude, char *out)
{
    coordText(gCfg.pos, gCfg.hemi, longitude, out);
}

bool APRS_PositionFix(bool longitude, char *out)
{
    int32_t la, lo;
    uint8_t pos[POS_DIGITS], hemi;
    if (!K10_GPS_Pos(&la, &lo))
        return false;
    udeDigits(pos, &hemi, la, lo);
    coordText(pos, hemi, longitude, out);
    return true;
}

/* A typed coordinate to its digits and hemisphere bit; false when invalid. */
static bool coordParse(bool longitude, const char *text, uint8_t *d, uint8_t *hemiBit)
{
    const uint8_t degDigits = longitude ? 3u : 2u;
    const uint8_t len = (uint8_t)(degDigits + 4u);
    const char *const hs = longitude ? "EW" : "NS";
    const char *const h = text[len] ? strchr(hs, text[len]) : NULL;
    uint16_t degrees = 0;
    if (!h)
        return false;
    for (uint8_t i = 0; i < len; i++) {
        if (text[i] < '0' || text[i] > '9')
            return false;
        d[i] = (uint8_t)(text[i] - '0');
        if (i < degDigits)
            degrees = (uint16_t)(degrees * 10u + d[i]);
    }
    const uint8_t minutes = (uint8_t)(d[degDigits] * 10u + d[degDigits + 1u]);
    const uint8_t hundredths = (uint8_t)(d[degDigits + 2u] * 10u + d[degDigits + 3u]);
    const uint16_t maxDegrees = longitude ? 180u : 90u;
    if (degrees > maxDegrees || minutes > 59u || (degrees == maxDegrees && (minutes || hundredths)))
        return false;
    *hemiBit = (uint8_t)(h - hs);
    return true;
}

bool APRS_PositionValid(bool longitude, const char *text)
{
    uint8_t d[POS_DIGITS - LAT_DIGITS], h;
    return coordParse(longitude, text, d, &h);
}

bool APRS_PositionSet(const char *lat, const char *lon)
{
    uint8_t pos[POS_DIGITS], la, lo;
    if (!coordParse(false, lat, pos, &la) || !coordParse(true, lon, pos + LAT_DIGITS, &lo))
        return false;
    const uint8_t hemi = (uint8_t)(la | (lo << 1));
    if (memcmp(pos, gCfg.pos, POS_DIGITS) || hemi != gCfg.hemi) {
        memcpy(gCfg.pos, pos, POS_DIGITS);
        gCfg.hemi = hemi;
        cfgSave();
    }
    return true;
}

/* -------------------------------------------------------------- frame */
#define TXDELAY_FLAGS 40u             /* 267 ms of flags before the frame */
#define TAIL_FLAGS    3u
#define F_MARK        12389u          /* 1200 Hz in BK4819 REG_71 units */
#define F_SPACE       22714u          /* 2200 Hz */
#define FRAME_MAX     (7u + 7u + 2u * 7u + 2u + (1u + 8u + 1u + 9u + 1u + APRS_COMMENT_MAX) + 2u)

static struct {
    uint8_t  space, ones;
    uint32_t tPrev, tCyc, next;
    uint8_t  frm[FRAME_MAX];
} g;

static uint8_t *putAddr(uint8_t *o, const char *s, uint8_t n, uint8_t ssid, uint8_t flags)
{
    for (uint8_t i = 0; i < 6u; i++)
        *o++ = (uint8_t)((i < n ? s[i] : ' ') << 1);
    *o++ = (uint8_t)(0x60u | flags | (ssid << 1));
    return o;
}

static uint8_t *putCoord(uint8_t *o, const uint8_t *d, uint8_t n, char h)
{
    for (uint8_t i = 0; i < n; i++) {
        if (i == n - 2u) *o++ = '.';
        *o++ = (uint8_t)('0' + d[i]);
    }
    *o++ = (uint8_t)h;
    return o;
}

/* Digipeaters: path 1 WIDE1-1, 2 WIDE1-1,WIDE2-1, 3 ARISS (the ISS alias) */
static const char DIGI[3][5] = { {'W','I','D','E','1'}, {'W','I','D','E','2'}, {'A','R','I','S','S'} };

/* dest, source + SSID, path, UI frame, "!DDMM.hhN/DDDMM.hhE[comment", FCS.
 * Returns the length, 0 when there is no callsign or position to send. */
static uint8_t build(void)
{
    char call[CALL_MAX + 1u];
    uint8_t pos[POS_DIGITS], hemi;
    const uint8_t n = APRS_CallEffective(call);
    if (!n || !framePosition(pos, &hemi))
        return 0;

    const uint8_t path = gCfg.path;
    const uint8_t hops = path == 2u ? 2u : path ? 1u : 0u;
    uint8_t *f = putAddr(g.frm, "APZK5", 5, 0, 0x80u);       /* APZ: experimental; C bit: command */
    f = putAddr(f, call, n, gCfg.ssid, hops ? 0u : 1u);      /* end-of-address bit when DIRECT */
    for (uint8_t i = 0; i < hops; i++) {
        const uint8_t d = (uint8_t)((path == PATH_ARISS ? 2u : 0u) + i);
        f = putAddr(f, DIGI[d], 5, d < 2u, i + 1u == hops);  /* WIDEn-1 / ARISS, not yet repeated */
    }
    *f++ = 0x03;                                             /* UI frame */
    *f++ = 0xF0;                                             /* no layer 3 */
    *f++ = '!';                                              /* position, no messaging */
    f = putCoord(f, pos, LAT_DIGITS, "NS"[hemi & 1u]);
    *f++ = gCfg.sym[0];
    f = putCoord(f, pos + LAT_DIGITS, POS_DIGITS - LAT_DIGITS, "EW"[hemi >> 1]);
    *f++ = gCfg.sym[1];
    memcpy(f, gCfg.cmt, gCfg.cmt_len);
    f += gCfg.cmt_len;

    const uint16_t c = K10_BLE_Crc8408(g.frm, (uint16_t)(f - g.frm));   /* CRC-16/X.25 */
    *f++ = (uint8_t)c;
    *f++ = (uint8_t)(c >> 8);
    return (uint8_t)(f - g.frm);
}

/* --------------------------------------------------------------- AFSK */
/* SysTick cycle counter at 48 MHz; one bit = 40000 cycles at 1200 baud. */
#define SYST_LOAD   (*(volatile uint32_t *)0xE000E014u)
#define SYST_VAL    (*(volatile uint32_t *)0xE000E018u)
#define CYC_PER_BIT (48000000u / 1200u)

static uint32_t clkCyc(void)
{
    const uint32_t v = SYST_VAL;
    g.tCyc += (v <= g.tPrev) ? g.tPrev - v : g.tPrev + (SYST_LOAD + 1u - v);
    g.tPrev = v;
    return g.tCyc;
}

static void setTone(void)
{
    uint32_t v = gCfg.lvl;
    if (g.space) {
        v = (v * (uint32_t)(8 + gCfg.tw)) >> 3;
        if (v > LVL_MAX) v = LVL_MAX;
    }
    BK4819_WriteRegister(BK4819_REG_71, (uint16_t)(g.space ? F_SPACE : F_MARK));
    BK4819_WriteRegister(BK4819_REG_70, (uint16_t)(0x8000u | (v << 8)));
}

/* one bit, NRZI: a 0 changes the tone */
static void sendBit(uint8_t b)
{
    while ((int32_t)(clkCyc() - g.next) < 0) {}
    if (!b) { g.space ^= 1u; setTone(); }
    g.next += CYC_PER_BIT;
}

/* one byte LSB first; inside the frame a 0 is stuffed after five 1s */
static void __attribute__((noinline)) sendByte(uint8_t v, bool stuff)
{
    for (uint8_t i = 0; i < 8u; i++) {
        const uint8_t b = (uint8_t)(v & 1u);
        v >>= 1;
        sendBit(b);
        if (stuff) {
            if (!b) g.ones = 0;
            else if (++g.ones == 5u) { sendBit(0); g.ones = 0; }
        }
    }
}

/* The same gates as the PTT (F LOCK / TX lock, battery, FM only), a radio that
 * is idle (no signal on the channel, no TX, scan or PTT in progress). */
static bool txOk(void)
{
    if (gCurrentFunction != FUNCTION_FOREGROUND && gCurrentFunction != FUNCTION_POWER_SAVE)
        return false;
    if (gScanStateDir != SCAN_OFF || gCssBackgroundScan || GPIO_IsPttPressed())
        return false;
    if (TX_freq_check(gTxVfo->pTX->Frequency) != 0 && gTxVfo->TX_LOCK)
        return false;
    return gBatteryDisplayLevel > 0 && gBatteryDisplayLevel <= 6 && gTxVfo->Modulation == MODULATION_FM;
}

static void send(uint8_t len)
{
    VFO_Info_t *const vfo = gCurrentVfo;

    if (gCurrentFunction == FUNCTION_POWER_SAVE)
        FUNCTION_Select(FUNCTION_FOREGROUND);
    gCurrentVfo = gTxVfo;                       /* RADIO_SetTxParameters keys up gCurrentVfo */
    BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, true);
    RADIO_SetTxParameters();                    /* carrier + PA + PLL lock */
    BK4819_WriteRegister(BK4819_REG_51, 0);     /* no CTCSS/DCS under the AFSK */
    BK4819_TransmitTone(false, 1200);           /* tone path on, mic off */
    BK4819_ExitTxMute();

    g.space = 0;
    g.ones = 0;
    g.tPrev = SYST_VAL;
    g.tCyc = 0;
    g.next = CYC_PER_BIT;
    setTone();
    for (uint8_t i = 0; i < TXDELAY_FLAGS; i++) sendByte(0x7Eu, false);
    for (uint8_t i = 0; i < len; i++) sendByte(g.frm[i], true);
    for (uint8_t i = 0; i < TAIL_FLAGS; i++) sendByte(0x7Eu, false);
    while ((int32_t)(clkCyc() - g.next) < 0) {}   /* the last bit plays out */

    BK4819_EnterTxMute();
    RADIO_SetupRegisters(true);                 /* PA off, back to RX */
    gCurrentVfo = vfo;

    K10_APRS_Log('T', g.frm, (uint16_t)(len - 2u));   /* the frame without its FCS */
}

bool APRS_SendManual(void)
{
    if (!txOk())
        return false;
    const uint8_t len = build();
    if (!len)
        return false;
    send(len);
    return true;
}

/* ------------------------------------------------------- beacon timer */
static uint16_t gBeaconTick;    /* 500 ms ticks since the last beacon */
static uint8_t  gIvSeen;        /* the interval the tick count belongs to */

void APRS_Service500ms(void)
{
    const uint8_t iv = gCfg.iv;
    if (iv != gIvSeen) {        /* interval changed in the menu: restart the count */
        gIvSeen = iv;
        gBeaconTick = 0;
    }
    if (!iv)
        return;
    const uint16_t due = (uint16_t)(IV_MIN[iv] * 120u);
    if (gBeaconTick < due) {
        gBeaconTick++;
        return;
    }
    /* Not sent (channel busy, no fix, TX barred...): look again in 10 s. */
    gBeaconTick = APRS_SendManual() ? 0u : (uint16_t)(due - 20u);
}
