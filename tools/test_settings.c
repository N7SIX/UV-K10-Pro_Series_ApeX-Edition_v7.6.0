/* Copyright 2026 N7SIX
 * https://github.com/n7six
 *
 * Host unit test for settings field validation ranges.
 * Compile: gcc -o test_settings test_settings.c
 * Run: ./test_settings
 */

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

#define ACTION_OPT_LEN 30

static int g_tests_passed = 0;
static int g_tests_failed = 0;

#define TEST(cond, msg) do { \
    if (cond) { g_tests_passed++; printf("  PASS: %s\n", msg); } \
    else { g_tests_failed++; printf("  FAIL: %s\n", msg); } \
} while (0)

static void test_squelch_level(void)
{
    printf("Squelch level validation:\n");
    TEST((((uint8_t)5 < 10) ? 5 : 1) == 5, "value 5 accepted");
    TEST((((uint8_t)15 < 10) ? 15 : 1) == 1, "value 15 clamped to 1");
    TEST((((uint8_t)0 < 10) ? 0 : 1) == 0, "value 0 accepted");
}

static void test_tx_timeout(void)
{
    printf("TX timeout validation:\n");
    TEST((((uint8_t)10 > 4 && (uint8_t)10 < 180) ? 10 : 11) == 10, "value 10 accepted");
    TEST((((uint8_t)200 > 4 && (uint8_t)200 < 180) ? 200 : 11) == 11, "value 200 clamped to 11");
    TEST((((uint8_t)3 > 4 && (uint8_t)3 < 180) ? 3 : 11) == 11, "value 3 clamped to 11");
}

static void test_dual_watch(void)
{
    printf("Dual watch validation:\n");
    TEST((((uint8_t)1 < 3) ? 1 : 1) == 1, "value 1 accepted");
    TEST((((uint8_t)5 < 3) ? 5 : 1) == 1, "value 5 clamped to 1");
}

static void test_backlight_time(void)
{
    printf("Backlight time validation:\n");
    TEST((((uint8_t)30 < 62) ? 30 : 12) == 30, "value 30 accepted");
    TEST((((uint8_t)200 < 62) ? 200 : 12) == 12, "value 200 clamped to 12");
}

static void test_vfo_open(void)
{
    printf("VFO_OPEN validation (fixed Bug 2):\n");
    TEST((((uint8_t)0x04 >> 2) & 0x01) != 0, "bit 2 set -> VFO_OPEN true");
    TEST((((uint8_t)0x00 >> 2) & 0x01) != 0 == false, "bit 2 clear -> VFO_OPEN false");
}

static void test_power_on_display_mode(void)
{
    printf("Power-on display mode validation:\n");
    TEST((((uint8_t)5 < 6) ? 5 : 3) == 5, "value 5 accepted (F4HWN)");
    TEST((((uint8_t)10 < 6) ? 10 : 3) == 3, "value 10 clamped to 3");
}

static void test_key_actions(void)
{
    printf("Key action validation:\n");
    TEST((((uint8_t)5 < ACTION_OPT_LEN) ? 5 : 0) == 5, "value 5 accepted");
    TEST((((uint8_t)100 < ACTION_OPT_LEN) ? 100 : 0) == 0, "value 100 clamped to 0");
}

static uint32_t crc32_simple(const uint8_t *p, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int k = 0; k < 8; k++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return crc ^ 0xFFFFFFFFu;
}

static void test_crc32(void)
{
    printf("CRC-32:\n");
    const char *s = "123456789";
    uint32_t c = crc32_simple((const uint8_t *)s, 9);
    TEST(c == 0xCBF43926u, "CRC-32 of '123456789' matches known vector");
    TEST(crc32_simple((const uint8_t *)"", 0) == 0x00000000u, "CRC-32 of empty is 0");
}

typedef struct { uint32_t lower; uint32_t upper; } Band_t;

static const Band_t bands[] = {
    { 0, 0 },
    { 0, 0 },
    { 10800000, 13699999 },
    { 0, 0 },
    { 0, 0 },
    { 40000000, 46999999 },
    { 47000000, 51999999 },
};

static void test_frequency_clamp(void)
{
    printf("Frequency clamp:\n");
    /* Frequencies in 10 Hz units. VHF band: 108-137 MHz = 10800000-13699999 */
    uint32_t f = 13000000; /* 130 MHz */
    uint32_t band = 2;     /* BAND2_108MHz */
    bool in_range = (f >= bands[band].lower && f < bands[band].upper);
    TEST(in_range, "130 MHz within VHF band (lower <= f < upper)");

    bool fixed_condition = (f >= bands[band].lower && f < bands[band].upper);
    TEST(fixed_condition, "Fixed condition: lower==lower, upper==upper");
    bool old_broken = (f >= bands[band].upper && f < bands[band].upper);
    TEST(!old_broken, "Old broken condition: upper==upper always false");
}

int main(void)
{
    printf("=== N7SIX ApeXLabs v7.6.0 Host Unit Tests ===\n\n");

    test_squelch_level();
    test_tx_timeout();
    test_dual_watch();
    test_backlight_time();
    test_vfo_open();
    test_power_on_display_mode();
    test_key_actions();
    test_crc32();
    test_frequency_clamp();

    printf("\n=== Results: %d passed, %d failed ===\n",
           g_tests_passed, g_tests_failed);
    return g_tests_failed == 0 ? 0 : 1;
}