/* Copyright 2026 Armel F4HWN
 * Licensed under the Apache License, Version 2.0.
 */

#include <stdint.h>
#include "py32f0xx.h"
#include "stack_usage.h"

#define STACK_WATERMARK 0xA5A5A5A5u

/* Linker symbols: only their addresses matter. Declared uint8_t as in
 * welcome.c and app_overlay.c, so LTO sees a single type for _ebss. */
extern uint8_t _ebss;
extern uint8_t _estack;

void STACK_WatermarkInit(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    /* The active frame starts at MSP. Only paint the unused gap below it. */
    volatile uint32_t *cursor = (volatile uint32_t *)&_ebss;
    uintptr_t stack_pointer = (uintptr_t)__get_MSP() & ~(uintptr_t)3u;
    if (stack_pointer > (uintptr_t)&_estack)
        stack_pointer = (uintptr_t)&_estack;
    while ((uintptr_t)cursor < stack_pointer)
        *cursor++ = STACK_WATERMARK;

    __set_PRIMASK(primask);
}

uint32_t STACK_FreeNow(void)
{
    const uintptr_t bottom = (uintptr_t)&_ebss;
    const uintptr_t stack_pointer = (uintptr_t)__get_MSP();
    return stack_pointer > bottom ? (uint32_t)(stack_pointer - bottom) : 0u;
}

uint32_t STACK_FreeMinimum(void)
{
    /* The first changed word is the lowest stack address observed since init. */
    const volatile uint32_t *cursor = (volatile uint32_t *)&_ebss;
    const volatile uint32_t *const end = (const volatile uint32_t *)&_estack;
    while (cursor < end && *cursor == STACK_WATERMARK)
        cursor++;
    return (uint32_t)((uintptr_t)cursor - (uintptr_t)&_ebss);
}

bool STACK_CheckOverflow(void)
{
    /* If the stack pointer has dropped below the watermark-painted region,
     * the stack has overflowed into .bss/.data. */
    const uintptr_t stack_pointer = (uintptr_t)__get_MSP();
    const uintptr_t bottom = (uintptr_t)&_ebss;
    if (stack_pointer < bottom)
        return true;
    /* Also check the first few words of the watermark region: if any have
     * changed, the stack has already written there. */
    const volatile uint32_t *cursor = (volatile uint32_t *)&_ebss;
    const volatile uint32_t *const limit = (const volatile uint32_t *)((uintptr_t)&_ebss + 64u);
    while (cursor < limit) {
        if (*cursor != STACK_WATERMARK)
            return true;
        cursor++;
    }
    return false;
}
