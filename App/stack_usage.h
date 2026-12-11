/* Copyright 2026 Armel F4HWN
 * Licensed under the Apache License, Version 2.0.
 */

#ifndef STACK_USAGE_H
#define STACK_USAGE_H

#include <stdint.h>
#include <stdbool.h>

void STACK_WatermarkInit(void);
uint32_t STACK_FreeNow(void);
uint32_t STACK_FreeMinimum(void);

/* Returns true if the stack has grown past the watermark and may have
 * corrupted .bss / .data. Call periodically (e.g. every 10 ms). */
bool STACK_CheckOverflow(void);

#endif
