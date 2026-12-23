#pragma once
#include <Arduino.h>

// On AVR, setup() paints the heap-stack gap with a marker byte; bytes that
// still hold it were never used, which gives the worst-case margin.
// Other boards report 0 where they have no way to measure.

/** Marks the free RAM; call first thing in setup(). */
void paintFreeRam();

/** Free bytes right now. */
size_t freeRamNow();

/** Free bytes never used since paintFreeRam(). */
size_t freeRamLowest();
