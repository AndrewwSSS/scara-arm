#include "FreeRam.h"

#if defined(__AVR__)
extern char  __heap_start;
extern char* __brkval;

static constexpr uint8_t RAM_MARKER = 0xA5;

static char* heapEnd() {
    return __brkval ? __brkval : &__heap_start;
}

size_t freeRamNow() {
    char top;
    return (size_t)(&top - heapEnd());
}

// Leaves a few bytes under this function's own frame unpainted.
void paintFreeRam() {
    char top;
    for (char* p = heapEnd(); p < &top - 16; p++) *p = (char)RAM_MARKER;
}

size_t freeRamLowest() {
    char top;
    size_t n = 0;
    for (char* p = heapEnd(); p < &top && (uint8_t)*p == RAM_MARKER; p++) n++;
    return n;
}
#elif defined(ESP32)
size_t freeRamNow()    { return ESP.getFreeHeap(); }
size_t freeRamLowest() { return ESP.getMinFreeHeap(); }
void   paintFreeRam()  {}
#else
size_t freeRamNow()    { return 0; }
size_t freeRamLowest() { return 0; }
void   paintFreeRam()  {}
#endif
