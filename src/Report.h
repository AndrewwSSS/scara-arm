#pragma once
#include <Arduino.h>
#include <Endstop.h>

// Text is printed piece by piece from F() strings: on the Uno, plain literals
// are copied to RAM and String concatenation fragments the heap.

/** Prints every axis, the gripper, the EN line and the settings source. */
void printStatus();

void printHelp();

/** Prints one endstop's pin, wiring and what it reads right now. */
void printEndstop(const char* axis, const Endstop& e);
