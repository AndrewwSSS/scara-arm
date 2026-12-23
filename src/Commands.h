#pragma once
#include <Arduino.h>

// The serial console. Behaviour of each command: docs/commands.md.

/** Adds every console command to the dispatcher; call once in setup(). */
void registerCommands();

/** Reads the serial line and runs a command once one is complete. */
void pollConsole();

/** Homes every selected axis that has a switch on its homing side. Blocking. */
void homeSelected();

/** Fleet callback: reports an axis that reached its target. */
void onAxisReached(uint8_t id);
