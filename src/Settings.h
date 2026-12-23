#pragma once
#include <Arduino.h>
#include "Axes.h"
#include "SettingsStore.h"

// Settings kept across power cycles.
// Bump SETTINGS_VERSION whenever these structs change. See docs/settings.md.

struct AxisSettings {
    uint32_t intervalUs;
    int32_t  minStep;      // soft limits, used when `limits` is set
    int32_t  maxStep;
    bool     limits;
    bool     ramp;         // on the shared ramp profile
};

struct Settings {
    AxisSettings  axis[AXIS_COUNT];
    uint32_t      rampStartUs;
    uint16_t      rampSteps;
    uint32_t      idleReleaseMs;
    bool          homeOnStart;
};

static constexpr uint16_t SETTINGS_MAGIC   = 0xB16D;
static constexpr uint8_t  SETTINGS_VERSION = 2;

extern SettingsStore<Settings> store;
extern Settings settings;

// Unsaved changes, reported by `s`.
extern bool settingsChanged;

Settings defaultSettings();

/** Pushes one axis's settings to the fleet. */
void applyAxis(uint8_t id);

/** Pushes all settings to the ramp and the fleet. */
void applySettings();
