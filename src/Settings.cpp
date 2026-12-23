#include "Settings.h"
#include "Config.h"

SettingsStore<Settings> store(SETTINGS_MAGIC, SETTINGS_VERSION);
Settings settings;
bool settingsChanged = false;

Settings defaultSettings() {
    Settings d;
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        d.axis[i] = { STEP_INTERVAL_US, 0, 0, false, RAMP_STEPS > 0 };
    }
    d.rampStartUs   = RAMP_START_US;
    d.rampSteps     = RAMP_STEPS;
    d.idleReleaseMs = IDLE_RELEASE_MS;
    d.homeOnStart   = HOME_ON_START;
    return d;
}

void applyAxis(uint8_t id) {
    const AxisSettings& a = settings.axis[id];
    fleet.setStepInterval(id, a.intervalUs);
    fleet.setProfile(id, a.ramp ? &ramp : nullptr);
    if (a.limits) fleet.setLimits(id, a.minStep, a.maxStep);
    else          fleet.clearLimits(id);
}

void applySettings() {
    ramp.setStartInterval(settings.rampStartUs);
    ramp.setRampSteps(settings.rampSteps);
    fleet.setIdleRelease(settings.idleReleaseMs);
    for (uint8_t i = 0; i < fleet.size(); i++) applyAxis(i);
}
