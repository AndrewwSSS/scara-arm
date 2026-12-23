#include <Arduino.h>
#include <ServoMotor.h>
#include "Axes.h"
#include "Commands.h"
#include "Config.h"
#include "FreeRam.h"
#include "Report.h"
#include "Restart.h"
#include "Settings.h"

#define SERIAL_BAUD_RATE 115200

static void printSocket(const AxisPins& axis) {
    Serial.print(F("socket="));
    Serial.print(axis.name);
    Serial.print(F(" STEP=" PIN_PREFIX));
    Serial.print(axis.step);
    Serial.print(F(" DIR=" PIN_PREFIX));
    Serial.print(axis.dir);
    Serial.print(F(" EN=" PIN_PREFIX));
    Serial.print(EN_PIN);
    Serial.print(F(" driver="));
    Serial.print(driverName(axis.driver));
    Serial.print(F(" pulse="));
    Serial.print(pulseUs(axis.driver));
    Serial.print(F("us engine="));
    Serial.println(engineName(axis.engine));
}

void setup() {
    clearRestart();
    paintFreeRam();
    Serial.begin(SERIAL_BAUD_RATE);
    while (!Serial) { /* Uno returns immediately; harmless on native-USB boards */ }

    Serial.println(F("\n=== CNC Shield v3 - step jog ==="));

    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        if (fleet.addMotor(makeAxis(AXES[i])) == StepperManager::INVALID_ID) {
            Serial.print(F("axis "));
            Serial.print(AXES[i].name);
            Serial.println(F(" not registered, out of memory"));
            break;
        }
        printSocket(AXES[i]);
    }

    Serial.print(F("steps/rev="));
    Serial.print(STEPS_PER_REV);
    Serial.print(F(" ("));
    Serial.print(FULL_STEPS_PER_REV);
    Serial.print(F(" full x 1/"));
    Serial.print(MICROSTEPS);
    Serial.println(F(")"));

    registerCommands();

    store.load(settings, defaultSettings());
    applySettings();
    fleet.onReached(onAxisReached);
    fleet.begin();

    if (GRIPPER_ENABLED) {
        // Blocks for a second while the servo reaches its start angle.
        if (gripper.addMotor(new ServoMotor(GRIPPER_PIN, GRIPPER_START_ANGLE)) == ServoManager::INVALID_ID) {
            Serial.println(F("gripper not registered, out of memory"));
        }
        gripper.begin();
    }

    printStatus();
    printHelp();

    if (settings.homeOnStart) {
        Serial.println(F("autohome=on, homing"));
        uint8_t keep = selected;
        selected = ALL_AXES;
        homeSelected();
        selected = keep;
    }
}

void loop() {
    fleet.update();
    if (GRIPPER_ENABLED) gripper.update();
    pollConsole();
}
