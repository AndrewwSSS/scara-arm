#include "Axes.h"
#include <EngineStepper.h>
#include <PolledEngine.h>
#include "Config.h"

// Normally closed (COM -> GND, NC -> pin). File scope: the axes borrow it.
static Endstop xMax(X_MAX_LIMIT, Endstop::NORMALLY_CLOSED, Endstop::MAX);

static constexpr HomingConfig NO_HOMING = { Endstop::MIN, 0, 0, 0, 0 };

//                                  name STEP    DIR    driver    engine    min      max      homing: towards rest maxSteps backoff slowUs
static constexpr AxisPins CNC_X = { "X", X_STEP, X_DIR, X_DRIVER, X_ENGINE, nullptr, &xMax,   { Endstop::MAX, 0, 103500, 40, 4000 } };
static constexpr AxisPins CNC_Y = { "Y", Y_STEP, Y_DIR, Y_DRIVER, Y_ENGINE, nullptr, nullptr, NO_HOMING };
static constexpr AxisPins CNC_Z = { "Z", Z_STEP, Z_DIR, Z_DRIVER, Z_ENGINE, nullptr, nullptr, NO_HOMING };
static constexpr AxisPins CNC_A = { "A", A_STEP, A_DIR, A_DRIVER, A_ENGINE, nullptr, nullptr, NO_HOMING };

const AxisPins AXES[] = { CNC_Z, CNC_Y, CNC_X, CNC_A };
static_assert(sizeof(AXES) / sizeof(AXES[0]) == AXIS_COUNT, "AXIS_COUNT must match AXES");

LinearRamp ramp(RAMP_START_US, RAMP_STEPS);

// The sockets share one EN pin, so the fleet owns it, not the axes.
StepperManager fleet(AXIS_COUNT, EN_PIN);

ServoManager gripper(1);

uint8_t selected = (AXIS_COUNT > 0) ? 0 : ALL_AXES;

static_assert(pulseUs(Driver::A4988) == PolledEngine::A4988_PULSE_US,
              "Driver.h and MotorControl disagree on the A4988 pulse");
static_assert(pulseUs(Driver::TB6600) == PolledEngine::TB6600_PULSE_US,
              "Driver.h and MotorControl disagree on the TB6600 pulse");

Stepper* makeAxis(const AxisPins& axis) {
    Stepper* stepper = nullptr;

    switch (axis.engine) {
        case Engine::POLLED:
            // No per-axis EN: the fleet owns the shared pin.
            stepper = new EngineStepper<PolledEngine>(STEPS_PER_REV, axis.step, axis.dir,
                                                      PolledEngine::NO_ENABLE_PIN,
                                                      STEP_INTERVAL_US, pulseUs(axis.driver));
            break;
    }
    if (stepper == nullptr) return nullptr;

    stepper->setEndstop(axis.min);   // nullptr is ignored
    stepper->setEndstop(axis.max);
    return stepper;
}

bool hasEndstops(const AxisPins& axis) {
    return axis.min != nullptr || axis.max != nullptr;
}

Endstop* homingEndstop(const AxisPins& axis) {
    return (axis.homing.towards == Endstop::MIN) ? axis.min : axis.max;
}

bool isSelected(uint8_t id) {
    return selected == ALL_AXES || selected == id;
}

const char* selectionName() {
    return (selected == ALL_AXES) ? "*" : AXES[selected].name;
}

uint8_t axisFromLetter(char c) {
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        if (tolower(AXES[i].name[0]) == tolower(c)) return i;
    }
    return ALL_AXES;
}
