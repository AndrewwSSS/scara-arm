#pragma once
#include <Arduino.h>
#include <StepperManager.h>
#include <Endstop.h>
#include <Homing.h>
#include <LinearRamp.h>
#include <ServoManager.h>
#include "Board.h"

// min / max: the switch at each end of travel, or nullptr. homing is used only
// when there is a switch on the side it names.
struct AxisPins {
    const char*  name;
    uint8_t      step;
    uint8_t      dir;
    Driver       driver;
    Engine       engine;
    Endstop*     min;
    Endstop*     max;
    HomingConfig homing;
};

static constexpr uint8_t AXIS_COUNT = 4;
extern const AxisPins AXES[AXIS_COUNT];

extern LinearRamp     ramp;
extern StepperManager fleet;
extern ServoManager   gripper;
static constexpr uint8_t GRIPPER = 0;   // its id in the gripper fleet

// The selection the axis commands act on: one axis id, or ALL_AXES.
static constexpr uint8_t ALL_AXES = 0xFF;
extern uint8_t selected;

/** Builds the stepper for one socket, or returns nullptr if it cannot. */
Stepper* makeAxis(const AxisPins& axis);

bool        hasEndstops(const AxisPins& axis);
Endstop*    homingEndstop(const AxisPins& axis);
bool        isSelected(uint8_t id);
const char* selectionName();

/** The axis id named by a letter (any case), or ALL_AXES if none matches. */
uint8_t axisFromLetter(char c);
