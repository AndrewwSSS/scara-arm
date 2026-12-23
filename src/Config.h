#pragma once
#include <Arduino.h>

// Built-in values. Those also kept in Settings are only the defaults there.

static constexpr uint16_t FULL_STEPS_PER_REV = 200;
static constexpr uint8_t  MICROSTEPS         = 16;
static constexpr uint16_t STEPS_PER_REV      = FULL_STEPS_PER_REV * MICROSTEPS;

static constexpr unsigned long STEP_INTERVAL_US = 200;

// Steps moved by a bare 'f' / 'b' command.
static constexpr long DEFAULT_JOG_STEPS = 100;

// Off by default: when on, the arm moves at power-up without a command.
static constexpr bool HOME_ON_START = false;

// Coils are released once the whole fleet has been idle this long.
static constexpr unsigned long IDLE_RELEASE_MS = 200;

// Start slow enough for the motor to pull in from rest; ramp long enough to
// reach STEP_INTERVAL_US.
static constexpr unsigned long RAMP_START_US = 1000;
static constexpr uint16_t      RAMP_STEPS    = 1000;

static constexpr uint16_t GRIPPER_START_ANGLE = 90;
