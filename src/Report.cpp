#include "Report.h"
#include "Axes.h"
#include "Settings.h"

void printStatus() {
    for (uint8_t i = 0; i < fleet.size(); i++) {
        Serial.print(AXES[i].name);
        Serial.print(isSelected(i) ? F(" <") : F("  "));
        Serial.print(F(" step="));
        Serial.print(fleet.getStep(i));
        Serial.print(F(" target="));
        Serial.print(fleet.getTargetStep(i));
        Serial.print(F(" state="));
        Serial.print(fleet.isHold(i) ? F("HOLD") : F("MOVING"));
        Serial.print(F(" interval="));
        Serial.print(fleet.getStepInterval(i));
        Serial.print(F("us now="));
        Serial.print(fleet.getCurrentInterval(i));
        Serial.print(F("us ramp="));
        if (fleet.getProfile(i)) Serial.print(ramp.getRampSteps());
        else                     Serial.print(F("off"));
        Serial.print(F(" lim="));
        if (fleet.hasLimits(i)) {
            Serial.print(settings.axis[i].minStep);
            Serial.print(F(".."));
            Serial.print(settings.axis[i].maxStep);
            if (!fleet.limitsArmed(i)) Serial.print(F("(not armed)"));
        } else {
            Serial.print(F("off"));
        }
        Serial.print(F(" debug="));
        Serial.print(fleet.getDebug(i) ? F("on") : F("off"));
        if (homingEndstop(AXES[i])) {
            Serial.print(F(" homing="));
            Serial.print(homingResultName(fleet.getHomingResult(i)));
        }
        Serial.println();
    }

    if (GRIPPER_ENABLED) {
        Serial.print(F("gripper angle="));
        Serial.println(gripper.getAngle(GRIPPER));
    } else {
        Serial.println(F("gripper=off"));
    }

    unsigned long idle = fleet.getIdleRelease();
    Serial.print(F("EN " PIN_PREFIX));
    Serial.print(fleet.getEnablePin());
    Serial.print(fleet.isPowered() ? F(" energised") : F(" released"));
    Serial.print(F(", release="));
    if (idle) {
        Serial.print(idle);
        Serial.println(F("ms"));
    } else {
        Serial.println(F("off"));
    }

    Serial.print(F("autohome="));
    Serial.println(settings.homeOnStart ? F("on") : F("off"));

    Serial.print(F("settings: "));
    Serial.print(store.describe(store.source()));
    Serial.println(settingsChanged ? F(", changed since - save to keep") : F(""));
}

void printHelp() {
    Serial.println(F("commands (words separated by spaces):"));
    Serial.println(F("  x|y|z|a  select that axis for the commands below"));
    Serial.println(F("  *        select every axis at once"));
    Serial.println(F("  f [n]    jog n steps forward  (DIR high), default 100"));
    Serial.println(F("  b [n]    jog n steps backward (DIR low),  default 100"));
    Serial.println(F("  g <n>    go to absolute step n (may be negative)"));
    Serial.println(F("  grip [n] turn the gripper to n degrees, 0-180 (bare grip: where it is)"));
    Serial.println(F("  o        re-declare the current position as step 0"));
    Serial.println(F("  h        halt: cancel the move, hold here"));
    Serial.println(F("  home     home against the endstop (blocking; '*' = every axis with one)"));
    Serial.println(F("  v [n]    step interval in us, lower is faster (bare v resets)"));
    Serial.println(F("  r [n]    ramp over n steps (r 0 = none, bare r toggles)"));
    Serial.println(F("  p [n]    release the coils after n ms fleet idle (p 0 = never)"));
    Serial.println(F("  lim <min> <max>  soft limits in steps | lim off"));
    Serial.println(F("  autohome [0|1]  home every axis with a switch at start-up (bare: show)"));
    Serial.println(F("  save     keep the settings (v, r, p, lim, autohome) across power cycles"));
    Serial.println(F("  load     back to the saved settings | defaults  back to the built-in ones"));
    Serial.println(F("  l        read each endstop pin right now (diagnostic)"));
    Serial.println(F("  reset    restart the board; the position is lost, so home again"));
    Serial.println(F("  s        status | d debug | mem free RAM | ? help"));
}

void printEndstop(const char* axis, const Endstop& e) {
    bool high = (digitalRead(e.getPin()) == HIGH);
    Serial.print(axis);
    Serial.print(' ');
    Serial.print(e.sideName());
    Serial.print(F(" pin="));
    Serial.print(e.getPin());
    Serial.print(e.getWiring() == Endstop::NORMALLY_CLOSED ? F(" NC") : F(" NO"));
    Serial.print(F(" reads="));
    Serial.print(high ? F("HIGH") : F("LOW"));
    Serial.print(F(" -> code says "));
    Serial.println(e.readRaw() ? F("TRIGGERED") : F("clear"));
}
