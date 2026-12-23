#include "Commands.h"
#include <CommandDispatcher.h>
#include "Axes.h"
#include "Config.h"
#include "FreeRam.h"
#include "Report.h"
#include "Restart.h"
#include "Settings.h"

// Arguments are validated by CommandDispatcher before a handler runs.

static CommandDispatcher<28> commands(Serial);
static LineReader<24>        console(Serial);

static uint32_t moveStartedAt = 0;

void homeSelected() {
    bool any = false;

    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (!isSelected(i) || !homingEndstop(AXES[i])) continue;

        any = true;
        HomingResult r = fleet.home(i, AXES[i].homing);
        Serial.print(AXES[i].name);
        Serial.print(F(" homing: "));
        Serial.println(homingResultName(r));
    }

    if (!any) {
        Serial.print(selectionName());
        Serial.println(F(" has no endstop to home against"));
    }
}

static void jog(long steps) {
    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (isSelected(i)) fleet.moveSteps(i, steps);
    }

    moveStartedAt = millis();
    Serial.print(F("-> "));
    Serial.print(selectionName());
    Serial.print(steps >= 0 ? F(" +") : F(" "));
    Serial.print(steps);
    Serial.println(F(" steps"));
}

static void cmdHome(const CommandArgs&) {
    homeSelected();
    printStatus();
}

static void cmdForward(const CommandArgs& args) {
    long n = args.getLong(0);
    jog(n > 0 ? n : DEFAULT_JOG_STEPS);
}

static void cmdBackward(const CommandArgs& args) {
    long n = args.getLong(0);
    jog(-(n > 0 ? n : DEFAULT_JOG_STEPS));
}

static void cmdGo(const CommandArgs& args) {
    long n = args.getLong(0);
    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (isSelected(i)) fleet.moveToStep(i, n);
    }
    moveStartedAt = millis();
    Serial.print(F("-> "));
    Serial.print(selectionName());
    Serial.print(F(" absolute step "));
    Serial.println(n);
}

static void cmdOrigin(const CommandArgs&) {
    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (isSelected(i)) fleet.setOrigin(i);
    }
    Serial.print(selectionName());
    Serial.println(F(" origin reset, step 0 is here"));
}

// The gripper is not an axis: the selection does not apply.
static void cmdGrip(const CommandArgs& args) {
    if (!GRIPPER_ENABLED) {
        Serial.println(F("gripper disabled"));
    } else if (args.has(0)) {
        long n = args.getLong(0);
        if (n < 0) n = 0;
        if (n > 180) n = 180;
        gripper.setAngle(GRIPPER, (int)n);
        Serial.print(F("-> gripper to "));
        Serial.print(n);
        Serial.println(F(" deg"));
    } else {
        Serial.print(F("gripper at "));
        Serial.print(gripper.getAngle(GRIPPER));
        Serial.println(F(" deg"));
    }
}

static void cmdHalt(const CommandArgs&) {
    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (isSelected(i)) fleet.stopHere(i);
    }
    Serial.print(selectionName());
    Serial.println(F(" halted"));
}

static void cmdEndstops(const CommandArgs&) {
    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (!hasEndstops(AXES[i])) {
            Serial.print(AXES[i].name);
            Serial.println(F(" no endstop"));
            continue;
        }

        if (AXES[i].min) printEndstop(AXES[i].name, *AXES[i].min);
        if (AXES[i].max) printEndstop(AXES[i].name, *AXES[i].max);
    }
}

// Applies from the next pulse, without a ramp: a large jump under load can lose steps.
static void cmdInterval(const CommandArgs& args) {
    long n = args.getLong(0);
    unsigned long us = (n > 0) ? (unsigned long)n : STEP_INTERVAL_US;

    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (!isSelected(i)) continue;
        settings.axis[i].intervalUs = us;
        applyAxis(i);
    }
    settingsChanged = true;

    Serial.print(F("-> "));
    Serial.print(selectionName());
    Serial.print(F(" interval "));
    Serial.print(us);
    Serial.println(F("us"));
}

// The ramp length is shared by all axes; the selection only decides which use it.
static void cmdRamp(const CommandArgs& args) {
    long n = args.getLong(0);
    if (n > 0) {
        settings.rampSteps = (uint16_t)n;
        ramp.setRampSteps(settings.rampSteps);
    }

    bool off = args.has(0) && n == 0;
    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (!isSelected(i)) continue;

        settings.axis[i].ramp = off ? false
                                    : (args.has(0) ? true : !settings.axis[i].ramp);
        applyAxis(i);
    }
    settingsChanged = true;

    printStatus();
}

// Fleet-wide: one EN line for all sockets, so the selection does not apply.
static void cmdIdleRelease(const CommandArgs& args) {
    long n = args.getLong(0);
    unsigned long idle = (n > 0) ? (unsigned long)n : 0;
    if (!args.has(0)) {
        idle = fleet.getIdleRelease() ? 0 : IDLE_RELEASE_MS;
    }

    settings.idleReleaseMs = idle;
    settingsChanged = true;
    fleet.setIdleRelease(idle);
    // Re-energise now: a released fleet would report positions it is not holding.
    if (idle == 0) fleet.enable();

    printStatus();
}

// Enforced only once the position is known (after homing or 'o').
static void cmdLimits(const CommandArgs& args) {
    long lo = args.getLong(0);
    long hi = args.getLong(1);
    
    if (lo > hi) {
        long t = lo;
        lo = hi;
        hi = t;
    }

    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (!isSelected(i)) continue;
        settings.axis[i].minStep = lo;
        settings.axis[i].maxStep = hi;
        settings.axis[i].limits  = true;
        applyAxis(i);
    }
    settingsChanged = true;

    printStatus();
}

static void cmdLimitsWord(const CommandArgs& args) {
    if (!args.is(0, F("off"))) {
        Serial.println(F("usage: lim <min> <max> | lim off"));
        return;
    }

    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (!isSelected(i)) continue;
        settings.axis[i].limits = false;
        applyAxis(i);
    }
    settingsChanged = true;

    printStatus();
}

static void cmdSave(const CommandArgs&) {
    if (!store.save(settings)) {
        Serial.println(F("save failed"));
        return;
    }

    settingsChanged = false;
    Serial.print(F("saved, "));
    Serial.print((int)store.SIZE);
    Serial.println(F(" bytes"));
}

// Bare `autohome` only shows the setting, so a stray command cannot enable it.
static void cmdAutohome(const CommandArgs& args) {
    if (args.has(0)) {
        settings.homeOnStart = args.getLong(0) != 0;
        settingsChanged = true;
    }
    printStatus();
}

static void cmdLoad(const CommandArgs&) {
    store.load(settings, defaultSettings());
    applySettings();
    settingsChanged = false;
    printStatus();
}

// Leaves the saved settings untouched.
static void cmdDefaults(const CommandArgs&) {
    settings = defaultSettings();
    applySettings();
    settingsChanged = true;
    printStatus();
}

static void cmdDebug(const CommandArgs&) {
    for (uint8_t i = 0; i < fleet.size(); i++) {
        if (isSelected(i)) fleet.toggleDebug(i);
    }
    printStatus();
}

static void cmdStatus(const CommandArgs&) {
    printStatus();
}

// Halts every axis first, so no pulse is cut short. The position is lost.
static void cmdReset(const CommandArgs&) {
    for (uint8_t i = 0; i < fleet.size(); i++) fleet.stopHere(i);

    Serial.println(F("restarting"));
    Serial.flush();
    restartBoard();
}

static void cmdMemory(const CommandArgs&) {
    Serial.print(F("mem: free now "));
    Serial.print((unsigned long)freeRamNow());
    Serial.print(F(" B, never used "));
    Serial.print((unsigned long)freeRamLowest());
    Serial.println(F(" B"));
}

static void cmdHelp(const CommandArgs&) {
    printHelp();
}

static void cmdSelectAll(const CommandArgs&) {
    selected = ALL_AXES;
    Serial.println(F("selected: every axis"));
}

// Registered once per axis letter; the name typed says which.
static void cmdSelectAxis(const CommandArgs& args) {
    selected = axisFromLetter(args.name()[0]);
    Serial.print(F("selected: "));
    Serial.println(AXES[selected].name);
}

static void onUnknownCommand(const char* name) {
    Serial.print(F("unknown command: "));
    Serial.println(name);
    printHelp();
}

void registerCommands() {
    commands.add(F("home"), cmdHome);
    commands.add(F("f"), F("[n]"), cmdForward);
    commands.add(F("b"), F("[n]"), cmdBackward);
    commands.add(F("g"), F("n"), cmdGo);
    commands.add(F("grip"), F("[n]"), cmdGrip);
    commands.add(F("o"), cmdOrigin);
    commands.add(F("h"), cmdHalt);
    commands.add(F("l"), cmdEndstops);
    commands.add(F("v"), F("[n]"), cmdInterval);
    commands.add(F("r"), F("[n]"), cmdRamp);
    commands.add(F("p"), F("[n]"), cmdIdleRelease);
    commands.add(F("lim"), F("nn"), cmdLimits);
    commands.add(F("lim"), F("w"), cmdLimitsWord);
    commands.add(F("autohome"), F("[n]"), cmdAutohome);
    commands.add(F("save"), cmdSave);
    commands.add(F("load"), cmdLoad);
    commands.add(F("defaults"), cmdDefaults);
    commands.add(F("d"), cmdDebug);
    commands.add(F("s"), cmdStatus);
    commands.add(F("mem"), cmdMemory);
    commands.add(F("reset"), cmdReset);
    commands.add(F("?"), cmdHelp);
    commands.add(F("help"), cmdHelp);
    commands.add(F("*"), cmdSelectAll);

    // F() needs literals, so the axis letters are spelled out: keep in step with AXES.
    commands.add(F("x"), cmdSelectAxis);
    commands.add(F("y"), cmdSelectAxis);
    commands.add(F("z"), cmdSelectAxis);
    commands.add(F("a"), cmdSelectAxis);

    commands.onUnknown(onUnknownCommand);
}

void onAxisReached(uint8_t id) {
    Serial.print(AXES[id].name);
    Serial.print(F(" reached step "));
    Serial.print(fleet.getStep(id));
    Serial.print(F(" in "));
    Serial.print(millis() - moveStartedAt);
    Serial.println(F(" ms"));
}

void pollConsole() {
    console.poll(commands);
}
