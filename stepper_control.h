/*
 * stepper_control.h - Stepper Motor Control Interface
 */

#ifndef STEPPER_CONTROL_H
#define STEPPER_CONTROL_H

#include <Arduino.h>
#include "config.h"

// ==================== CONTROL MODES ====================
enum ControlMode : uint8_t {
  MODE_IDLE = 0,
  MODE_SIM  = 1,   // grade -> steps
  MODE_ERG  = 2,   // (speed, targetW) -> steps
  MODE_RESISTANCE = 3  // FTMS "Set Target Resistance Level": fixed position
};

extern volatile ControlMode gMode;

// ==================== STEPPER STATE ====================
extern volatile int32_t logStepPos;
extern volatile int32_t logStepTarget;
extern volatile int32_t physStepPos;
extern volatile int32_t physStepTarget;
extern volatile bool gStepEn;  // Motor enable state

extern volatile bool gIsHoming;
extern volatile bool gRehomeRequested;
extern volatile bool gManualHoldActive;
extern volatile int32_t gManualHoldTarget;

// ==================== FUNCTIONS ====================
void stepperInit();
void stepperUpdate();
void stepperSetTarget(int32_t logicalTarget);
void stepperHome();
void stepperEnable(bool enable);

// Safety functions
void stepperRequestRehome(const char* reason);
bool stepperLimitPressed();
void stepperUpdateLimitDebounce();
void stepperUpdateSpeedBasedEnable(float speedMph);

// ==================== HOME CHECK (step-loss diagnostic) ====================
// Drives slowly to the limit switch from the current position, counting steps,
// and compares that with the count the firmware expects (physStepPos + back-off).
// Afterwards the carriage is re-homed (zero reset) exactly like stepperHome().
// BLOCKING: takes up to ~20 s from full travel. Only call while stopped.
struct HomeCheckResult {
  bool ok;                    // true if the switch was found and the axis re-homed
  bool timedOut;              // switch never triggered
  bool switchAlreadyPressed;  // switch was already pressed before moving
  int32_t startLogical;       // logical position (0-1000) when the check started
  int32_t expectedSteps;      // microsteps the firmware expected to reach the switch
  int32_t actualSteps;        // microsteps it actually took
  int32_t errorSteps;         // actual - expected
  uint32_t durationMs;
};

bool stepperHomeCheck(HomeCheckResult& result);

// Conversion functions
int32_t logicalToSteps(int32_t logical);
int32_t stepsToLogical(int32_t steps);

#endif // STEPPER_CONTROL_H
