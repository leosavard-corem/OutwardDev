// ============================================================================
//  MotorBehaviours.ino — Direction pin control and reversal ramp
// ============================================================================

// ── Direction pin control ──────────────────────────────────────────────────────
// Takes a Direction enum value instead of a const char*.  The switch-case
// on an integer enum allows the compiler (GCC Xtensa LX6) to emit a jump
// table: a small array in flash where each slot holds the address of the
// code for that case.  The CPU computes an index from the enum value and
// jumps directly to the right branch in O(1) — no sequential comparisons.
//
// With only three cases the gain over an if-else chain is modest, but the
// pattern is established here so that adding more motor states (braking,
// coast, encoder feedback modes, etc.) in the future automatically scales
// at O(1) rather than O(n).
void applyDirectionPins(Direction dir) {
  switch (dir) {
    case DIR_FORWARD:
      digitalWrite(motor1Pin1, LOW);
      digitalWrite(motor1Pin2, HIGH);
      break;
    case DIR_REVERSE:
      digitalWrite(motor1Pin1, HIGH);
      digitalWrite(motor1Pin2, LOW);
      break;
    case DIR_STOP:
    default:
      // Both pins LOW = coast to stop (no active braking).
      // The default label catches any future enum values that are added
      // before this switch is updated, keeping behaviour safe.
      digitalWrite(motor1Pin1, LOW);
      digitalWrite(motor1Pin2, LOW);
      break;
  }
}

// ── Reversal ramp ──────────────────────────────────────────────────────────────
// Called every loop() tick. Near-zero cost when directionChangePending is false
// (single boolean check and return). Active only during a forward↔reverse swap.
//
// Phase discrimination uses currentDir vs targetDir — no extra flag needed:
//   currentDir != targetDir  →  Phase 1: ramp down, then flip pins
//   currentDir == targetDir  →  Phase 2: ramp back up to targetLogicalSpeed
//
// Phase 1 — decrement currentSpeed by 1 per rampDelayMs tick.
//           When currentSpeed enters the deadzone (≤ minPWM) it snaps to 0
//           in one step to avoid stalling the motor mid-deadzone.
//           Once at 0 the direction pins are flipped, currentDir is updated,
//           and currentSpeed jumps to minPWM to immediately clear the deadzone
//           on the first powered step.  directionChangePending stays true so
//           Phase 2 begins on the very next tick.
//
// Phase 2 — increment currentSpeed by 1 per tick until targetLogicalSpeed is
//           reached, then clear directionChangePending.
//
// All other motor control (speed changes, stop, start from rest) is handled
// immediately inside callback() — this function is not involved in those paths.

void handleRamp() {
  if (!directionChangePending) return;

  unsigned long now = millis();
  if (now - lastRampTime < (unsigned long)rampDelayMs) return;
  lastRampTime = now;

  if (currentDir != targetDir) {
    // ── Phase 1: ramp down ────────────────────────────────────────────────
    if (currentSpeed <= minPWM) {
      currentSpeed = 0;           // snap through deadzone in one step
    } else {
      currentSpeed--;
    }
    ledcWrite(enable1Pin, currentSpeed);
    dirtyFlags |= FLAG_PWM;       // Mark PWM as dirty

    if (currentSpeed == 0) {
      // Motor fully stopped — safe to flip direction pins.
      Serial.printf("🔄 Relay flip → %s\n", directionToStr(targetDir));
      applyDirectionPins(targetDir);
      currentDir = targetDir;     // Phase 2 begins next tick
      dirtyFlags |= FLAG_DIR;     // Mark Direction as dirty

      // Jump immediately to minPWM so the motor starts turning without
      // creeping through the deadzone on the first powered step.
      if (targetLogicalSpeed > 0) {
        currentSpeed = minPWM;
        ledcWrite(enable1Pin, currentSpeed);
        dirtyFlags |= FLAG_PWM;   // Mark PWM as dirty
      }
    }

  } else {
    // ── Phase 2: ramp up ──────────────────────────────────────────────────
    if (currentSpeed < targetLogicalSpeed) {
      currentSpeed++;
      ledcWrite(enable1Pin, currentSpeed);
      dirtyFlags |= FLAG_PWM;     // Mark PWM as dirty
    } else {
      // Target reached — ramp complete.
      directionChangePending = false;
    }
  }
}
/*
void handleRamp() {
  if (!directionChangePending) return;

  unsigned long now = millis();
  if (now - lastRampTime < (unsigned long)rampDelayMs) return;
  lastRampTime = now;

  if (currentDir != targetDir) {
    // ── Phase 1: ramp down ────────────────────────────────────────────────
    if (currentSpeed <= minPWM) {
      currentSpeed = 0;           // snap through deadzone in one step
    } else {
      currentSpeed--;
    }
    ledcWrite(enable1Pin, currentSpeed);

    if (currentSpeed == 0) {
      // Motor fully stopped — safe to flip direction pins.
      Serial.printf("🔄 Relay flip → %s\n", directionToStr(targetDir));
      applyDirectionPins(targetDir);
      currentDir = targetDir;     // Phase 2 begins next tick

      // Jump immediately to minPWM so the motor starts turning without
      // creeping through the deadzone on the first powered step.
      if (targetLogicalSpeed > 0) {
        currentSpeed = minPWM;
        ledcWrite(enable1Pin, currentSpeed);
      }
    }

  } else {
    // ── Phase 2: ramp up ──────────────────────────────────────────────────
    if (currentSpeed < targetLogicalSpeed) {
      currentSpeed++;
      ledcWrite(enable1Pin, currentSpeed);
    } else {
      // Target reached — ramp complete.
      directionChangePending = false;
    }
  }
}
*/