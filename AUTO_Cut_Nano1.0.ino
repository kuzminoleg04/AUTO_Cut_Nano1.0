#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// AUTO_Cut_Nano1.0
//
// LCD (I2C):
// - Address: 0x27, 16x2
// - SDA/SCL: Nano A4/A5 (or the dedicated SDA/SCL pins on some boards)
//
// Encoder (counter wheel sensor):
// - Channel A: D2 (interrupt)
// - Channel B: D3 (interrupt)
// - Wheel diameter: wheelDiameterMM (default 50.0)
// - Pulses per revolution: 20 (used in mmPerPulse; adjust to your encoder)
//
// Buttons (wired to GND, using INPUT_PULLUP; pressed = LOW):
// - Target length UP:    D4
// - Target length DOWN:  D5
// - RESET:               D8  (short press resets distance + batch counters)
// - HOLD:                D9  (short press pause/resume; long press toggles SET PCS mode)
//
// Outputs:
// - Cutter relay:        D10 (relayActiveLevel selects active HIGH/LOW)
// - Feed motor relay:    D11 (feedMotorActiveLevel selects active HIGH/LOW)
// - Status LED:          D12
// - Buzzer:              D13

LiquidCrystal_I2C lcd(0x27, 16, 2);

// Encoder pins (must be interrupt-capable on ATmega328P: D2/D3).
const int pinA = 2;
const int pinB = 3;
const bool invertEncoderDirection = false;

// Buttons (wired to GND, using INPUT_PULLUP).
const int btnTargetUp = 4;
const int btnTargetDown = 5;
const int btnResetDist = 8; // per your wiring
const int btnHold = 9;      // per your wiring

// Outputs (pick any free pins; avoid button pins and D2/D3 encoder pins).
const int ledPin = 12;
const int buzzerPin = 13;
const int relayPin = 10;      // Cutter relay control
const int feedMotorPin = 11;  // Feed motor relay control

// Set to HIGH for active-high relay modules, LOW for active-low modules.
const int relayActiveLevel = HIGH;
const int feedMotorActiveLevel = HIGH;

volatile long pulseCount = 0;
float wheelDiameterMM = 50.0;
float mmPerPulse = (3.14159f * wheelDiameterMM) / 20.0f;

int targetCM = 10;
int piecesDone = 0;
int piecesRemaining = 0;
int targetPieces = 0;  // 0 = infinite run

bool paused = false;
bool cutInProgress = false;
bool cutTimeoutFault = false;
bool editPiecesMode = false;
bool batchDoneLatched = false;

unsigned long cutStartMs = 0;
unsigned long lastCutMs = 0;
unsigned long buttonTimer = 0;
unsigned long lastTargetUpPress = 0;
unsigned long lastTargetDownPress = 0;
unsigned long holdPressStartMs = 0;
bool holdWasDown = false;
bool longPressTriggered = false;

const unsigned long debounceMs = 180;
unsigned long cutRelayOnMs = 250;               // Relay ON duration for one cut
unsigned long cutTimeoutMs = 1200;              // Full system stop time during each cut
const unsigned long rearmDelayMs = 150;         // Prevent immediate retrigger after reset
const unsigned long holdLongPressMs = 1200;
const unsigned long cutSafetyTimeoutMs = 30000; // Failsafe max time in cut state
const unsigned long resetLongPressMs = 2000;

void handleEncoder(); // ISR
volatile uint8_t lastABState = 0;
volatile int8_t encStepAccum = 0;

// Robust quadrature decode table. We intentionally convert the 4x transitions into
// a 2x "A edge" count so distance scaling stays closer to the original sketch.
const int8_t encTable[16] = {
  0, -1,  1,  0,
  1,  0,  0, -1,
 -1,  0,  0,  1,
  0,  1, -1,  0
};

long readPulseCountAtomic();
void resetPulseCountAtomic();
float pulsesToCm(long pulses);
void setRelay(bool on);
void setFeedMotor(bool on);
bool pieceGoalReached();
void validateTimingConfig();
void updateFeedMotor(bool goalReached);
void startCut(unsigned long nowMs);
void finishCut(unsigned long nowMs);
void enterCutTimeoutFault();
void handleCutState(unsigned long nowMs);
void processAutoCut(unsigned long nowMs, float currentCM, bool goalReached);
void handleTargetButtons(unsigned long nowMs);
void handleHoldButton(unsigned long nowMs);
void handleResetButton(unsigned long nowMs);
void updateStatusOutputs(unsigned long nowMs, bool goalReached);
void renderDisplay(float currentCM, bool goalReached);

long readPulseCountAtomic() {
  noInterrupts();
  long snapshot = pulseCount;
  interrupts();
  return snapshot;
}

void resetPulseCountAtomic() {
  noInterrupts();
  pulseCount = 0;
  interrupts();
}

float pulsesToCm(long pulses) {
  return (pulses * mmPerPulse) / 10.0f;
}

void setRelay(bool on) {
  digitalWrite(relayPin, on ? relayActiveLevel : !relayActiveLevel);
}

void setFeedMotor(bool on) {
  digitalWrite(feedMotorPin, on ? feedMotorActiveLevel : !feedMotorActiveLevel);
}

bool pieceGoalReached() {
  return (targetPieces > 0) && (piecesRemaining <= 0);
}

void validateTimingConfig() {
  if (cutRelayOnMs < 1) cutRelayOnMs = 1;
  if (cutTimeoutMs < cutRelayOnMs) cutTimeoutMs = cutRelayOnMs;
}

void updateFeedMotor(bool goalReached) {
  bool shouldRun = !paused && !cutInProgress && !cutTimeoutFault && !goalReached;
  setFeedMotor(shouldRun);
}

void startCut(unsigned long nowMs) {
  cutInProgress = true;
  cutTimeoutFault = false;
  cutStartMs = nowMs;
  setFeedMotor(false);  // Always stop feed while cutting
  setRelay(true);
}

void finishCut(unsigned long nowMs) {
  setRelay(false);
  cutInProgress = false;
  lastCutMs = nowMs;
  piecesDone++;
  if (targetPieces > 0 && piecesRemaining > 0) piecesRemaining--;
  if (pieceGoalReached()) {
    paused = true;
    batchDoneLatched = true;
  }

  // Reset measured distance for the next cable piece automatically.
  resetPulseCountAtomic();
}

void enterCutTimeoutFault() {
  setRelay(false);
  setFeedMotor(false);
  cutInProgress = false;
  cutTimeoutFault = true;
  paused = true;
}

void handleCutState(unsigned long nowMs) {
  if (!cutInProgress) return;

  unsigned long elapsed = nowMs - cutStartMs;

  // Failsafe: if cut state hangs too long, latch a fault.
  if (elapsed >= cutSafetyTimeoutMs) {
    enterCutTimeoutFault();
    return;
  }

  // Turn cutter relay OFF after actuator pulse time.
  if (elapsed >= cutRelayOnMs) {
    setRelay(false);
  }

  // Keep whole machine stopped for cutTimeoutMs, then resume cycle.
  if (elapsed >= cutTimeoutMs) {
    finishCut(nowMs);
  }
}

void processAutoCut(unsigned long nowMs, float currentCM, bool goalReached) {
  if (paused || cutInProgress || cutTimeoutFault || goalReached) return;
  if (nowMs - lastCutMs < rearmDelayMs) return;
  if (currentCM >= (float)targetCM) startCut(nowMs);
}

void handleTargetButtons(unsigned long nowMs) {
  if (digitalRead(btnTargetUp) == LOW && nowMs - lastTargetUpPress >= debounceMs) {
    if (editPiecesMode) {
      targetPieces += 1;
      if (targetPieces > 999) targetPieces = 0;
      piecesRemaining = targetPieces;
      piecesDone = 0;
      batchDoneLatched = false;
    } else {
      targetCM += 1;
      if (targetCM > 500) targetCM = 1;
    }
    lastTargetUpPress = nowMs;
    lcd.clear();
  }

  if (digitalRead(btnTargetDown) == LOW && nowMs - lastTargetDownPress >= debounceMs) {
    if (editPiecesMode) {
      if (targetPieces == 0) targetPieces = 999;
      else targetPieces -= 1;
      piecesRemaining = targetPieces;
      piecesDone = 0;
      batchDoneLatched = false;
    } else {
      targetCM -= 1;
      if (targetCM < 1) targetCM = 500;
    }
    lastTargetDownPress = nowMs;
    lcd.clear();
  }
}

void handleHoldButton(unsigned long nowMs) {
  bool holdDown = (digitalRead(btnHold) == LOW);
  if (holdDown && !holdWasDown) {
    holdPressStartMs = nowMs;
  } else if (!holdDown && holdWasDown) {
    unsigned long pressDuration = nowMs - holdPressStartMs;
    if (pressDuration >= holdLongPressMs) {
      editPiecesMode = !editPiecesMode;
      if (editPiecesMode) {
        // When entering edit mode, reset the batch counters to match the new target.
        piecesRemaining = targetPieces;
        piecesDone = 0;
        batchDoneLatched = false;
      }
    } else {
      paused = !paused;
      if (!paused) cutTimeoutFault = false;
      if (!paused && targetPieces > 0 && piecesRemaining <= 0) {
        // Starting a new batch run.
        piecesRemaining = targetPieces;
        piecesDone = 0;
        batchDoneLatched = false;
      }
    }
    lcd.clear();
  }
  holdWasDown = holdDown;
}

void handleResetButton(unsigned long nowMs) {
  if (digitalRead(btnResetDist) == LOW) {
    // On first detection of press: reset distance immediately (more responsive UX).
    if (buttonTimer == 0) {
      buttonTimer = nowMs;
      resetPulseCountAtomic();
      {
        uint8_t pind = PIND;
        uint8_t a = (pind & _BV(PD2)) ? 1 : 0;
        uint8_t b = (pind & _BV(PD3)) ? 1 : 0;
        lastABState = (a << 1) | b;
        encStepAccum = 0;
      }
      // Also reset the "real" piece counter and clear latched states.
      // This matches typical operator expectations for a RESET button.
      piecesDone = 0;
      piecesRemaining = targetPieces;
      paused = false;
      cutTimeoutFault = false;
      cutInProgress = false;
      batchDoneLatched = false;
      setRelay(false);
      setFeedMotor(false);
      lastCutMs = nowMs; // prevent immediate retrigger
      lcd.clear();
    }

    if ((nowMs - buttonTimer > resetLongPressMs) && !longPressTriggered) {
      resetPulseCountAtomic();
      {
        uint8_t pind = PIND;
        uint8_t a = (pind & _BV(PD2)) ? 1 : 0;
        uint8_t b = (pind & _BV(PD3)) ? 1 : 0;
        lastABState = (a << 1) | b;
        encStepAccum = 0;
      }
      piecesDone = 0;
      piecesRemaining = targetPieces;
      cutTimeoutFault = false;
      paused = false;
      batchDoneLatched = false;
      longPressTriggered = true;
      setRelay(false);
      cutInProgress = false;
      lcd.clear();
    }
  } else {
    buttonTimer = 0;
    longPressTriggered = false;
  }
}

void updateStatusOutputs(unsigned long nowMs, bool goalReached) {
  bool alertBlink = ((nowMs / 180) % 2 == 0);
  digitalWrite(ledPin, (cutInProgress || cutTimeoutFault) && alertBlink ? HIGH : LOW);
  digitalWrite(buzzerPin, cutTimeoutFault && alertBlink ? HIGH : LOW);
  updateFeedMotor(goalReached);
}

void renderDisplay(float currentCM, bool goalReached) {
  lcd.setCursor(0, 0);
  lcd.print("L:");
  lcd.print(targetCM);
  lcd.print(" ");
  lcd.print("PC:");
  if (targetPieces == 0) lcd.print("INF");
  else lcd.print(piecesRemaining);
  lcd.print(" ");

  // Button indicators (helps verify wiring): shows 'R' when reset is pressed, 'H' when hold is pressed.
  lcd.setCursor(14, 0);
  lcd.print(digitalRead(btnResetDist) == LOW ? 'R' : ' ');
  lcd.setCursor(15, 0);
  lcd.print(digitalRead(btnHold) == LOW ? 'H' : ' ');

  lcd.setCursor(0, 1);
  if (editPiecesMode) {
    lcd.print("SET PCS:");
    if (targetPieces == 0) lcd.print("INF");
    else lcd.print(targetPieces);
    lcd.print("      ");
  } else if (cutTimeoutFault) {
    lcd.print("CUT TIMEOUT!    ");
  } else if (cutInProgress) {
    lcd.print("CUTTING...      ");
  } else if (goalReached) {
    // Summary: how many pieces and what length.
    lcd.print("DONE ");
    lcd.print(piecesDone);
    lcd.print("x");
    lcd.print(targetCM);
    lcd.print("cm ");
    lcd.print("   ");
  } else if (paused) {
    lcd.print("PAUSED          ");
  } else {
    lcd.print("NOW:");
    lcd.print(currentCM, 1);
    lcd.print("cm ");
    if (targetPieces == 0) lcd.print("INF");
    else {
      lcd.print(piecesDone);
      lcd.print("/");
      lcd.print(targetPieces);
    }
    lcd.print("   ");
  }
}

void setup() {
  lcd.init();
  lcd.backlight();

  pinMode(pinA, INPUT_PULLUP);
  pinMode(pinB, INPUT_PULLUP);
  pinMode(btnTargetUp, INPUT_PULLUP);
  pinMode(btnTargetDown, INPUT_PULLUP);
  pinMode(btnResetDist, INPUT_PULLUP);
  pinMode(btnHold, INPUT_PULLUP);

  pinMode(ledPin, OUTPUT);
  pinMode(buzzerPin, OUTPUT);
  pinMode(relayPin, OUTPUT);
  pinMode(feedMotorPin, OUTPUT);

  setRelay(false);
  setFeedMotor(false);

  digitalWrite(ledPin, HIGH);
  digitalWrite(buzzerPin, HIGH);
  delay(200);
  digitalWrite(ledPin, LOW);
  digitalWrite(buzzerPin, LOW);

  // Initialize encoder state and attach lightweight ISRs on both channels.
  // Using port reads + a decode table makes this resilient to bounce.
  uint8_t pind = PIND;
  uint8_t a = (pind & _BV(PD2)) ? 1 : 0; // D2 = PD2
  uint8_t b = (pind & _BV(PD3)) ? 1 : 0; // D3 = PD3
  lastABState = (a << 1) | b;
  encStepAccum = 0;

  attachInterrupt(digitalPinToInterrupt(pinA), handleEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pinB), handleEncoder, CHANGE);

  lcd.print("AUTO-CUT NANO");
  delay(900);
  lcd.clear();
}

void loop() {
  unsigned long nowMs = millis();
  validateTimingConfig();
  handleCutState(nowMs);

  long pulses = readPulseCountAtomic();
  float currentCM = pulsesToCm(pulses);
  bool goalReached = pieceGoalReached();
  if (goalReached) paused = true;

  processAutoCut(nowMs, currentCM, goalReached);
  handleTargetButtons(nowMs);
  handleHoldButton(nowMs);
  handleResetButton(nowMs);
  updateStatusOutputs(nowMs, goalReached);
  renderDisplay(currentCM, goalReached);
}

void handleEncoder() {
  if (paused || cutInProgress || pieceGoalReached()) return;

  // Fast read of D2/D3 via port register instead of digitalRead().
  // D2 = PD2 (A), D3 = PD3 (B)
  uint8_t pind = PIND;
  uint8_t a = (pind & _BV(PD2)) ? 1 : 0;
  uint8_t b = (pind & _BV(PD3)) ? 1 : 0;
  uint8_t ab = (a << 1) | b;

  uint8_t idx = (lastABState << 2) | ab;
  encStepAccum += encTable[idx];
  lastABState = ab;

  // Map 4x transitions to 2x counts (similar to counting both edges of channel A).
  if (encStepAccum >= 2) {
    pulseCount += invertEncoderDirection ? -1 : 1;
    encStepAccum = 0;
  } else if (encStepAccum <= -2) {
    pulseCount += invertEncoderDirection ? 1 : -1;
    encStepAccum = 0;
  }
}
