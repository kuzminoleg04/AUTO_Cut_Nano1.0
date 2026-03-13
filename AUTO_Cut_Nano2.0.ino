#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);

// encoder
const int pinA = 2;
const int pinB = 3;
volatile int32_t pulseCount = 0;

// If your encoder only has one signal wire, set this to false (uses pinA only).
const bool encoderUseQuadrature = true;

// Flip this if the length counts down when you move forward.
const bool encoderInvertDirection = false;

// Extra glitch filter (full-step decoder already rejects many bounces).
// Keep this small; too large will miss counts at high speed.
const uint16_t encoderMinEdgeUs = 50;

// Full-step (bounce-resistant) quadrature decoder state machine (Ben Buxton style).
// Emits +1 / -1 once per full quadrature cycle (keeps calibration similar to "A RISING" counting).
enum : uint8_t {
  R_START = 0x0,
  R_CW_FINAL = 0x1,
  R_CW_BEGIN = 0x2,
  R_CW_NEXT = 0x3,
  R_CCW_BEGIN = 0x4,
  R_CCW_FINAL = 0x5,
  R_CCW_NEXT = 0x6,
  DIR_NONE = 0x0,
  DIR_CW = 0x10,
  DIR_CCW = 0x20,
};

const uint8_t encoderTTable[7][4] = {
  // R_START
  {R_START, R_CW_BEGIN, R_CCW_BEGIN, R_START},
  // R_CW_FINAL
  {R_CW_NEXT, R_START, R_CW_FINAL, R_START | DIR_CW},
  // R_CW_BEGIN
  {R_CW_NEXT, R_CW_BEGIN, R_START, R_START},
  // R_CW_NEXT
  {R_CW_NEXT, R_CW_BEGIN, R_CW_FINAL, R_START},
  // R_CCW_BEGIN
  {R_CCW_NEXT, R_START, R_CCW_BEGIN, R_START},
  // R_CCW_FINAL
  {R_CCW_NEXT, R_CCW_FINAL, R_START, R_START | DIR_CCW},
  // R_CCW_NEXT
  {R_CCW_NEXT, R_CCW_FINAL, R_CCW_BEGIN, R_START},
};

volatile uint8_t encoderState = R_START;
volatile uint32_t encoderLastEdgeUs = 0;

// buttons
const int btnUp = 4;
const int btnDown = 5;
const int btnReset = 8;
const int btnHold = 9;

// outputs
const int relayPin = 10;
const int motorPin = 11;
const int ledPin = 12;

// machine parameters
float wheelDiameterMM = 50.0;
float mmPerPulse = (3.14159 * wheelDiameterMM) / 20.0;

// settings
int targetCM = 10;
int targetPieces = 0;
int piecesDone = 0;
int piecesRemaining = 0;

// cut time
int cutTimeSec = 2;
unsigned long cutRelayOnMs = 2000;
unsigned long cutStopMs = 3000;

// states
bool paused = false;
bool cutting = false;

bool editPiecesMode = false;
bool editCutTimeMode = false;

unsigned long cutStart = 0;

// debounce
unsigned long lastButtonTime = 0;
const int debounceDelay = 200;

static inline uint8_t readEncoderAB() {
  // Return bits as: bit0=A, bit1=B
#if defined(__AVR_ATmega328P__)
  // Nano (ATmega328P): D2=PD2, D3=PD3
  uint8_t pind = PIND;
  uint8_t a = (pind >> 2) & 0x01;
  uint8_t b = (pind >> 3) & 0x01;
  return (b << 1) | a;
#else
  uint8_t a = (digitalRead(pinA) == HIGH) ? 1 : 0;
  uint8_t b = (digitalRead(pinB) == HIGH) ? 1 : 0;
  return (b << 1) | a;
#endif
}

void handleEncoderChange() {
  uint32_t now = micros();
  if ((uint32_t)(now - encoderLastEdgeUs) < encoderMinEdgeUs) return;
  encoderLastEdgeUs = now;

  uint8_t ab = readEncoderAB();
  encoderState = encoderTTable[encoderState & 0x0F][ab];

  uint8_t dir = encoderState & 0x30;
  if (dir == DIR_CW) pulseCount += encoderInvertDirection ? -1 : 1;
  else if (dir == DIR_CCW) pulseCount += encoderInvertDirection ? 1 : -1;
}

void handleEncoderAOnly() {
  uint32_t now = micros();
  if ((uint32_t)(now - encoderLastEdgeUs) < encoderMinEdgeUs) return;
  encoderLastEdgeUs = now;
  pulseCount += encoderInvertDirection ? -1 : 1;
}

int32_t getPulseCount() {
  noInterrupts();
  int32_t count = pulseCount;
  interrupts();
  return count;
}

float getLengthCM() {
  return (getPulseCount() * mmPerPulse) / 10.0;
}

void resetEncoder() {
  noInterrupts();
  pulseCount = 0;
  encoderState = R_START;
  encoderLastEdgeUs = 0;
  interrupts();
}

bool buttonPressed(int pin) {
  if (digitalRead(pin) == LOW && millis() - lastButtonTime > debounceDelay) {
    lastButtonTime = millis();
    return true;
  }
  return false;
}

void setup() {

  lcd.init();
  lcd.backlight();

  pinMode(pinA, INPUT_PULLUP);
  pinMode(pinB, INPUT_PULLUP);
  

  pinMode(btnUp, INPUT_PULLUP);
  pinMode(btnDown, INPUT_PULLUP);
  pinMode(btnReset, INPUT_PULLUP);
  pinMode(btnHold, INPUT_PULLUP);

  pinMode(relayPin, OUTPUT);
  pinMode(motorPin, OUTPUT);
  pinMode(ledPin, OUTPUT);

  digitalWrite(motorPin, HIGH);

  if (encoderUseQuadrature) {
    attachInterrupt(digitalPinToInterrupt(pinA), handleEncoderChange, CHANGE);
    attachInterrupt(digitalPinToInterrupt(pinB), handleEncoderChange, CHANGE);
  } else {
    attachInterrupt(digitalPinToInterrupt(pinA), handleEncoderAOnly, RISING);
  }

  piecesRemaining = targetPieces;

  lcd.print("AUTO CUTTER");
  delay(1200);
  lcd.clear();
}

void loop() {

  unsigned long now = millis();

  cutRelayOnMs = cutTimeSec * 1000;
  cutStopMs = cutRelayOnMs + 1000;

  float currentCM = getLengthCM();

  // UP button
  if (buttonPressed(btnUp)) {

    if (editPiecesMode) {
      targetPieces++;
      piecesRemaining = targetPieces;
      piecesDone = 0;
    }

    else if (editCutTimeMode) {
      cutTimeSec++;
      if (cutTimeSec > 10) cutTimeSec = 1;
    }

    else {
      targetCM++;
      if (targetCM > 500) targetCM = 1;
    }
  }

  // DOWN button
  if (buttonPressed(btnDown)) {

    if (editPiecesMode) {
      targetPieces--;
if(targetPieces < 0) targetPieces = 0;

piecesRemaining = targetPieces;
piecesDone = 0;
    }

    else if (editCutTimeMode) {
      cutTimeSec--;
      if (cutTimeSec < 1) cutTimeSec = 10;
    }

    else {
      targetCM--;
      if (targetCM < 1) targetCM = 1;
    }
  }

  // HOLD button
  static unsigned long holdStart = 0;

  if (digitalRead(btnHold) == LOW) {

    if (holdStart == 0)
      holdStart = now;

    if (now - holdStart > 1200) {

      if (!editPiecesMode && !editCutTimeMode)
        editPiecesMode = true;

      else if (editPiecesMode) {
        editPiecesMode = false;
        editCutTimeMode = true;
      }

      else
        editCutTimeMode = false;

      holdStart = 0;
      lcd.clear();
    }
  } else holdStart = 0;

  // RESET
  if (buttonPressed(btnReset)) {
    resetEncoder();
    piecesDone = 0;
    piecesRemaining = targetPieces;
     paused = false;
  }

  // auto cut
  if (!paused && !cutting) {
    if (currentCM >= targetCM) {

      cutting = true;
      cutStart = now;

      digitalWrite(motorPin, LOW);
      digitalWrite(relayPin, HIGH);
    }
  }

  if (cutting) {

    if (now - cutStart > cutRelayOnMs)
      digitalWrite(relayPin, LOW);

    if (now - cutStart > cutStopMs) {

      cutting = false;

      piecesDone++;

      if (targetPieces > 0) {
       if(targetPieces > 0)
{
  piecesRemaining--;

  if(piecesRemaining <= 0)
  {
    piecesRemaining = 0;
    paused = true;
  }
}
        if (piecesRemaining <= 0) paused = true;
      }

      resetEncoder();

      digitalWrite(motorPin, HIGH);
    }
  }

  digitalWrite(ledPin, cutting);

  // LCD display
  lcd.setCursor(0, 0);
  lcd.print("L:");
  lcd.print(targetCM);
  lcd.print("cm ");

  lcd.print("PC:");

  if (targetPieces == 0)
    lcd.print("INF ");
  else
    lcd.print(piecesRemaining);

 lcd.setCursor(0,1);

if(editPiecesMode)
{
    lcd.print("SET PCS:");
    lcd.print(targetPieces);
    lcd.print("   ");
}
else if(editCutTimeMode)
{
    lcd.print("CUT TIME:");
    lcd.print(cutTimeSec);
    lcd.print("s   ");
}
else if(paused)
{
    lcd.print("PAUSED ");
    lcd.print("DONE:");
    lcd.print(piecesDone);
    lcd.print("   ");
}
else if(cutting)
{
    lcd.print("CUTTING ");
    lcd.print("DONE:");
    lcd.print(piecesDone);
    lcd.print("   ");
}
else
{
    lcd.print("NOW:");
    lcd.print(currentCM,1);
    lcd.print("cm ");
    lcd.print("DONE:");
    lcd.print(piecesDone);
    lcd.print("   ");
  }
}
