#include <Servo.h>
#include <string.h>

Servo base, fArm, rArm, claw;
Servo *const axes[] = {&base, &rArm, &fArm, &claw};

const int baseMin = 0, baseMax = 180;
const int rArmMin = 0, rArmMax = 180;
const int fArmMin = 0, fArmMax = 120;
const int clawMin = 0, clawMax = 100;
const int handUpperLimits[] = {180, 150, 150, 60};

// Original 28-point sequence from sketch_dec25a.
const int autoPoints[][4] = {
{90, 45, 90, 20},
{90, 64, 25, 20},
{77, 64, 25, 20},
{77, 80, 42, 20},
{77, 80, 42, 70},
{77, 45, 90, 70},
{123, 45, 90, 70},
{123, 99, 29, 70},
{123, 99, 29, 20},
{123, 64, 25, 20},
{77, 64, 25, 20},
{77, 94, 36, 20},
{77, 94, 36, 70},
{77, 45, 90, 70},
{123, 45, 90, 70},
{123, 86, 38, 70},
{123, 86, 38, 20},
{123, 64, 25, 20},
{77, 64, 25, 20},
{77, 105, 28, 20},
{77, 105, 28, 70},
{77, 45, 90, 70},
{123, 45, 90, 70},
{123, 74, 45, 70},
{123, 74, 45, 20},
{123, 64, 25, 20},
{90, 64, 25, 20},
{90, 45, 90, 20}
};

const int moveDelay = 25;
const int stepInterval = 600;
const int transitionDelay = 1000;
const int totalPoints = sizeof(autoPoints) / sizeof(autoPoints[0]);
const int transitionPos[4] = {90, 64, 25, 20};
const int initPos[4] = {90, 64, 25, 20};

enum Mode { IDLE, AUTO, STEP, HAND, RETURNING };
Mode currentMode = IDLE;
int currentPoint = 0;
unsigned long lastStepTime = 0;

char lineBuffer[40];
byte lineLength = 0;
bool discardLine = false;
unsigned long lastByteTime = 0;
const unsigned long SERIAL_GAP = 300;
const unsigned long HAND_TIMEOUT = 850;

int handAxis = -1;
int handTarget = 0;
unsigned long handLastStep = 0;
unsigned long handLastContact = 0;

void moveToPos(int baseP, int rArmP, int fArmP, int clawP);
void moveServo(Servo &servo, char name, int to, int stepDelay);

const __FlashStringHelper *modeName() {
  switch (currentMode) {
    case AUTO: return F("AUTO");
    case STEP: return F("STEP");
    case HAND: return F("HAND");
    case RETURNING: return F("RETURNING");
    default: return F("IDLE");
  }
}

void status(const __FlashStringHelper *event) {
  Serial.print(F("@MEARM,1,"));
  Serial.print(modeName());
  for (byte i = 0; i < 4; i++) {
    Serial.print(',');
    Serial.print(axes[i]->read());
  }
  Serial.print(',');
  Serial.print(currentPoint);
  Serial.print(',');
  Serial.print(totalPoints);
  Serial.print(',');
  Serial.println(event);
}

bool atPose(const int position[4]) {
  for (byte i = 0; i < 4; i++) {
    if (axes[i]->read() != position[i]) return false;
  }
  return true;
}

void discardWaitingInput() {
  while (Serial.available() > 0) Serial.read();
}

void enterHand() {
  // Discard anything sent before the manual-mode acknowledgement.
  discardWaitingInput();
  handAxis = -1;
  handLastContact = millis();
  currentMode = HAND;
  status(F("HAND_READY"));
}

void originalReturn(bool enterHandAfter) {
  handAxis = -1;
  currentMode = RETURNING;
  currentPoint = 0;
  status(F("RETURNING"));
  moveToPos(transitionPos[0], transitionPos[1], transitionPos[2], transitionPos[3]);
  delay(transitionDelay);
  moveToPos(initPos[0], initPos[1], initPos[2], initPos[3]);
  if (enterHandAfter) {
    enterHand();
  } else {
    discardWaitingInput();
    currentMode = IDLE;
    status(F("HOME_DONE"));
  }
}

void executeSinglePoint() {
  const int *point = autoPoints[currentPoint];
  moveToPos(point[0], point[1], point[2], point[3]);
  currentPoint++;
  if (currentPoint == totalPoints) {
    currentMode = IDLE;
    status(F("AUTO_DONE"));
    currentPoint = 0;
  } else {
    status(F("POINT_DONE"));
  }
}

void startAuto(bool legacy) {
  bool handAtHome = !legacy && currentMode == HAND && atPose(initPos);
  if ((currentMode != IDLE && !handAtHome) || handAxis >= 0) {
    status(F("ERR_MODE"));
    return;
  }
  if (!legacy && !(atPose(initPos) || atPose(autoPoints[totalPoints - 1]))) {
    status(F("ERR_START_POSE"));
    return;
  }
  currentPoint = 0;
  currentMode = AUTO;
  status(F("AUTO_START"));
}

void stepAuto() {
  if (currentMode == IDLE) {
    currentPoint = 0;
    currentMode = STEP;
    status(F("STEP_READY"));
  } else if (currentMode == STEP) {
    executeSinglePoint();
  } else {
    status(F("ERR_MODE"));
  }
}

// Only the two exact entries drawn from original, empty-claw trajectory segments.
// The PC requires operator verification of either route before requesting it.
void emptyClawReturn(byte routePoint) {
  if (currentMode != HAND || handAxis >= 0) {
    status(F("ERR_MODE"));
    return;
  }
  if (!atPose(autoPoints[routePoint])) {
    status(F("ERR_RETURN_POSE"));
    return;
  }
  currentMode = RETURNING;
  status(F("RETURNING"));
  moveToPos(initPos[0], initPos[1], initPos[2], initPos[3]);
  delay(stepInterval);
  discardWaitingInput();
  currentMode = IDLE;
  status(F("HOME_DONE"));
}

bool parseAngles(const char *text, int values[4]) {
  for (byte i = 0; i < 4; i++) {
    if (*text < '0' || *text > '9') return false;
    int value = 0;
    byte digits = 0;
    while (*text >= '0' && *text <= '9') {
      if (++digits > 3) return false;
      value = value * 10 + (*text++ - '0');
    }
    if (value > handUpperLimits[i]) return false;
    values[i] = value;
    if (*text != (i < 3 ? ',' : '\0')) return false;
    if (i < 3) text++;
  }
  return true;
}

void startHandMove(const char *text) {
  if (currentMode != HAND || handAxis >= 0) {
    status(F("ERR_MODE"));
    return;
  }
  int target[4];
  if (!parseAngles(text, target)) {
    status(F("ERR_ANGLES"));
    return;
  }
  int changed = -1;
  for (byte i = 0; i < 4; i++) {
    if (axes[i]->read() != target[i]) {
      if (changed >= 0) {
        status(F("ERR_SINGLE_AXIS"));
        return;
      }
      changed = i;
    }
  }
  handLastContact = millis();
  if (changed < 0) {
    status(F("MOVE_DONE"));
    return;
  }
  handAxis = changed;
  handTarget = target[changed];
  handLastStep = millis() - moveDelay;
}

void command(const char *text) {
  if (strcmp(text, "@HELLO") == 0 || strcmp(text, "@STATUS") == 0) {
    status(handAxis >= 0 ? F("MOVING") : F("STATUS"));
  } else if (strcmp(text, "1") == 0 || strcmp(text, "@AUTO") == 0) {
    startAuto(text[0] == '1');
  } else if (strcmp(text, "2") == 0 || strcmp(text, "@STEP") == 0) {
    stepAuto();
  } else if (strcmp(text, "3") == 0 || strcmp(text, "@STOP_HOME") == 0) {
    if (currentMode == HAND) {
      status(F("ERR_USE_EMPTY_RETURN"));
    } else {
      originalReturn(false);
    }
  } else if (strcmp(text, "@HAND") == 0) {
    if (currentMode == AUTO || currentMode == STEP) originalReturn(true);
    else enterHand();
  } else if (strcmp(text, "@HOME,A") == 0) {
    emptyClawReturn(0);
  } else if (strcmp(text, "@HOME,B") == 0) {
    emptyClawReturn(25);
  } else if (strcmp(text, "@HOLD") == 0) {
    if (currentMode == HAND) {
      handAxis = -1;
      status(F("HOLD"));
    } else {
      status(F("ERR_MODE"));
    }
  } else if (strcmp(text, "@KEEP") == 0) {
    if (currentMode == HAND) handLastContact = millis();
  } else if (strncmp(text, "@MOVE,", 6) == 0) {
    startHandMove(text + 6);
  } else {
    status(F("ERR_COMMAND"));
  }
}

void readSerialLines() {
  if (lineLength && millis() - lastByteTime > SERIAL_GAP) {
    lineLength = 0;
    discardLine = true;
  }
  for (byte count = 0; count < 64 && Serial.available() > 0; count++) {
    char ch = char(Serial.read());
    lastByteTime = millis();
    if (ch == '\n') {
      if (!discardLine && lineLength) {
        if (lineBuffer[lineLength - 1] == '\r') lineLength--;
        lineBuffer[lineLength] = '\0';
        if (lineLength) command(lineBuffer);
      }
      lineLength = 0;
      discardLine = false;
    } else if (!discardLine) {
      if (lineLength >= sizeof(lineBuffer) - 1 || ch == '\0') discardLine = true;
      else lineBuffer[lineLength++] = ch;
    }
  }
}

void serviceHand() {
  if (handAxis < 0) return;
  unsigned long now = millis();
  if (now - handLastContact >= HAND_TIMEOUT) {
    handAxis = -1;
    status(F("HAND_TIMEOUT"));
    return;
  }
  if (now - handLastStep < moveDelay) return;
  Servo &servo = *axes[handAxis];
  int angle = servo.read();
  int next = angle + (angle < handTarget ? 1 : -1);
  servo.write(next);
  handLastStep = now;
  if (next == handTarget) {
    handAxis = -1;
    status(F("MOVE_DONE"));
  }
}

void setup() {
  Serial.begin(9600);
  delay(500);
  base.attach(11); delay(100);
  rArm.attach(10); delay(100);
  fArm.attach(9); delay(100);
  claw.attach(6); delay(100);
  moveToPos(initPos[0], initPos[1], initPos[2], initPos[3]);
  delay(500);
  Serial.println(F("MeArm  1:auto  2:step  3:stop and return (New Line)"));
  status(F("BOOT"));
}

void loop() {
  readSerialLines();
  if (currentMode == AUTO && (!lineLength || discardLine) &&
      millis() - lastStepTime >= stepInterval) {
    executeSinglePoint();
    lastStepTime = millis();
  } else if (currentMode == HAND) {
    serviceHand();
  }
}

void moveToPos(int baseP, int rArmP, int fArmP, int clawP) {
  baseP = constrain(baseP, baseMin, baseMax);
  rArmP = constrain(rArmP, rArmMin, rArmMax);
  fArmP = constrain(fArmP, fArmMin, fArmMax);
  clawP = constrain(clawP, clawMin, clawMax);

  int fDelay = moveDelay;
  if(fArm.read()>60 && fArmP <=50) fDelay +=10;

  moveServo(base,'b',baseP,moveDelay);
  moveServo(rArm,'r',rArmP,moveDelay);
  moveServo(fArm,'f',fArmP,fDelay);
  moveServo(claw,'c',clawP,moveDelay);
}

void moveServo(Servo &s, char n, int to, int d) {
  int from = s.read();
  if(from <= to){
    for(int i=from;i<=to;i++){ s.write(i); delay(d); }
  }else{
    for(int i=from;i>=to;i--){ s.write(i); delay(d); }
  }
}
