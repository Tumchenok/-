#include <Servo.h>

const int STEP_PINS[4] = {22, 23, 24, 25};

const int CALL_BTN_PINS[4]  = {26, 27, 28, 29};
const int CABIN_BTN_PINS[4] = {30, 31, 32, 33};

const int STOP_BTN_PIN    = 34;
const int LIMIT_SW_PIN    = 35;

const int SEG_PINS[7]     = {36, 37, 38, 39, 40, 41, 42};

const int LED_UP_PIN      = 43;
const int LED_DOWN_PIN    = 44;
const int BUZZER_PIN      = 8;

const int SERVO_PIN       = 9;
const int TRIG_PIN        = 10;
const int ECHO_PIN        = 11;

const int NUM_FLOORS       = 4;
const long STEPS_PER_FLOOR = 200;
const int DOOR_CLOSED_POS  = 0;
const int DOOR_OPEN_POS    = 90;
const int OBSTACLE_DIST_CM = 20;

enum ElevatorState {
  HOMING,
  IDLE,
  MOVING_UP,
  MOVING_DOWN,
  DOORS_OPENING,
  DOORS_OPEN,
  DOORS_CLOSING,
  EMERGENCY_STOP
};

ElevatorState currentState = HOMING;
Servo doorServo;

long currentStepPos = 0;
int currentFloor = 1;
int targetFloor = 1;
int lastDirection = 0;

bool floorRequests[NUM_FLOORS] = {false, false, false, false};

unsigned long stateTimer = 0;
unsigned long lastStepMicros = 0;
int stepIndex = 0;
int currentDoorAngle = DOOR_CLOSED_POS;

const byte DIGIT_PATTERNS[6][7] = {
  {0, 1, 1, 0, 0, 0, 0},
  {1, 1, 0, 1, 1, 0, 1},
  {1, 1, 1, 1, 0, 0, 1},
  {0, 1, 1, 0, 0, 1, 1},
  {1, 0, 0, 1, 1, 1, 1},
  {0, 0, 0, 0, 0, 0, 1}
};

const int STEP_SEQ[4][4] = {
  {1, 0, 0, 0},
  {0, 1, 0, 0},
  {0, 0, 1, 0},
  {0, 0, 0, 1}
};

void setup() {
  Serial.begin(9600);

  for (int i = 0; i < 4; i++) {
    pinMode(STEP_PINS[i], OUTPUT);
    pinMode(CALL_BTN_PINS[i], INPUT_PULLUP);
    pinMode(CABIN_BTN_PINS[i], INPUT_PULLUP);
  }

  pinMode(STOP_BTN_PIN, INPUT_PULLUP);
  pinMode(LIMIT_SW_PIN, INPUT_PULLUP);

  for (int i = 0; i < 7; i++) {
    pinMode(SEG_PINS[i], OUTPUT);
  }

  pinMode(LED_UP_PIN, OUTPUT);
  pinMode(LED_DOWN_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  doorServo.attach(SERVO_PIN);
  doorServo.write(DOOR_CLOSED_POS);

  displaySymbol(5);
  Serial.println(F("EVENT: HOMING started"));
}

void loop() {
  checkEmergencyButton();
  readButtons();
  readUART();
  updateIndicators();

  switch (currentState) {
    case HOMING:
      handleHoming();
      break;
    case IDLE:
      handleIdle();
      break;
    case MOVING_UP:
      handleMoving(1);
      break;
    case MOVING_DOWN:
      handleMoving(-1);
      break;
    case DOORS_OPENING:
      handleDoorsOpening();
      break;
    case DOORS_OPEN:
      handleDoorsOpen();
      break;
    case DOORS_CLOSING:
      handleDoorsClosing();
      break;
    case EMERGENCY_STOP:
      break;
  }
}

void handleHoming() {
  if (currentDoorAngle != DOOR_CLOSED_POS) {
    currentDoorAngle = DOOR_CLOSED_POS;
    doorServo.write(DOOR_CLOSED_POS);
    return;
  }

  if (digitalRead(LIMIT_SW_PIN) == LOW) {
    stopMotor();
    currentStepPos = 0;
    currentFloor = 1;
    targetFloor = 1;
    playGong();
    Serial.println(F("EVENT: HOMING complete, arrived at floor 1"));
    currentState = IDLE;
  } else {
    stepMotor(-1, 8000);
  }
}

void handleIdle() {
  stopMotor();
  lastDirection = 0;

  if (floorRequests[currentFloor - 1]) {
    floorRequests[currentFloor - 1] = false;
    startOpeningDoors();
    return;
  }

  int nextFloor = findNextFloor();
  if (nextFloor != -1 && currentDoorAngle == DOOR_CLOSED_POS) {
    targetFloor = nextFloor;
    if (targetFloor > currentFloor) {
      currentState = MOVING_UP;
    } else if (targetFloor < currentFloor) {
      currentState = MOVING_DOWN;
    }
  }
}

void handleMoving(int dir) {
  if (currentDoorAngle != DOOR_CLOSED_POS) {
    stopMotor();
    currentState = DOORS_CLOSING;
    return;
  }

  lastDirection = dir;
  long targetStepPos = (long)(targetFloor - 1) * STEPS_PER_FLOOR;
  long distToTarget = abs(targetStepPos - currentStepPos);

  long currentFloorBase = (long)(currentFloor - 1) * STEPS_PER_FLOOR;
  long distFromStart = abs(currentStepPos - currentFloorBase);
  long rampDist = min(distToTarget, distFromStart);
  
  unsigned long stepInterval = 3500;
  if (rampDist < 50) {
    stepInterval = map(rampDist, 0, 50, 9000, 3500);
  }

  if (stepMotor(dir, stepInterval)) {
    currentStepPos += dir;

    if (currentStepPos % STEPS_PER_FLOOR == 0) {
      currentFloor = (currentStepPos / STEPS_PER_FLOOR) + 1;

      if (floorRequests[currentFloor - 1]) {
        stopMotor();
        floorRequests[currentFloor - 1] = false;
        playGong();
        Serial.print(F("EVENT: Arrived at floor "));
        Serial.println(currentFloor);
        startOpeningDoors();
        return;
      }
    }

    if (currentStepPos == targetStepPos) {
      stopMotor();
      currentFloor = targetFloor;
      floorRequests[currentFloor - 1] = false;
      playGong();
      Serial.print(F("EVENT: Arrived at floor "));
      Serial.println(currentFloor);
      startOpeningDoors();
    }
  }
}

void startOpeningDoors() {
  currentState = DOORS_OPENING;
  stateTimer = millis();
  Serial.println(F("EVENT: Doors opening"));
}

void handleDoorsOpening() {
  if (millis() - stateTimer >= 15) {
    stateTimer = millis();
    if (currentDoorAngle < DOOR_OPEN_POS) {
      currentDoorAngle += 3;
      doorServo.write(currentDoorAngle);
    } else {
      currentState = DOORS_OPEN;
      stateTimer = millis();
      Serial.println(F("EVENT: Doors open (waiting 3s)"));
    }
  }
}

void handleDoorsOpen() {
  if (measureDistanceCM() < OBSTACLE_DIST_CM) {
    stateTimer = millis();
  }

  if (millis() - stateTimer >= 3000) {
    currentState = DOORS_CLOSING;
    stateTimer = millis();
    Serial.println(F("EVENT: Doors closing"));
  }
}

void handleDoorsClosing() {
  if (measureDistanceCM() < OBSTACLE_DIST_CM) {
    Serial.println(F("EVENT: Obstacle < 20cm! Reopening doors"));
    tone(BUZZER_PIN, 1000, 150);
    currentState = DOORS_OPENING;
    return;
  }

  if (millis() - stateTimer >= 15) {
    stateTimer = millis();
    if (currentDoorAngle > DOOR_CLOSED_POS) {
      currentDoorAngle -= 3;
      doorServo.write(currentDoorAngle);
    } else {
      currentDoorAngle = DOOR_CLOSED_POS;
      Serial.println(F("EVENT: Doors closed"));
      int next = findNextFloor();
      if (next != -1 && currentDoorAngle == DOOR_CLOSED_POS) {
        targetFloor = next;
        currentState = (targetFloor > currentFloor) ? MOVING_UP : MOVING_DOWN;
      } else {
        currentState = IDLE;
      }
    }
  }
}

int findNextFloor() {
  if (lastDirection >= 0) {
    for (int f = currentFloor; f <= NUM_FLOORS; f++) {
      if (floorRequests[f - 1]) return f;
    }
  }
  if (lastDirection <= 0) {
    for (int f = currentFloor; f >= 1; f--) {
      if (floorRequests[f - 1]) return f;
    }
  }
  for (int f = 1; f <= NUM_FLOORS; f++) {
    if (floorRequests[f - 1]) return f;
  }
  return -1;
}

bool stepMotor(int dir, unsigned long intervalMicros) {
  if (micros() - lastStepMicros >= intervalMicros) {
    lastStepMicros = micros();
    stepIndex = (stepIndex + dir + 4) % 4;
    for (int i = 0; i < 4; i++) {
      digitalWrite(STEP_PINS[i], STEP_SEQ[stepIndex][i]);
    }
    return true;
  }
  return false;
}

void stopMotor() {
  for (int i = 0; i < 4; i++) {
    digitalWrite(STEP_PINS[i], LOW);
  }
}

long measureDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 60000);
  if (duration == 0) return 999;
  return duration * 0.034 / 2;
}

void checkEmergencyButton() {
  if (digitalRead(STOP_BTN_PIN) == LOW && currentState != EMERGENCY_STOP) {
    stopMotor();
    currentState = EMERGENCY_STOP;
    for (int i = 0; i < NUM_FLOORS; i++) floorRequests[i] = false;
    tone(BUZZER_PIN, 400, 500);
    Serial.println(F("EVENT: EMERGENCY STOP, queue cleared"));
  }
}

void addRequest(int floorNum, const char* source) {
  if (floorNum < 1 || floorNum > NUM_FLOORS) return;
  if (currentState == EMERGENCY_STOP) {
    currentState = IDLE;
    Serial.println(F("EVENT: Emergency reset by new call"));
  }
  if (!floorRequests[floorNum - 1]) {
    floorRequests[floorNum - 1] = true;
    Serial.print(F("EVENT: Call accepted -> Floor "));
    Serial.print(floorNum);
    Serial.print(F(" ("));
    Serial.print(source);
    Serial.println(F(")"));
  }
}

void readButtons() {
  for (int i = 0; i < NUM_FLOORS; i++) {
    if (digitalRead(CALL_BTN_PINS[i]) == LOW) {
      addRequest(i + 1, "Floor Button");
    }
    if (digitalRead(CABIN_BTN_PINS[i]) == LOW) {
      addRequest(i + 1, "Cabin Button");
    }
  }
}

void readUART() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd.startsWith("CALL ")) {
      int f = cmd.substring(5).toInt();
      addRequest(f, "UART");
    } else if (cmd == "STOP") {
      stopMotor();
      currentState = EMERGENCY_STOP;
      for (int i = 0; i < NUM_FLOORS; i++) floorRequests[i] = false;
      tone(BUZZER_PIN, 400, 500);
      Serial.println(F("EVENT: EMERGENCY STOP via UART"));
    }
  }
}

void updateIndicators() {
  if (currentState == EMERGENCY_STOP) {
    displaySymbol(4);
    digitalWrite(LED_UP_PIN, LOW);
    digitalWrite(LED_DOWN_PIN, LOW);
  } else if (currentState == HOMING) {
    displaySymbol(5);
    digitalWrite(LED_UP_PIN, LOW);
    digitalWrite(LED_DOWN_PIN, HIGH);
  } else {
    displaySymbol(currentFloor - 1);
    digitalWrite(LED_UP_PIN, currentState == MOVING_UP ? HIGH : LOW);
    digitalWrite(LED_DOWN_PIN, currentState == MOVING_DOWN ? HIGH : LOW);
  }
}

void displaySymbol(int idx) {
  for (int i = 0; i < 7; i++) {
    digitalWrite(SEG_PINS[i], DIGIT_PATTERNS[idx][i]);
  }
}

void playGong() {
  tone(BUZZER_PIN, 880, 150);
}