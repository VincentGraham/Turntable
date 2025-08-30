// ============================================================
// File: FocusRail.ino  (Nano — Rail Executor)
// Role: Execute primitives from R4 over RS485, report status.
// Pins: PUL+ D4, DIR+ D5, ENA+ D6; Shutter (Opto+) D13; Sensors: FAR D8, CLOSE D9
// RS485: Serial @115200, DE/RE on D2  (Note: uses the Nano's only UART; no Serial Monitor while RS‑485 is connected.)
// Semantics: Positive steps == CLOSER (toward lens). Preserves your expected behavior.
// ============================================================

#include <Arduino.h>
#include <AccelStepper.h>

// RS485
#define RS485_DE_RE 2
#define RS485_BAUD 115200
static inline void rs485TxOn() {
  digitalWrite(RS485_DE_RE, HIGH);
  delayMicroseconds(3);
}
static inline void rs485RxOn() {
  delayMicroseconds(3);
  digitalWrite(RS485_DE_RE, LOW);
}
static void rs485WriteLine_c(const char* s) {
  rs485TxOn();
  Serial.print(s);
  Serial.print('\n');
  Serial.flush();
  rs485RxOn();
}

// Stepper & IO
#define FR_PIN_PUL 4
#define FR_PIN_DIR 5
#define FR_PIN_ENA 6
#define FR_PIN_SHU 13
#define FR_PIN_FAR 8
#define FR_PIN_CLS 9

static const bool ENA_ACTIVE_HIGH = false;
static const bool DIR_CLOSE_HIGH = true;     // choose so that positive steps go CLOSER
static const bool SENSOR_ACTIVE_LOW = true;  // NPN-NO sensors: LOW when triggered

AccelStepper rail(AccelStepper::DRIVER, FR_PIN_PUL, FR_PIN_DIR);
static const float MAX_SPEED = 2000.0;       // steps/s (tune)
static const float ACCEL = 500.0;           // steps/s^2 (tune)
static const float HOME_SPEED = 2000.0;      // steps/s
static const long HOME_BACKOFF_STEPS = 200;  // fixed backoff

// State
enum class FRState : uint8_t { IDLE,
                               MOV,
                               WAIT,
                               SHOT,
                               HOME,
                               BACKOFF,
                               APPROACH,
                               ERR };
static FRState st = FRState::IDLE;
static long railPos = 0;
static int lastErr = 0;
static uint32_t untilMs = 0;

// ENA pin now handled by AccelStepper
static inline void setDirClose(bool close) {
  digitalWrite(FR_PIN_DIR, close ? (DIR_CLOSE_HIGH ? HIGH : LOW) : (DIR_CLOSE_HIGH ? LOW : HIGH));
}
static inline bool sensorClose() {
  int v = digitalRead(FR_PIN_CLS);
  return SENSOR_ACTIVE_LOW ? (v == LOW) : (v == HIGH);
}
static inline bool sensorFar() {
  int v = digitalRead(FR_PIN_FAR);
  return SENSOR_ACTIVE_LOW ? (v == LOW) : (v == HIGH);
}

static void replyST() {
  const char* s = (st == FRState::IDLE ? "IDLE" : st == FRState::MOV     ? "MOV"
                                                : st == FRState::WAIT    ? "WAIT"
                                                : st == FRState::SHOT    ? "SHOT"
                                                : st == FRState::HOME    ? "HOME"
                                                : st == FRState::BACKOFF ? "BACKOFF"
                                                : st == FRState::APPROACH ? "APPROACH"
                                                                         : "ERR");
  char b[48];
  snprintf(b, sizeof(b), "F!ST,%s,%ld,%d", s, railPos, lastErr);
  rs485WriteLine_c(b);
}

static void enterIdleState() {
  st = FRState::IDLE;
  lastErr = 0;
  railPos = rail.currentPosition();
  replyST();
}

// Command handlers
static int parseUInt(const char* p, unsigned* out) {
  char* e = nullptr;
  unsigned v = strtoul(p, &e, 10);
  if (e == p) return 0;
  *out = v;
  return 1;
}
static int parseSLong(const char* p, long* out) {
  char* e = nullptr;
  long v = strtol(p, &e, 10);
  if (e == p) return 0;
  *out = v;
  return 1;
}

static void cmdMove(long steps) {
  setDirClose(steps >= 0);
  rail.move(steps);
  st = FRState::MOV;
  replyST();
}
static void cmdWait(uint16_t ms) {
  untilMs = millis() + (uint32_t)ms;
  st = FRState::WAIT;
  replyST();
}
static void cmdShot(uint16_t ms) {
  pinMode(FR_PIN_SHU, OUTPUT);
  digitalWrite(FR_PIN_SHU, HIGH);
  untilMs = millis() + (uint32_t)ms;
  st = FRState::SHOT;
  replyST();
}
static void cmdHome() {
  if (sensorClose()) {
    // If already at sensor, back off first
    rail.move(-HOME_BACKOFF_STEPS);
    st = FRState::BACKOFF;
    replyST();
    return;
  }
  setDirClose(true);
  rail.setMaxSpeed(HOME_SPEED);
  rail.setSpeed(+HOME_SPEED);
  st = FRState::HOME;
  replyST();
}

static char ibuf[200];
static uint8_t ilen = 0;
static void handleLine(const char* ln) {
  if (!(ln[0] == 'F' && ln[1] == ':')) return;
  const char* cmd = ln + 2;
  if (strcmp(cmd, "?") == 0) {
    replyST();
    return;
  }
  if (st != FRState::IDLE) {
    rs485WriteLine_c("F!ERR,-2");
    return;
  }
  if (cmd[0] == 'M' && cmd[1] == ',') {
    long s = 0;
    if (parseSLong(cmd + 2, &s)) {
      cmdMove(s);
      return;
    }
  }
  if (cmd[0] == 'W' && cmd[1] == ',') {
    unsigned u = 0;
    if (parseUInt(cmd + 2, &u)) {
      cmdWait((uint16_t)u);
      return;
    }
  }
  if (cmd[0] == 'T' && cmd[1] == ',') {
    unsigned u = 0;
    if (parseUInt(cmd + 2, &u)) {
      cmdShot((uint16_t)u);
      return;
    }
  }
  if (strcmp(cmd, "H") == 0) {
    cmdHome();
    return;
  }
  rs485WriteLine_c("F!ERR,-1");
}
// ==== Replace the stepState function in FocusRail.ino with this one ====
// ==== Replace the stepState function in FocusRail.ino with this one ====

static void stepState() {
  switch (st) {
    case FRState::IDLE:
      // Motor always enabled for accuracy
      break;

    case FRState::MOV:
      rail.run();
      if (rail.distanceToGo() == 0) {
        railPos = rail.currentPosition();
        enterIdleState();
      }
      break;

    case FRState::WAIT:
      if ((int32_t)(millis() - untilMs) >= 0) enterIdleState();
      break;

    case FRState::SHOT:
      if ((int32_t)(millis() - untilMs) >= 0) {
        digitalWrite(FR_PIN_SHU, LOW);
        enterIdleState();
      }
      break;

    case FRState::HOME:
      // If the sensor is hit, stop moving and transition to BACKOFF
      if (sensorClose()) {
        rail.stop();
        rail.move(-HOME_BACKOFF_STEPS);
        st = FRState::BACKOFF;
        replyST();
      } else {
        rail.runSpeed();
      }
      break;

    case FRState::BACKOFF:
      rail.run();
      if (rail.distanceToGo() == 0) {
        // After backing off, approach slowly until sensor triggers
        rail.setMaxSpeed(200); // slow speed
        rail.setAcceleration(100);
        setDirClose(true);
        rail.setSpeed(+200);
        st = FRState::APPROACH;
        replyST();
      }
      break;

    case FRState::APPROACH:
      // Slow approach to sensor
      if (sensorClose()) {
        rail.stop();
        rail.setCurrentPosition(0);
        railPos = 0;
        rail.setMaxSpeed(MAX_SPEED);
        rail.setAcceleration(ACCEL);
        enterIdleState();
      } else {
        rail.runSpeed();
      }
      break;

    case FRState::ERR:
    default: break;
  }
}
void setup() {
  pinMode(RS485_DE_RE, OUTPUT);
  rs485RxOn();
  Serial.begin(RS485_BAUD);
  pinMode(FR_PIN_SHU, OUTPUT);
  digitalWrite(FR_PIN_SHU, LOW);
  pinMode(FR_PIN_FAR, INPUT_PULLUP);
  pinMode(FR_PIN_CLS, INPUT_PULLUP);
  rail.setEnablePin(FR_PIN_ENA);
  rail.setPinsInverted(false, false, !ENA_ACTIVE_HIGH);
  rail.enableOutputs();
  delay(50);
  rail.setMinPulseWidth(3);
  rail.setMaxSpeed(MAX_SPEED);
  rail.setAcceleration(ACCEL);
  setDirClose(true);
  cmdHome();
}

void loop() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n') {
      if (ilen > 0) {
        ibuf[ilen] = '\0';  // Use the standard null terminator
        handleLine(ibuf);
      }
      ilen = 0;
    } else {
      if (ilen < sizeof(ibuf) - 1) {
        ibuf[ilen++] = ch;
      }
    }
  }
  stepState();
}
