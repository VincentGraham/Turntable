// =============================
// Bus: RS485 half‑duplex on Serial1, DE/RE on D2
// Turntable driver: PUL+ D3, DIR+ D4, ENA+ D5, ALM D6 (negatives to GND)
// Talks to:
//   Pendant (device 'P'): sends events (buttons/encoders); receives display lines
//   FocusRail (device 'F'): executes primitives H/M/W/T and status '?'
// =============================

#include <Arduino.h>
#include <AccelStepper.h>

// ---------- RS485 (UNO R4) ----------
#define RS485_DE_RE 2
#define RS485_BAUD 115200

// ---------- Turntable ----------
#define TT_PIN_PUL 4
#define TT_PIN_DIR 5
#define TT_PIN_ENA 6
#define TT_PIN_ALM 7

// ---------- UI / Parameters ----------
// Button IDs
const uint8_t BTN_ID_START_RUN = 1;
const uint8_t BTN_ID_STOP = 2;
const uint8_t BTN_ID_RAIL_HOME = 3;
const uint8_t BTN_ID_NEXT_ANGLE = 4;
const uint8_t BTN_ID_PREV_ANGLE = 5;
const uint8_t BTN_ID_NUDGE_FORWARD = 6;
const uint8_t BTN_ID_NUDGE_BACK = 7;
const uint8_t BTN_ID_CALIBRATE = 8;
const uint8_t BTN_ID_RESET = 9;

const int ENCODER_SHUTTER_STEP_MS = 5;
const int ENCODER_RAIL_STEP_INC = 160;

// ---------- Type Definitions and Global Variables ----------


enum class Enc1Target : uint8_t { Shutter,
                                  FocusPos,
                                  Exposures };
enum class Enc2Target : uint8_t { AngleDeg,
                                  RailStep };

enum class RunState : uint8_t {
  IDLE,
  INITIALIZING,
  CALIBRATION_ADJUST,  // Simplified: Removed CALIBRATION_START
  ROTATE_TO_ANGLE,
  RAIL_PREWAIT,
  RAIL_MOVE,
  RAIL_WAIT_SETTLE,
  RAIL_SHUTTER,
  HOMING_WAIT,
  HOMING_APPLY_BACKOFF,
  DONE
};

struct RailStatus {
  char state[8];
  long pos;
  int err;
};

struct Params {
  uint16_t shutter_ms;
  uint16_t focus_pos;
  uint8_t angle_deg;
  int32_t rail_step;
  uint8_t angles_total;
  uint16_t settle_ms;
  uint16_t exposures;
};

// Global Objects & Variables
AccelStepper ttStepper(AccelStepper::DRIVER, TT_PIN_PUL, TT_PIN_DIR);
static Params cfg = { 50, 5, 9, 0, 40, 100, 1 };
static Enc1Target enc1Target = Enc1Target::Shutter;
static Enc2Target enc2Target = Enc2Target::AngleDeg;
static RunState runState = RunState::IDLE;
static RunState stateAfterHoming = RunState::IDLE;
static RailStatus railSt = { "IDLE", 0, 0 };
static char line0[32] = "", line1[32] = "", line2[32] = "", line3[32] = "";
static char s1buf[200];
static uint8_t s1len = 0;
static long ttCurrentAngleSteps = 0;
static int32_t calibrationBackoffSteps = 0;
static bool cmdIssuedInState = false;
static uint8_t angleIndex = 0;
static uint16_t focusPosIndex = 0;
static uint16_t exposureIndex = 0;
static bool railBusy = false;
static uint32_t railLastUpdateMs = 0;

static const long TT_STEPS_PER_REV = 200 * 4 * 8;
static const double TT_STEPS_PER_DEG = (double)TT_STEPS_PER_REV / 360.0;
static const bool TT_ENA_ACTIVE_HIGH = false;
static const bool TT_DIR_CW_HIGH = false;
static const float TT_MAX_SPEED = 2000.0;
static const float TT_ACCEL = 2000.0;

// Forward declarations for helper functions
void startFullHomingSequence(RunState returnState);
void runLoop();
void refreshDisplay();
void handleLineFromBus(const char* ln);
void pumpSerial1();


// ===================================================================
//                               SETUP
// ===================================================================
void setup() {
  pinMode(RS485_DE_RE, OUTPUT);
  digitalWrite(RS485_DE_RE, LOW);  // Set to RX mode
  Serial.begin(115200);
  Serial1.begin(RS485_BAUD);

  pinMode(TT_PIN_ENA, OUTPUT);
  pinMode(TT_PIN_PUL, OUTPUT);
  pinMode(TT_PIN_DIR, OUTPUT);
  pinMode(TT_PIN_ALM, INPUT_PULLUP);

  digitalWrite(TT_PIN_PUL, LOW);
  digitalWrite(TT_PIN_DIR, LOW);

  ttStepper.setEnablePin(TT_PIN_ENA);
  ttStepper.setPinsInverted(false, false, !TT_ENA_ACTIVE_HIGH);
  ttStepper.enableOutputs();
  delay(50);
  ttStepper.setMinPulseWidth(3);
  ttStepper.setMaxSpeed(TT_MAX_SPEED);
  ttStepper.setAcceleration(TT_ACCEL);
  ttStepper.setCurrentPosition(0);

  // Clear display and start the unified homing sequence.
  // It will return to the INITIALIZING state when done.
  Serial.println("R4: Initializing...");
  startFullHomingSequence(RunState::INITIALIZING);
}

// ===================================================================
//                                LOOP
// ===================================================================
void loop() {
  //Pump serial first to catch any incoming commands
  while (Serial1.available()) {
    char ch = (char)Serial1.read();
    if (ch == '\n') {
      if (s1len > 0) {
        s1buf[s1len] = '\0';
        Serial.print("R4 RX <- ");
        Serial.println(s1buf);
        handleLineFromBus(s1buf);
      }
      s1len = 0;
    } else {
      if (s1len < sizeof(s1buf) - 1) s1buf[s1len++] = ch;
    }
  }

  runLoop();
  refreshDisplay();
}

// ===================================================================
//                           HELPER FUNCTIONS
// ===================================================================

// ---------- RS485 Communication ----------
static inline void rs485TxOn() {
  digitalWrite(RS485_DE_RE, HIGH);
  delayMicroseconds(3);
}
static inline void rs485RxOn() {
  delayMicroseconds(3);
  digitalWrite(RS485_DE_RE, LOW);
}
static void rs485WriteLine_c(const char* s) {
  Serial.print("R4 TX -> ");
  Serial.println(s);

  rs485TxOn();
  Serial1.print(s);
  Serial1.print('\n');
  Serial1.flush();
  rs485RxOn();
}

static void sendFramed_c(char device, const char* payload) {
  char frame[160];
  snprintf(frame, sizeof(frame), "%c:%s", device, payload);
  rs485WriteLine_c(frame);
}

// ---------- Turntable Math & Movement ----------
static long degToSteps(float deg) {
  return lround(deg * TT_STEPS_PER_DEG);
}
static void ttMoveRelative(long steps) {
  ttStepper.move(steps);
}

// ---------- Rail Status & Commands ----------
static bool railIsIdle() {
  return (strcmp(railSt.state, "IDLE") == 0);
}
static void railHome() {
  sendFramed_c('F', "H");
  strcpy(railSt.state, "WAIT");
}
static void railMoveClose(long steps) {
  char b[32];
  snprintf(b, sizeof(b), "M,%ld", steps);
  sendFramed_c('F', b);
  strcpy(railSt.state, "WAIT");
}
static void railWait(uint16_t ms) {
  char b[24];
  snprintf(b, sizeof(b), "W,%u", ms);
  sendFramed_c('F', b);
  strcpy(railSt.state, "WAIT");
}
static void railShutter(uint16_t ms) {
  char b[24];
  snprintf(b, sizeof(b), "T,%u", ms);
  sendFramed_c('F', b);
  strcpy(railSt.state, "WAIT");
}
static void railQuery() {
  sendFramed_c('F', "?");
}

// ---------- Unified Homing Sequence ----------
void startFullHomingSequence(RunState returnState) {
  stateAfterHoming = returnState;
  railHome();
  runState = RunState::HOMING_WAIT;
  cmdIssuedInState = false;
}
// ---------- Display Management ----------
static void pendantDraw(uint8_t line, const char* txt) {
  char b[96];
  snprintf(b, sizeof(b), "D,%u,%s", line, txt);
  sendFramed_c('P', b);
}


void refreshDisplay() {
  char n0[32], n1[32], n2[32], n3[32];

  if (runState == RunState::IDLE) {
    const char* enc1Mode = (enc1Target == Enc1Target::Shutter) ? "Shut" : (enc1Target == Enc1Target::FocusPos) ? "FPos"
                                                                                                               : "Exp";
    const char* enc2Mode = (enc2Target == Enc2Target::AngleDeg) ? "Angle" : "RailStep";
    float coveredDeg = (float)ttCurrentAngleSteps / TT_STEPS_PER_DEG;
    snprintf(n0, sizeof(n0), "Idle Pos:%.0f%c", coveredDeg, 0xB0);
    snprintf(n1, sizeof(n1), "E1:%s E2:%s", enc1Mode, enc2Mode);
    snprintf(n2, sizeof(n2), "Ang:%u%c RStep:%ld", cfg.angle_deg, 0xB0, cfg.rail_step);
    snprintf(n3, sizeof(n3), "F:%u E:%u S:%u", cfg.focus_pos, cfg.exposures, cfg.shutter_ms);
  } else if (runState == RunState::CALIBRATION_ADJUST) {
    snprintf(n0, sizeof(n0), "Calibration Mode");
    snprintf(n1, sizeof(n1), "Adjust Backoff");
    snprintf(n2, sizeof(n2), "Steps: %ld", calibrationBackoffSteps);
    snprintf(n3, sizeof(n3), "Press Calibrate to Save");
  } else {
    snprintf(n0, sizeof(n0), "Run A:%u/%u P:%u/%u", angleIndex, cfg.angles_total, focusPosIndex, cfg.focus_pos);
    snprintf(n1, sizeof(n1), "Exposure: %u / %u", exposureIndex + 1, cfg.exposures);
    snprintf(n2, sizeof(n2), "Rail Pos: %ld", railSt.pos);
    snprintf(n3, sizeof(n3), "Rail St: %s", railSt.state);
  }

  if (strcmp(n0, line0) != 0) {
    strcpy(line0, n0);
    pendantDraw(0, line0);
  }
  if (strcmp(n1, line1) != 0) {
    strcpy(line1, n1);
    pendantDraw(1, line1);
  }
  if (strcmp(n2, line2) != 0) {
    strcpy(line2, n2);
    pendantDraw(2, line2);
  }
  if (strcmp(n3, line3) != 0) {
    strcpy(line3, n3);
    pendantDraw(3, line3);
  }
}


void handleLineFromBus(const char* ln) {
  if (ln[0] == 'F' && ln[1] == '!' && ln[2] == 'S' && ln[3] == 'T' && ln[4] == ',') {
    char state[8];
    long pos = 0;
    int err = 0;
    if (sscanf(ln + 5, "%7[^,],%ld,%d", state, &pos, &err) == 3) {
      strncpy(railSt.state, state, sizeof(railSt.state));
      railSt.state[sizeof(railSt.state) - 1] = '\0';
      railSt.pos = pos;
      railSt.err = err;
      railBusy = !railIsIdle();
      railLastUpdateMs = millis();
    }
    return;
  }

  if (ln[0] == 'P' && ln[1] == '!' && ln[2] == 'E' && ln[3] == ',') {
    unsigned int temp_id = 0;
    int delta = 0;
    if (sscanf(ln + 4, "%u,%d", &temp_id, &delta) == 2) {
      uint8_t id = temp_id;
      if (id == 1) {
        switch (enc1Target) {
          case Enc1Target::Shutter: cfg.shutter_ms = (uint16_t)constrain((int)cfg.shutter_ms + delta * ENCODER_SHUTTER_STEP_MS, 1, 2000); break;
          case Enc1Target::FocusPos: cfg.focus_pos = (uint16_t)constrain((int)cfg.focus_pos + delta, 1, 500); break;
          case Enc1Target::Exposures: cfg.exposures = (uint16_t)constrain((int)cfg.exposures + delta, 1, 100); break;
        }
      } else if (id == 2) {
        if (runState == RunState::CALIBRATION_ADJUST) {
          calibrationBackoffSteps = (int32_t)constrain((long)calibrationBackoffSteps + delta * ENCODER_RAIL_STEP_INC, 0, 20000);
        } else {
          switch (enc2Target) {
            case Enc2Target::AngleDeg: cfg.angle_deg = (uint8_t)constrain((int)cfg.angle_deg + delta, 1, 90); break;
            case Enc2Target::RailStep: cfg.rail_step = (int32_t)constrain((int)cfg.rail_step + delta * ENCODER_RAIL_STEP_INC, -20000, 20000); break;
          }
        }
      }
    }
    return;
  }

  if (ln[0] == 'P' && ln[1] == '!' && ln[2] == 'S' && ln[3] == ',') {
    unsigned int temp_id = 0;
    if (sscanf(ln + 4, "%u", &temp_id) == 1) {
      uint8_t id = temp_id;
      if (id == 1) enc1Target = (Enc1Target)(((uint8_t)enc1Target + 1) % 3);
      if (id == 2) enc2Target = (enc2Target == Enc2Target::AngleDeg) ? Enc2Target::RailStep : Enc2Target::AngleDeg;
    }
    return;
  }

  if (ln[0] == 'P' && ln[1] == '!' && ln[2] == 'B' && ln[3] == ',') {
    unsigned int temp_idx = 0, temp_pressed = 0;
    if (sscanf(ln + 4, "%u,%u", &temp_idx, &temp_pressed) == 2) {
      uint8_t idx = temp_idx;
      uint8_t pressed = temp_pressed;
      if (pressed) {
        switch (idx) {
          case BTN_ID_START_RUN:
            if (runState == RunState::IDLE && railIsIdle()) {
              angleIndex = 0;
              focusPosIndex = 0;
              exposureIndex = 0;
              startFullHomingSequence(RunState::ROTATE_TO_ANGLE);
            }
            break;
          case BTN_ID_STOP:
            runState = RunState::IDLE;
            ttStepper.stop();
            break;
          case BTN_ID_RAIL_HOME:
            if (runState == RunState::IDLE) startFullHomingSequence(RunState::IDLE);
            break;
          case BTN_ID_NEXT_ANGLE:
            {
              long s = degToSteps(cfg.angle_deg);
              ttMoveRelative(s);
              ttCurrentAngleSteps = (ttCurrentAngleSteps + s) % TT_STEPS_PER_REV;
              break;
            }
          case BTN_ID_PREV_ANGLE:
            {
              long s = degToSteps(cfg.angle_deg);
              ttMoveRelative(-s);
              ttCurrentAngleSteps -= s;
              if (ttCurrentAngleSteps < 0) ttCurrentAngleSteps += TT_STEPS_PER_REV;
              break;
            }
          case BTN_ID_NUDGE_FORWARD: railMoveClose(abs(cfg.rail_step)); break;
          case BTN_ID_NUDGE_BACK: railMoveClose(-abs(cfg.rail_step)); break;
          case BTN_ID_CALIBRATE:
            if (runState == RunState::IDLE) {
              // When calibration starts, run the full homing sequence and then
              // transition to the adjustment state.
              startFullHomingSequence(RunState::CALIBRATION_ADJUST);
            } else if (runState == RunState::CALIBRATION_ADJUST) {
              // When in adjustment mode, pressing the button saves and exits to IDLE.
              runState = RunState::IDLE;
            }
            break;
          case BTN_ID_RESET: break;
        }
      }
    }
    return;
  }
}

// ---------- Main State Machine ----------
void runLoop() {
  static uint32_t nextWatchdogPoll = 0;
  if (!railIsIdle() && millis() - railLastUpdateMs > 300 && millis() >= nextWatchdogPoll) {
    railQuery();
    nextWatchdogPoll = millis() + 300;
  }

  switch (runState) {
    case RunState::IDLE:
      ttStepper.run();
      break;

    case RunState::INITIALIZING:
      if (railIsIdle()) {
        if (!cmdIssuedInState) {
          ttMoveRelative(TT_STEPS_PER_REV);
          cmdIssuedInState = true;
        }
        ttStepper.run();
        if (ttStepper.distanceToGo() == 0) {
          ttStepper.setCurrentPosition(0);
          runState = RunState::IDLE;
        }
      }
      break;

    case RunState::CALIBRATION_ADJUST:
      {
        long targetPos = -calibrationBackoffSteps;
        if (railIsIdle() && railSt.pos != targetPos) {
          // CORRECTED: Calculate the difference and send it as a relative move.
          railMoveClose(targetPos - railSt.pos);
        }
        break;
      }

    case RunState::HOMING_WAIT:
      if (railIsIdle()) {
        runState = RunState::HOMING_APPLY_BACKOFF;
        cmdIssuedInState = false;
      }
      break;

    case RunState::HOMING_APPLY_BACKOFF:
      if (!cmdIssuedInState) {
        if (calibrationBackoffSteps > 0) {
          railMoveClose(-calibrationBackoffSteps);
          cmdIssuedInState = true;
        }
      }
      if (cmdIssuedInState == false || railIsIdle()) {
        if (stateAfterHoming == RunState::ROTATE_TO_ANGLE) {
          angleIndex++;
          focusPosIndex = 0;
          if (angleIndex >= cfg.angles_total) {
            runState = RunState::DONE;
          } else {
            runState = RunState::ROTATE_TO_ANGLE;
          }
        } else {
          runState = stateAfterHoming;
        }
        cmdIssuedInState = false;
      }
      break;

    case RunState::ROTATE_TO_ANGLE:
      if (!cmdIssuedInState) {
        long moveSteps = (angleIndex == 0) ? 0 : degToSteps(cfg.angle_deg);
        ttMoveRelative(moveSteps);
        cmdIssuedInState = true;
      }
      ttStepper.run();
      if (ttStepper.distanceToGo() == 0) {
        long moved = (angleIndex == 0) ? 0 : degToSteps(cfg.angle_deg);
        ttCurrentAngleSteps = (ttCurrentAngleSteps + moved + TT_STEPS_PER_REV) % TT_STEPS_PER_REV;
        runState = RunState::RAIL_PREWAIT;
        cmdIssuedInState = false;
      }
      break;

    case RunState::RAIL_PREWAIT:
      if (!cmdIssuedInState) {
        railWait(cfg.settle_ms);
        cmdIssuedInState = true;
      } else if (railIsIdle()) {
        runState = RunState::RAIL_MOVE;
        cmdIssuedInState = false;
      }
      break;

    case RunState::RAIL_MOVE:
      if (!cmdIssuedInState) {
        railMoveClose(-cfg.rail_step);
        cmdIssuedInState = true;
      } else if (railIsIdle()) {
        runState = RunState::RAIL_WAIT_SETTLE;
        cmdIssuedInState = false;
      }
      break;

    case RunState::RAIL_WAIT_SETTLE:
      if (!cmdIssuedInState) {
        railWait(cfg.settle_ms);
        cmdIssuedInState = true;
      } else if (railIsIdle()) {
        runState = RunState::RAIL_SHUTTER;
        cmdIssuedInState = false;
      }
      break;

    case RunState::RAIL_SHUTTER:
      if (!cmdIssuedInState) {
        railShutter(cfg.shutter_ms);
        cmdIssuedInState = true;
      } else if (railIsIdle()) {
        exposureIndex++;
        if (exposureIndex < cfg.exposures) {
          runState = RunState::RAIL_WAIT_SETTLE;
          cmdIssuedInState = false;
        } else {
          exposureIndex = 0;
          focusPosIndex++;
          if (focusPosIndex < cfg.focus_pos) {
            runState = RunState::RAIL_MOVE;
            cmdIssuedInState = false;
          } else {
            startFullHomingSequence(RunState::ROTATE_TO_ANGLE);
          }
        }
      }
      break;

    case RunState::DONE:
      // Run complete
      break;
  }
}