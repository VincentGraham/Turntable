// ============================================================================
// File: Pendant.ino  (Nano — Input Scanner + OLED display)
// Role: Report encoder/button events; render text sent from R4.
// Hardware:
//   - I2C OLED on A4/A5
//   - Enc1: A=2, B=4, SW=5
//   - Enc2: A=3, B=6, SW=7
//   - Buttons (3x3): D8, D9, D10, D11, D12, A0, A1, A2, A3
//   - RS485: Serial @115200, DE/RE on D13
//     (Note: uses Nano's only UART; no Serial Monitor while RS-485 is connected.)
//
// Protocols:
//   - Display commands from R4:
//       "P:CLS"                   -> clear screen
//       "P:D,<line0-3>,<text>"    -> draw text on line
//   - Events to R4:
//       "P!E,<id>,<delta>"        -> encoder delta
//       "P!S,<id>"                -> encoder switch press (falling edge)
//       "P!B,<index>,<pressed>"   -> button change (1=pressed)
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// -----------------------------------------------------------------------------
// RS-485 (half-duplex) configuration
// -----------------------------------------------------------------------------
constexpr uint8_t RS485_DE_RE_PIN = 13;
constexpr uint32_t RS485_BAUD = 115200;
constexpr uint16_t RS485_TX_GUARD_US = 3;  // driver settle time

static inline void rs485TxOn() {
  digitalWrite(RS485_DE_RE_PIN, HIGH);
  delayMicroseconds(RS485_TX_GUARD_US);
}

static inline void rs485RxOn() {
  delayMicroseconds(RS485_TX_GUARD_US);
  digitalWrite(RS485_DE_RE_PIN, LOW);
}

static void rs485WriteLine_c(const char* s) {
  rs485TxOn();
  Serial.print(s);
  Serial.print('\n');
  Serial.flush();
  rs485RxOn();
}


// -----------------------------------------------------------------------------
// OLED display (SSD1306 128x32 I2C)
// -----------------------------------------------------------------------------
constexpr int SCREEN_WIDTH = 128;
constexpr int SCREEN_HEIGHT = 32;

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// Display buffer: 4 lines × 32 chars (+NUL)
constexpr size_t UI_LINES = 4;
constexpr size_t UI_LINE_CHARS = 32;
char lines[UI_LINES][UI_LINE_CHARS + 1];
bool displayDirty = true;

static void oledFlush() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  for (uint8_t i = 0; i < UI_LINES; ++i) {
    display.setCursor(0, i * 8);
    display.print(lines[i]);
  }
  display.display();
}

// -----------------------------------------------------------------------------
// Encoders (polled quadrature)
// -----------------------------------------------------------------------------
constexpr uint8_t ENC1_A = 2;
constexpr uint8_t ENC1_B = 4;
constexpr uint8_t ENC1_SW = 5;

constexpr uint8_t ENC2_A = 3;
constexpr uint8_t ENC2_B = 6;
constexpr uint8_t ENC2_SW = 7;

constexpr uint32_t ENC_POLL_HZ = 2000;
constexpr uint16_t ENC_MIN_TRANSITION_US = 400; 
constexpr uint8_t TICKS_PER_DETENT = 4;          

volatile int16_t enc1Ticks = 0;  // raw quadrature ticks (±1 per phase transition)
volatile int16_t enc2Ticks = 0;

static uint8_t enc1State = 0;  // last 2-bit state for ENC1 (AB)
static uint8_t enc2State = 0;  // last 2-bit state for ENC2 (AB)

static uint32_t enc1LastUs = 0;  // last accepted transition times
static uint32_t enc2LastUs = 0;

static int8_t enc1R = 0;  // remainder ticks not yet emitted as detents
static int8_t enc2R = 0;

// prev*4 + curr -> delta tick; illegal transitions map to 0
static const int8_t QDEC_LUT[16] = {
  0, -1, +1, 0,
  +1, 0, 0, -1,
  -1, 0, 0, +1,
  0, +1, -1, 0
};

static inline uint8_t readEncAB(uint8_t pinA, uint8_t pinB) {
  // A -> bit1, B -> bit0
  return (digitalRead(pinA) ? 2 : 0) | (digitalRead(pinB) ? 1 : 0);
}

static void pollEncoders() {
  static uint32_t tPrev = 0;
  const uint32_t tNow = micros();
  const uint32_t dt = tNow - tPrev;
  const uint32_t period = 1000000UL / ENC_POLL_HZ;

  if (dt < period) return;
  tPrev = tNow;

  const uint8_t cur1 = readEncAB(ENC1_A, ENC1_B);
  const uint8_t cur2 = readEncAB(ENC2_A, ENC2_B);

  const uint8_t idx1 = (enc1State << 2) | cur1;
  const uint8_t idx2 = (enc2State << 2) | cur2;

  const int8_t d1 = QDEC_LUT[idx1];
  const int8_t d2 = QDEC_LUT[idx2];

  enc1State = cur1;
  enc2State = cur2;

  if (d1 && (tNow - enc1LastUs >= ENC_MIN_TRANSITION_US)) {
    enc1Ticks += d1;
    enc1LastUs = tNow;
  }
  if (d2 && (tNow - enc2LastUs >= ENC_MIN_TRANSITION_US)) {
    enc2Ticks += d2;
    enc2LastUs = tNow;
  }
}

// -----------------------------------------------------------------------------
// Encoder switch debouncing
// -----------------------------------------------------------------------------
constexpr uint16_t ENC_SWITCH_DEBOUNCE_MS = 30;

// -----------------------------------------------------------------------------
// Button matrix (3x3) debouncing
// -----------------------------------------------------------------------------
const uint8_t BTN_PINS[9] = { 8, 9, 10, 11, 12, A0, A1, A2, A3 };
bool btnState[9];
bool btnLastRaw[9];
uint32_t btnT0[9];

constexpr uint16_t BTN_DEBOUNCE_MS = 30;

// -----------------------------------------------------------------------------
// Serial line parser for inbound display commands
// -----------------------------------------------------------------------------
static char ibuf[160];
static uint8_t ilen = 0;

static void handleBusLine(const char* ln) {
  // Expect "P:..." commands only
  if (!(ln[0] == 'P' && ln[1] == ':')) return;

  const char* cmd = ln + 2;

  // P:CLS  -> clear all lines
  if (strcmp(cmd, "CLS") == 0) {
    for (uint8_t i = 0; i < UI_LINES; ++i) lines[i][0] = '\0';
    displayDirty = true;
    return;
  }

  // P:D,<line>,<text>  -> set text on line
  if (cmd[0] == 'D' && cmd[1] == ',') {
    const char* p = cmd + 2;
    const unsigned line = (unsigned)atoi(p);
    const char* comma = strchr(p, ',');
    if (comma && line < UI_LINES) {
      strncpy(lines[line], comma + 1, UI_LINE_CHARS);
      lines[line][UI_LINE_CHARS] = '\0';
      displayDirty = true;
    }
  }
}

// -----------------------------------------------------------------------------
// Setup / Loop
// -----------------------------------------------------------------------------

static inline int16_t divmod_pos(int16_t num, uint8_t den, int8_t& rem_out) {
  int16_t q = num / den;
  int16_t r = num % den;
  if (r < 0) {
    r += den;
    q -= 1;
  }
  rem_out = (int8_t)r;
  return q;
}


void setup() {
  // RS-485
  pinMode(RS485_DE_RE_PIN, OUTPUT);
  rs485RxOn();
  Serial.begin(RS485_BAUD);

  // OLED
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  strncpy(lines[0], "Pendant ready", UI_LINE_CHARS);
  lines[0][UI_LINE_CHARS] = '\0';
  for (uint8_t i = 1; i < UI_LINES; ++i) lines[i][0] = '\0';
  displayDirty = true;

  // Encoders
  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC1_SW, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);
  pinMode(ENC2_SW, INPUT_PULLUP);

  enc1State = readEncAB(ENC1_A, ENC1_B);
  enc2State = readEncAB(ENC2_A, ENC2_B);

  // Buttons
  for (uint8_t i = 0; i < 9; ++i) {
    pinMode(BTN_PINS[i], INPUT_PULLUP);
    btnState[i] = false;
    btnLastRaw[i] = (digitalRead(BTN_PINS[i]) == LOW);
    btnT0[i] = millis();
  }
}

void loop() {
  // --- Inbound display commands (line-based) ---
  while (Serial.available()) {
    const char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      if (ilen > 0) {
        ibuf[ilen] = '\0';
        handleBusLine(ibuf);
      }
      ilen = 0;
    } else if (ilen < sizeof(ibuf) - 1) {
      ibuf[ilen++] = ch;
    }
  }

  // --- Encoder polling / accumulation ---
  pollEncoders();

  // Coalesce and send encoder deltas (~40 Hz)
  static uint32_t lastEncSendMs = 0;
  const uint32_t nowMs = millis();

  if (nowMs - lastEncSendMs > 25) {
    noInterrupts();
    int16_t t1 = enc1Ticks;
    enc1Ticks = 0;
    int16_t t2 = enc2Ticks;
    enc2Ticks = 0;
    interrupts();

    // Convert ticks -> detents with remainder normalization

    const int16_t d1 = divmod_pos((int16_t)(t1 + enc1R), TICKS_PER_DETENT, enc1R);
    const int16_t d2 = divmod_pos((int16_t)(t2 + enc2R), TICKS_PER_DETENT, enc2R);

    if (d1 != 0) {
      char out[20];
      snprintf(out, sizeof(out), "P!E,1,%d", (int)d1);
      rs485WriteLine_c(out);
    }
    if (d2 != 0) {
      char out[20];
      snprintf(out, sizeof(out), "P!E,2,%d", (int)d2);
      rs485WriteLine_c(out);
    }

    lastEncSendMs = nowMs;
  }

  // --- Encoder switch press (falling edge, debounced) ---
  static uint8_t swSample1 = HIGH, swStable1 = HIGH;
  static uint32_t tDeb1Ms = 0;

  static uint8_t swSample2 = HIGH, swStable2 = HIGH;
  static uint32_t tDeb2Ms = 0;

  // Read raw inputs
  const uint8_t r1 = digitalRead(ENC1_SW);
  const uint8_t r2 = digitalRead(ENC2_SW);

  // Any change? restart timer + update sample
  if (r1 != swSample1) {
    swSample1 = r1;
    tDeb1Ms = nowMs;
  }
  if (r2 != swSample2) {
    swSample2 = r2;
    tDeb2Ms = nowMs;
  }

  // If stable long enough *and* differs from committed, commit and emit
  if ((nowMs - tDeb1Ms) > ENC_SWITCH_DEBOUNCE_MS && swSample1 != swStable1) {
    swStable1 = swSample1;
    if (swStable1 == LOW) {
      rs485WriteLine_c("P!S,1");  // press event
      // else { rs485WriteLine_c("P!B,1,0"); } // uncomment for release
    }
  }

  if ((nowMs - tDeb2Ms) > ENC_SWITCH_DEBOUNCE_MS && swSample2 != swStable2) {
    swStable2 = swSample2;
    if (swStable2 == LOW) {
      rs485WriteLine_c("P!S,2");  // press event
      // else { rs485WriteLine_c("P!B,2,0"); } // uncomment for release
    }
  }

  // --- Buttons (debounced) ---
  for (uint8_t i = 0; i < 9; ++i) {
    const bool raw = (digitalRead(BTN_PINS[i]) == LOW);  // LOW = pressed

    if (raw != btnLastRaw[i]) {
      btnLastRaw[i] = raw;
      btnT0[i] = nowMs;
    }

    if ((nowMs - btnT0[i]) > BTN_DEBOUNCE_MS) {
      if (raw != btnState[i]) {
        btnState[i] = raw;
        char out[16];
        snprintf(out, sizeof(out), "P!B,%u,%u", i + 1, raw ? 1 : 0);
        rs485WriteLine_c(out);
      }
    }
  }

  // --- Display update ---
  if (displayDirty) {
    oledFlush();
    displayDirty = false;
  }
}