#include <Arduino.h>
#include <ctype.h>
#include <string.h>
#include <DHT.h>
#include <SoftwareSerial.h>

// ===== PIN HARDWARE FINAL =====
const uint8_t PIN_IR    = A1; // KY-032 OUT (VCC -> Uno 3.3V, GND -> Uno GND)
const uint8_t PIN_DHT   = 4;  // DHT22 (AM2302, casing putih)
const uint8_t PIN_RGB_R = 5;  // ~PWM Modul RGB Merah (sekalian sorot putih)
const uint8_t PIN_RGB_G = 6;  // ~PWM Modul RGB Hijau
const uint8_t PIN_RGB_B = 9;  // ~PWM Modul RGB Biru
const uint8_t PIN_BUZ   = 8;  // Buzzer 2 kaki (+ -> D8, - -> GND)
const uint8_t PIN_BT_RX = 10; // ke HC-05 TXD
const uint8_t PIN_BT_TX = 11; // ke HC-05 RXD
const uint8_t PIN_LDR   = A0; // LDR AO (terbalik: makin terang = ADC makin kecil)

// ===== KONFIGURASI MODUL, BUZZER & PIN KURATOR =====
#define DHTTYPE DHT22
const bool RGB_COMMON_ANODE = false; // Common Cathode
const bool BUZZER_PASSIVE   = false; // Ubah ke true jika buzzer cuma bunyi "tek-tek"
const unsigned int BUZZER_FREQ_HZ = 2200;
const char* MAINT_PIN = "1234";

// ===== KONSTANTA IR KY-032 (ANALOG A1 — KALIBRASI: 147 OBJEK / 800 KOSONG) =====
const int IR_ANALOG_TH = 450;
const unsigned long IR_DEBOUNCE_LOW_MS  = 80;
const unsigned long IR_DEBOUNCE_HIGH_MS = 150;
const unsigned long VIEW_DURATION_MS    = 10000;
const unsigned long VIEW_COOLDOWN_MS    = 2000;

// ===== KONSTANTA LDR & SOROT PUTIH ADAPTIF (MODUL RGB) =====
const int DELTA_FLASH       = 250;
const int SPOT_LDR_OFFSET   = 25;
const uint8_t STANDBY_PWM     = 0;
const uint8_t PWM_ROOM_DIM    = 255; // base >= 700
const uint8_t PWM_ROOM_MED    = 150; // base 400..699
const uint8_t PWM_ROOM_BRIGHT = 60;  // base < 400
const unsigned long LDR_INTERVAL_MS     = 25;
const unsigned long BASELINE_EMA_MS     = 500;
const unsigned long FLASH_LATCH_MS      = 5000;
const unsigned long FADE_MASK_MS        = 300;
const unsigned long FADE_STEP_MS        = 10;
const uint8_t FADE_STEP                 = 12;
const unsigned long ALERT_PULSE_MS      = 150; // 2x kedip merah + 2x beep

// ===== AMBANG DHT22 (KHUSUS DASHBOARD KURATOR, TIDAK UBAH RGB/BUZZER) =====
// Preset default: Tes Kamar
const float TEMP_WARN   = 29.0f;
const float TEMP_DANGER = 32.0f;
const float HUM_WARN    = 88.0f;
const float HUM_DANGER  = 92.0f;
// Preset Ruang AC Museum:
// TEMP_WARN = 28.0f, TEMP_DANGER = 32.0f, HUM_WARN = 65.0f, HUM_DANGER = 75.0f
const float TEMP_HYST   = 1.0f;
const float HUM_HYST    = 3.0f;
const unsigned long DHT_INTERVAL_MS = 2500;

// ===== INTERVAL SERIAL & BLUETOOTH =====
const unsigned long TELEMETRY_INTERVAL_MS = 5000;
const unsigned long CMD_IDLE_MS           = 50;
const uint8_t CMD_BUF_LEN                 = 40;

// ===== STATE DISPLAY (PRIORITAS: MAINT > FLASH > VIEW > STANDBY) =====
const uint8_t STATE_STANDBY     = 0;
const uint8_t STATE_VIEWING     = 1;
const uint8_t STATE_FLASH_ALERT = 2;
const uint8_t STATE_MAINTENANCE = 3;

const uint8_t ENV_OK     = 0;
const uint8_t ENV_WARN   = 1;
const uint8_t ENV_DANGER = 2;

DHT dht(PIN_DHT, DHTTYPE);
SoftwareSerial bt(PIN_BT_RX, PIN_BT_TX);

struct CmdChannel {
  char buf[CMD_BUF_LEN];
  uint8_t len;
  unsigned long lastRxMs;
  bool overflow;
};
CmdChannel channels[2]; // 0 = Serial (ESP32/USB), 1 = HC-05 Bluetooth

uint8_t displayState = STATE_STANDBY;
uint8_t envLevel     = ENV_OK;

unsigned long stateStartMs    = 0;
bool inCooldown               = false;
unsigned long cooldownStartMs = 0;
bool fadeMaskActive           = false;
unsigned long fadeMaskStartMs = 0;

bool irStableActive        = false;
bool irLastRaw             = false;
bool irNeedsRelease        = false;
unsigned long irChangeMs   = 0;
int lastIrAdc              = 1023;

int ldrRaw                  = 875;
float baselineLdr           = 875.0f;
uint8_t currentSpot         = 0;
uint8_t targetSpot          = 0;
unsigned long lastLdrMs     = 0;
unsigned long lastEmaMs     = 0;
unsigned long lastFadeMs    = 0;

bool dhtValid               = false;
float tempC                 = 0.0f;
float humPct                = 0.0f;
unsigned long lastDhtMs     = 0;

bool buzzerOn               = false;
unsigned long lastTelemMs   = 0;

unsigned long viewCount     = 0;
unsigned long flashCount    = 0;

const char* stateName(uint8_t s) {
  switch (s) {
    case STATE_VIEWING:     return "VIEWING";
    case STATE_FLASH_ALERT: return "FLASH_ALERT";
    case STATE_MAINTENANCE: return "MAINTENANCE";
    default:                return "STANDBY";
  }
}

const char* envName(uint8_t e) {
  switch (e) {
    case ENV_DANGER: return "DANGER";
    case ENV_WARN:   return "WARN";
    default:         return "OK";
  }
}

void setRgb(uint8_t r, uint8_t g, uint8_t b) {
  if (RGB_COMMON_ANODE) {
    r = 255 - r;
    g = 255 - g;
    b = 255 - b;
  }
  analogWrite(PIN_RGB_R, r);
  analogWrite(PIN_RGB_G, g);
  analogWrite(PIN_RGB_B, b);
}

void setBuzzer(bool on) {
  if (on == buzzerOn) return;
  buzzerOn = on;
  if (BUZZER_PASSIVE) {
    if (on) {
      tone(PIN_BUZ, BUZZER_FREQ_HZ);
    } else {
      noTone(PIN_BUZ);
    }
  } else {
    digitalWrite(PIN_BUZ, on ? HIGH : LOW);
  }
}

void startFadeMask(unsigned long now) {
  fadeMaskActive = true;
  fadeMaskStartMs = now;
}

uint8_t computeAdaptiveSpot(int base) {
  if (base >= 700) return PWM_ROOM_DIM;
  if (base >= 400) return PWM_ROOM_MED;
  return PWM_ROOM_BRIGHT;
}

int readLdrRaw() {
  (void)analogRead(PIN_LDR);
  return analogRead(PIN_LDR);
}

int readLdrAverage() {
  (void)analogRead(PIN_LDR);
  delay(2);
  long sum = 0;
  for (uint8_t i = 0; i < 16; i++) {
    sum += analogRead(PIN_LDR);
    delay(10);
  }
  return (int)(sum / 16);
}

int readIrAdc() {
  (void)analogRead(PIN_IR);
  lastIrAdc = analogRead(PIN_IR);
  return lastIrAdc;
}

void printFloatOrNA(Stream& out, float val) {
  if (!dhtValid || isnan(val)) {
    out.print(F("NA"));
  } else {
    out.print(val, 1);
  }
}

void printStatusLine(Stream& out) {
  int baseInt = (int)(baselineLdr + 0.5f);
  out.print(F("STATE="));
  out.print(stateName(displayState));
  out.print(F(" ENV="));
  out.print(envName(envLevel));
  out.print(F(" T="));
  printFloatOrNA(out, tempC);
  out.print(F("C RH="));
  printFloatOrNA(out, humPct);
  out.print(F("% LDR="));
  out.print(ldrRaw);
  out.print('/');
  out.print(baseInt);
  out.print(F(" VIEW="));
  out.print(viewCount);
  out.print(F(" FLASH="));
  out.println(flashCount);
}

void sendTelemetry() {
  int baseInt = (int)(baselineLdr + 0.5f);
  Serial.print(F("DATA,state="));
  Serial.print(stateName(displayState));
  Serial.print(F(",env="));
  Serial.print(envName(envLevel));
  Serial.print(F(",t="));
  printFloatOrNA(Serial, tempC);
  Serial.print(F(",rh="));
  printFloatOrNA(Serial, humPct);
  Serial.print(F(",ldr="));
  Serial.print(ldrRaw);
  Serial.print(F(",base="));
  Serial.print(baseInt);
  Serial.print(F(",spot="));
  Serial.print(currentSpot);
  Serial.print(F(",views="));
  Serial.print(viewCount);
  Serial.print(F(",flashes="));
  Serial.println(flashCount);
}

uint8_t evaluateEnv(uint8_t cur, float t, float rh) {
  if (t >= TEMP_DANGER || rh >= HUM_DANGER) return ENV_DANGER;
  if (cur == ENV_DANGER && (t > TEMP_DANGER - TEMP_HYST || rh > HUM_DANGER - HUM_HYST)) {
    return ENV_DANGER;
  }
  if (t >= TEMP_WARN || rh >= HUM_WARN) return ENV_WARN;
  if (cur == ENV_WARN && (t > TEMP_WARN - TEMP_HYST || rh > HUM_WARN - HUM_HYST)) {
    return ENV_WARN;
  }
  return ENV_OK;
}

void updateIr(unsigned long now) {
  if (inCooldown && (now - cooldownStartMs >= VIEW_COOLDOWN_MS)) {
    inCooldown = false;
  }

  bool rawActive = (readIrAdc() < IR_ANALOG_TH);
  if (rawActive != irLastRaw) {
    irLastRaw = rawActive;
    irChangeMs = now;
  } else if (rawActive != irStableActive) {
    unsigned long waitMs = rawActive ? IR_DEBOUNCE_LOW_MS : IR_DEBOUNCE_HIGH_MS;
    if (now - irChangeMs >= waitMs) {
      irStableActive = rawActive;
      if (!irStableActive) {
        irNeedsRelease = false;
      }
    }
  }

  if (displayState == STATE_STANDBY && irStableActive && !irNeedsRelease && !inCooldown) {
    displayState = STATE_VIEWING;
    stateStartMs = now;
    irNeedsRelease = true;
    viewCount++;
    targetSpot = computeAdaptiveSpot((int)(baselineLdr + 0.5f));
    startFadeMask(now);

    Serial.print(F("EVENT,type=VIEW,views="));
    Serial.print(viewCount);
    Serial.print(F(",spot="));
    Serial.println(targetSpot);
  }
}

void updateLdrAndStates(unsigned long now) {
  if (fadeMaskActive && (now - fadeMaskStartMs >= FADE_MASK_MS)) {
    fadeMaskActive = false;
  }

  if (now - lastLdrMs >= LDR_INTERVAL_MS) {
    lastLdrMs = now;
    ldrRaw = readLdrRaw();

    if (displayState == STATE_STANDBY || displayState == STATE_VIEWING) {
      int baseInt = (int)(baselineLdr + 0.5f);
      int refBase = (currentSpot > 0) ? (baseInt - SPOT_LDR_OFFSET) : baseInt;
      if (!fadeMaskActive && (refBase - ldrRaw) >= DELTA_FLASH) {
        displayState = STATE_FLASH_ALERT;
        stateStartMs = now;
        flashCount++;
        targetSpot = 0;
        currentSpot = 0;

        Serial.print(F("EVENT,type=FLASH,flashes="));
        Serial.print(flashCount);
        Serial.print(F(",ldr="));
        Serial.print(ldrRaw);
        Serial.print(F(",base="));
        Serial.println(baseInt);
      }
    }
  }

  if (displayState == STATE_VIEWING && (now - stateStartMs >= VIEW_DURATION_MS)) {
    displayState = STATE_STANDBY;
    targetSpot = STANDBY_PWM;
    startFadeMask(now);
    inCooldown = true;
    cooldownStartMs = now;
    Serial.println(F("EVENT,type=VIEW_END"));
  } else if (displayState == STATE_FLASH_ALERT && (now - stateStartMs >= FLASH_LATCH_MS)) {
    displayState = STATE_STANDBY;
    targetSpot = STANDBY_PWM;
    startFadeMask(now);
    Serial.println(F("EVENT,type=FLASH_END"));
  }

  if (displayState == STATE_STANDBY && currentSpot == 0 && (now - lastEmaMs >= BASELINE_EMA_MS)) {
    lastEmaMs = now;
    int drop = (int)(baselineLdr + 0.5f) - ldrRaw;
    if (drop < 80) {
      baselineLdr = baselineLdr * 0.92f + (float)ldrRaw * 0.08f;
    }
  }
}

void updateSpotlightFade(unsigned long now) {
  if (currentSpot == targetSpot) return;
  if (now - lastFadeMs < FADE_STEP_MS) return;
  lastFadeMs = now;

  if (currentSpot < targetSpot) {
    uint16_t next = (uint16_t)currentSpot + FADE_STEP;
    currentSpot = (next > targetSpot) ? targetSpot : (uint8_t)next;
  } else {
    currentSpot = (currentSpot > targetSpot + FADE_STEP) ? (currentSpot - FADE_STEP) : targetSpot;
  }
}

void updateRgbAndBuzzer(unsigned long now) {
  if (displayState == STATE_MAINTENANCE) {
    setBuzzer(false);
    if (currentSpot > 0) {
      setRgb(currentSpot, currentSpot, currentSpot);
    } else {
      setRgb(0, 0, 255);
    }
  } else if (displayState == STATE_FLASH_ALERT) {
    unsigned long elapsed = now - stateStartMs;
    bool pulseOn = (elapsed < ALERT_PULSE_MS) ||
                   (elapsed >= ALERT_PULSE_MS * 2 && elapsed < ALERT_PULSE_MS * 3);
    setRgb(pulseOn ? 255 : 0, 0, 0);
    setBuzzer(pulseOn);
  } else {
    setBuzzer(false);
    setRgb(currentSpot, currentSpot, currentSpot);
  }
}

void updateDht(unsigned long now) {
  if (now - lastDhtMs < DHT_INTERVAL_MS) return;
  lastDhtMs = now;

  float h = dht.readHumidity();
  float t = dht.readTemperature();
  if (isnan(h) || isnan(t)) {
    dhtValid = false;
    return;
  }

  dhtValid = true;
  tempC = t;
  humPct = h;

  uint8_t nextEnv = evaluateEnv(envLevel, tempC, humPct);
  if (nextEnv != envLevel) {
    envLevel = nextEnv;
    Serial.print(F("EVENT,type=ENV_"));
    Serial.print(envName(envLevel));
    Serial.print(F(",t="));
    Serial.print(tempC, 1);
    Serial.print(F(",rh="));
    Serial.println(humPct, 1);
  }
}

void processCommand(const char* raw, Stream& out) {
  while (*raw == ' ' || *raw == '\t') raw++;
  size_t len = strlen(raw);
  while (len > 0 && (raw[len - 1] == ' ' || raw[len - 1] == '\t')) len--;
  if (len == 0) return;
  if (len >= CMD_BUF_LEN) len = CMD_BUF_LEN - 1;

  char clean[CMD_BUF_LEN];
  char upper[CMD_BUF_LEN];
  for (size_t i = 0; i < len; i++) {
    clean[i] = raw[i];
    upper[i] = (char)toupper((unsigned char)raw[i]);
  }
  clean[len] = '\0';
  upper[len] = '\0';

  unsigned long now = millis();

  if (strncmp(upper, "MAINT:", 6) == 0) {
    const char* pin = clean + 6;
    while (*pin == ' ') pin++;
    if (strcmp(pin, MAINT_PIN) == 0) {
      displayState = STATE_MAINTENANCE;
      stateStartMs = now;
      inCooldown = false;
      targetSpot = 0;
      currentSpot = 0;
      setBuzzer(false);
      out.println(F("OK: MODE MAINTENANCE AKTIF"));
      Serial.println(F("EVENT,type=MAINT_ON"));
    } else {
      out.println(F("ERR: PIN SALAH"));
    }
  } else if (strcmp(upper, "EXIT") == 0) {
    if (displayState == STATE_MAINTENANCE) {
      displayState = STATE_STANDBY;
      stateStartMs = now;
      targetSpot = STANDBY_PWM;
      currentSpot = STANDBY_PWM;
      startFadeMask(now);
      bool active = (readIrAdc() < IR_ANALOG_TH);
      irStableActive = active;
      irLastRaw = active;
      irNeedsRelease = active;
      out.println(F("OK: KELUAR MAINTENANCE"));
      Serial.println(F("EVENT,type=MAINT_OFF"));
    } else {
      out.println(F("INFO: SEDANG MODE NORMAL"));
    }
  } else if (strcmp(upper, "LAMP") == 0) {
    if (displayState != STATE_MAINTENANCE) {
      out.println(F("ERR: MASUK MAINT DULU"));
    } else {
      targetSpot = (targetSpot > 0) ? 0 : 255;
      currentSpot = targetSpot;
      out.println(currentSpot > 0 ? F("OK: SOROT ON") : F("OK: SOROT OFF"));
    }
  } else if (strcmp(upper, "CAL") == 0) {
    if (displayState != STATE_MAINTENANCE) {
      out.println(F("ERR: MASUK MAINT DULU"));
    } else {
      int avg = readLdrAverage();
      ldrRaw = avg;
      baselineLdr = (float)avg;
      out.print(F("OK: BASELINE="));
      out.println(avg);
      Serial.print(F("EVENT,type=CAL,base="));
      Serial.println(avg);
    }
  } else if (strcmp(upper, "RESET") == 0) {
    if (displayState != STATE_MAINTENANCE) {
      out.println(F("ERR: MASUK MAINT DULU"));
    } else {
      viewCount = 0;
      flashCount = 0;
      out.println(F("OK: COUNTER DIRESET"));
      Serial.println(F("EVENT,type=RESET"));
    }
  } else if (strcmp(upper, "STATUS") == 0) {
    printStatusLine(out);
  } else if (strcmp(upper, "IR") == 0) {
    int adc = readIrAdc();
    out.print(F("IR_ADC="));
    out.print(adc);
    out.print(F(" TH="));
    out.print(IR_ANALOG_TH);
    out.println(adc < IR_ANALOG_TH ? F(" (ADA OBJEK)") : F(" (KOSONG)"));
  } else {
    out.print(F("ERR: PERINTAH="));
    out.println(clean);
  }
}

void pollCommand(Stream& io, uint8_t idx, unsigned long now) {
  CmdChannel& ch = channels[idx];
  while (io.available() > 0) {
    char c = (char)io.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!ch.overflow && ch.len > 0) {
        ch.buf[ch.len] = '\0';
        processCommand(ch.buf, io);
      }
      ch.len = 0;
      ch.overflow = false;
    } else if (ch.len < CMD_BUF_LEN - 1) {
      ch.buf[ch.len++] = c;
      ch.lastRxMs = now;
    } else {
      ch.overflow = true;
      ch.lastRxMs = now;
    }
  }

  if (ch.len > 0 && (now - ch.lastRxMs >= CMD_IDLE_MS)) {
    if (!ch.overflow) {
      ch.buf[ch.len] = '\0';
      processCommand(ch.buf, io);
    }
    ch.len = 0;
    ch.overflow = false;
  }
}

void setup() {
  Serial.begin(9600);
  bt.begin(9600);
  dht.begin();

  pinMode(PIN_IR, INPUT_PULLUP);
  pinMode(PIN_RGB_R, OUTPUT);
  pinMode(PIN_RGB_G, OUTPUT);
  pinMode(PIN_RGB_B, OUTPUT);
  pinMode(PIN_BUZ, OUTPUT);
  digitalWrite(PIN_BUZ, LOW);

  setRgb(0, 0, 0);

  delay(80);
  ldrRaw = readLdrAverage();
  baselineLdr = (float)ldrRaw;

  bool activeAtBoot = (readIrAdc() < IR_ANALOG_TH);
  irStableActive = activeAtBoot;
  irLastRaw = activeAtBoot;
  irNeedsRelease = activeAtBoot;

  Serial.print(F("EVENT,type=BOOT,base="));
  Serial.println(ldrRaw);
  lastTelemMs = millis();
  lastDhtMs = millis();
}

void loop() {
  unsigned long now = millis();

  pollCommand(Serial, 0, now);
  pollCommand(bt, 1, now);
  updateIr(now);
  updateLdrAndStates(now);
  updateSpotlightFade(now);
  updateRgbAndBuzzer(now);
  updateDht(now);

  if (now - lastTelemMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemMs = now;
    sendTelemetry();
    printStatusLine(bt);
  }
}