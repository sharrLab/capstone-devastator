/*
  Pengendali motor tank: ESP32-S3 Nano + L298N, kendali via USB serial dari Raspberry Pi.
  Versi 2: pelindung baterai (opsi B).
  Perintah (115200 baud, diakhiri '\n'): M <kiri> <kanan> | S | ? | K <mV> | V <mV> | U
  Status tiap 200 ms: ST <uptime_ms> <pwmKiri> <pwmKanan> <umur_perintah_ms> <vbat_mV> <flags>
  flags: 1 watchdog, 2 lemah, 4 kritis, 8 baterai tidak terdeteksi (< 6 V),
         16 sensor mati, 32 pelindung aktif, 64 tegangan simulasi
*/
#include <Arduino.h>
#include <Preferences.h>

#if !defined(ARDUINO_USB_CDC_ON_BOOT) || !ARDUINO_USB_CDC_ON_BOOT
#warning "Aktifkan Tools > USB CDC On Boot > Enabled agar Serial keluar lewat kabel USB"
#endif

const uint8_t ENA = 8,  IN1 = 10, IN2 = 17;
const uint8_t ENB = 9,  IN3 = 18, IN4 = 21;
const uint8_t LED_PIN = 48;
const uint8_t BATT_PIN = 1;

const uint32_t PWM_FREQ = 1000;
const uint8_t PWM_BITS = 8;
const unsigned long CMD_TIMEOUT_MS = 500;
const unsigned long STEP_MS = 10;
const int RAMP_UP = 30;
const unsigned long DEADTIME_MS = 30;
const bool INVERT_LEFT = false;
const bool INVERT_RIGHT = false;
const float TRIM_LEFT = 1.0;     // jangan dipakai bersamaan dengan trim di nano_bridge.py
const float TRIM_RIGHT = 1.0;
const bool BRAKE_ON_STOP = false;

const bool USE_BATTERY_SENSE = true;
const float R1_KOHM = 45.0;
const float R2_KOHM = 9.8;
const float BATT_RATIO = (R1_KOHM + R2_KOHM) / R2_KOHM;
const unsigned long BATT_SAMPLE_MS = 50;
const float BATT_EMA_ALPHA = 0.1f;
const int BATT_PRESENT_MV = 6000;
const int BATT_WARN_MV = 10500;
const int BATT_CRIT_MV = 9900;
const int BATT_HYST_MV = 200;
const unsigned long BATT_IDLE_MS = 1500;

const bool PROTECT_ENABLED = true;
const int BATT_HARD_MV = 9300;
const unsigned long BATT_HARD_MS = 2000;
const int BATT_RELEASE_MV = 10800;
const unsigned long BATT_RELEASE_MS = 3000;

const unsigned long STATUS_MS = 200;

struct Side {
  uint8_t en, inA, inB, ch;
  int target;
  int current;
  unsigned long deadUntil;
};

Side left  = {ENA, IN1, IN2, 0, 0, 0, 0};
Side right = {ENB, IN3, IN4, 1, 0, 0, 0};

Preferences prefs;

const uint8_t BUF_SIZE = 32;
char buf[BUF_SIZE];
uint8_t idx = 0;
bool overflow = false;

unsigned long lastCmd = 0, lastStep = 0, lastStatus = 0, lastBatt = 0, idleSince = 0;
bool gotCmd = false;
bool cmdActive = false;

float battRawMv = 0;
float battCal = 1.0f;
bool battInit = false;
uint8_t battLevel = 0;

bool cutoff = false;
unsigned long hardSince = 0, releaseSince = 0;
int simMv = 0;

void pwmBegin(uint8_t pin, uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(ch, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, ch);
#endif
}

void pwmOut(const Side& s, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(s.en, duty);
#else
  ledcWrite(s.ch, duty);
#endif
}

void sendLine(const char* s) {
  size_t n = strlen(s);
  if (Serial.availableForWrite() >= (int)n + 2) {
    Serial.write((const uint8_t*)s, n);
    Serial.write('\n');
  }
}

int shape(int v, float trim, bool invert) {
  float x = v * trim;
  int r = (int)(x + (x >= 0 ? 0.5 : -0.5));
  r = constrain(r, -255, 255);
  return invert ? -r : r;
}

void applySide(const Side& s, int v) {
  if (v > 0) {
    digitalWrite(s.inA, HIGH);
    digitalWrite(s.inB, LOW);
    pwmOut(s, v);
  } else if (v < 0) {
    digitalWrite(s.inA, LOW);
    digitalWrite(s.inB, HIGH);
    pwmOut(s, -v);
  } else if (BRAKE_ON_STOP) {
    digitalWrite(s.inA, LOW);
    digitalWrite(s.inB, LOW);
    pwmOut(s, 255);
  } else {
    digitalWrite(s.inA, LOW);
    digitalWrite(s.inB, LOW);
    pwmOut(s, 0);
  }
}

void stepSide(Side& s, unsigned long now) {
  int tgt = s.target;
  int cur = s.current;

  if (tgt == 0) {
    if (cur != 0) s.deadUntil = now + DEADTIME_MS;
    cur = 0;
  } else if (cur != 0 && ((tgt > 0) != (cur > 0))) {
    cur = 0;
    s.deadUntil = now + DEADTIME_MS;
  } else if ((long)(now - s.deadUntil) < 0) {
    cur = 0;
  } else if (abs(tgt) <= abs(cur)) {
    cur = tgt;
  } else {
    int dir = (tgt > 0) ? 1 : -1;
    cur += dir * RAMP_UP;
    if (abs(cur) > abs(tgt)) cur = tgt;
  }

  s.current = cur;
  applySide(s, cur);
}

void setTargets(int l, int r) {
  left.target  = shape(l, TRIM_LEFT, INVERT_LEFT);
  right.target = shape(r, TRIM_RIGHT, INVERT_RIGHT);
}

int battMv() {
  if (simMv > 0) return simMv;
  if (!USE_BATTERY_SENSE || !battInit) return 0;
  return (int)(battRawMv * battCal + 0.5f);
}

void sampleBattery(unsigned long now) {
  if (!USE_BATTERY_SENSE) return;
  if (now - lastBatt < BATT_SAMPLE_MS) return;
  lastBatt = now;
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(BATT_PIN);
  float raw = (sum / 8.0f) * BATT_RATIO;
  if (!battInit) {
    battRawMv = raw;
    battInit = true;
  } else {
    battRawMv += BATT_EMA_ALPHA * (raw - battRawMv);
  }
}

void updateBatteryLevel(unsigned long now) {
  if (!USE_BATTERY_SENSE || !battInit) return;
  bool idle = (left.current == 0 && right.current == 0);
  if (!idle) { idleSince = 0; return; }
  if (idleSince == 0) { idleSince = now; return; }
  if (now - idleSince < BATT_IDLE_MS) return;

  int mv = battMv();
  if (mv < BATT_PRESENT_MV) return;

  if (mv < BATT_CRIT_MV) battLevel = 2;
  else if (battLevel == 2 && mv < BATT_CRIT_MV + BATT_HYST_MV) battLevel = 2;
  else if (mv < BATT_WARN_MV) battLevel = 1;
  else if (battLevel >= 1 && mv < BATT_WARN_MV + BATT_HYST_MV) battLevel = 1;
  else battLevel = 0;
}

void setCutoff(bool on) {
  if (cutoff == on) return;
  cutoff = on;
  hardSince = 0;
  releaseSince = 0;
  sendLine(on ? "PROTECT cutoff ON" : "PROTECT cutoff OFF");
}

void updateProtection(unsigned long now) {
  if (!PROTECT_ENABLED || !USE_BATTERY_SENSE || !battInit) return;
  int mv = battMv();
  bool idle = (left.current == 0 && right.current == 0);

  if (mv < BATT_PRESENT_MV) {
    hardSince = 0;
    releaseSince = 0;
    return;
  }

  if (!cutoff) {
    if (mv < BATT_HARD_MV) {
      if (hardSince == 0) hardSince = now;
      else if (now - hardSince >= BATT_HARD_MS) setCutoff(true);
    } else {
      hardSince = 0;
    }
    if (idle && battLevel == 2) setCutoff(true);
  } else {
    if (idle && mv >= BATT_RELEASE_MV) {
      if (releaseSince == 0) releaseSince = now;
      else if (now - releaseSince >= BATT_RELEASE_MS) setCutoff(false);
    } else {
      releaseSince = 0;
    }
  }
}

void sendStatus() {
  uint8_t flags = 0;
  if (!cmdActive) flags |= 1;
  if (battLevel == 1) flags |= 2;
  if (battLevel == 2) flags |= 4;
  if (USE_BATTERY_SENSE && battInit && battMv() < BATT_PRESENT_MV) flags |= 8;
  if (!USE_BATTERY_SENSE) flags |= 16;
  if (cutoff) flags |= 32;
  if (simMv > 0) flags |= 64;
  char b[80];
  snprintf(b, sizeof(b), "ST %lu %d %d %lu %d %u",
           millis(), left.current, right.current, millis() - lastCmd, battMv(), flags);
  sendLine(b);
}

bool parseMove(const char* s, int& l, int& r) {
  char* p;
  long a = strtol(s, &p, 10);
  if (p == s) return false;
  char* q;
  long b = strtol(p, &q, 10);
  if (q == p) return false;
  l = (int)constrain(a, -255L, 255L);
  r = (int)constrain(b, -255L, 255L);
  return true;
}

void handleLine(const char* line) {
  if (line[0] == 'M') {
    int l, r;
    if (parseMove(line + 1, l, r)) {
      if (cutoff) { l = 0; r = 0; }
      setTargets(l, r);
      lastCmd = millis();
      gotCmd = true;
    }
  } else if (line[0] == 'S') {
    setTargets(0, 0);
    lastCmd = millis();
  } else if (line[0] == '?') {
    sendStatus();
  } else if (line[0] == 'K') {
    char* e;
    long mv = strtol(line + 1, &e, 10);
    if (e == line + 1) {
      sendLine("CAL format salah, contoh: K 12120");
    } else if (mv == 0) {
      battCal = 1.0f;
      prefs.putFloat("cal", battCal);
      sendLine("CAL reset 1.0000");
    } else if (USE_BATTERY_SENSE && battInit && battRawMv > BATT_PRESENT_MV &&
               mv > BATT_PRESENT_MV && mv < 20000) {
      battCal = (float)mv / battRawMv;
      prefs.putFloat("cal", battCal);
      char b[48];
      snprintf(b, sizeof(b), "CAL ok %.4f", battCal);
      sendLine(b);
    } else {
      sendLine("CAL gagal: sensor baterai belum aktif atau nilai tidak wajar");
    }
  } else if (line[0] == 'V') {
    char* e;
    long mv = strtol(line + 1, &e, 10);
    if (e == line + 1 || mv < 0 || mv > 20000) {
      sendLine("SIM format salah, contoh: V 9000");
    } else {
      simMv = (int)mv;
      hardSince = 0;
      releaseSince = 0;
      sendLine(simMv > 0 ? "SIM on" : "SIM off");
    }
  } else if (line[0] == 'U') {
    setCutoff(false);
    sendLine("UNLOCK");
  }
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pwmBegin(ENA, left.ch);
  pwmBegin(ENB, right.ch);
  applySide(left, 0);
  applySide(right, 0);

  prefs.begin("tank", false);
  battCal = prefs.getFloat("cal", 1.0f);
  if (USE_BATTERY_SENSE) {
    analogReadResolution(12);
    analogSetPinAttenuation(BATT_PIN, ADC_11db);
  }

  Serial.begin(115200);
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  lastCmd = millis();
  lastStep = millis();
  sendLine("READY tank-esp32s3 v2");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (!overflow) {
        buf[idx] = '\0';
        handleLine(buf);
      }
      idx = 0;
      overflow = false;
    } else if (c != '\r') {
      if (idx < BUF_SIZE - 1) buf[idx++] = c;
      else overflow = true;
    }
  }

  unsigned long now = millis();

  cmdActive = gotCmd && (now - lastCmd <= CMD_TIMEOUT_MS);
  if (!cmdActive) {
    left.target = 0;
    right.target = 0;
  }

  sampleBattery(now);
  updateBatteryLevel(now);
  updateProtection(now);

  if (cutoff) {
    left.target = 0;
    right.target = 0;
  }

  if (cutoff) digitalWrite(LED_PIN, ((now / 150) & 1) ? HIGH : LOW);
  else digitalWrite(LED_PIN, cmdActive ? HIGH : LOW);

  if (now - lastStep >= STEP_MS) {
    lastStep = now;
    stepSide(left, now);
    stepSide(right, now);
  }

  if (now - lastStatus >= STATUS_MS) {
    lastStatus = now;
    sendStatus();
  }
}
