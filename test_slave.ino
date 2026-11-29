#include <Arduino.h>
#include <Preferences.h>
#include <esp_system.h>

// ============================================================================
// SLAVE ESP32 V1 - AUTO: BOM + SERVO + STEPPER TMC2209 + MOTOR VAN NAP
// Build ID: SLAVE_AUTO_20261124B
// Ke thua nguyen: GPIO21 HIGH = bom ON (qua C1815), LOW = OFF; PUMP_ARM ->
// PUMP_ON; watchdog UART 4000ms; HOME NC GPIO25 INPUT_PULLUP HIGH=cham;
// ENN LOW = enable; L298N quay nghich: IN1 LOW, IN2 HIGH, PWM255.
// Chua duoc nghiem thu phan cung: xem danh sach kiem tra khi bring-up.
// ============================================================================
#define BUILD_ID "SLAVE_AUTO_20261124F_STEP2800"

// ----------------------------- GPIO ----------------------------------------
#define PIN_PUMP 21
#define PIN_SERVO 22
#define PIN_STEP 18
#define PIN_DIR 19
#define PIN_ENN 23
#define PIN_HOME 25
#define PIN_ENA 27
#define PIN_IN1 32
#define PIN_IN2 33
#define PIN_ENC_A 13
#define PIN_ENC_B 14
#define UART_RX_PIN 16
#define UART_TX_PIN 17
#define PUMP_ON_LEVEL HIGH
#define PUMP_OFF_LEVEL LOW

// ----------------------------- PWM -----------------------------------------
#define SERVO_CH 0
#define SERVO_FREQ 50
#define SERVO_BITS 14
#define MOTOR_CH 2
#define MOTOR_FREQ 1000
#define MOTOR_BITS 8
const int SERVO_MIN_US = 500;   // MG996R: 500..2500us ~ 0..180 do (kiem tra thuc te)
const int SERVO_MAX_US = 2500;

// ----------------------------- THOI GIAN -----------------------------------
const unsigned long ARM_WINDOW_MS = 3000;
const unsigned long LINK_TIMEOUT_MS = 4000;
const unsigned long PUMP_BACKUP_MS = 10000;  // phai > PUMP_RUN_MS cua MASTER (9000)
const unsigned long LOCAL_PUMP_MS = 9000;    // lenh T test cuc bo
const unsigned long CAP_BACKUP_MS = 3500;    // phai > CAP_RUN_MS cua MASTER (2000)
const unsigned long CAP_LOCAL_MS = 2000;
const unsigned long SERVO_WAIT_MS = 700;
const int SERVO_SWING_DEG = 60; // test W/TESTSERVO va UART SERVO_AUTO
// Tang goc lenh 1 do moi 12ms: 70 do ~840ms/chieu,
// cham hon xap xi 4 lan so voi cuoc quay nhanh ~200ms truoc do.
// Khong ha SERVO_FREQ=50Hz (day la tan so xung PWM, khong phai toc do quay).
const unsigned long SERVO_STEP_MS = 12;
const unsigned long SERVO_ACK_RETRY_MS = 200; // retry ACK only, never repeat movement

// ----------------------------- STEPPER -------------------------------------
const uint32_t STEP_INTERVAL_US = 2800;
const uint32_t MAX_MOVE_PULSES = 8000;   // gioi han cung: kiem tra hanh trinh co khi
const uint32_t HOME_MAX_PULSES = 9500;   // *2,8ms = 26,6s < HOME_TIMEOUT cua MASTER (40s)
const uint32_t MAX_JOG_PULSES = 2000;
const uint8_t HOME_FILTER_STEPS = 3;     // so lan doc lien tiep ~10,5ms
// CHUA XAC NHAN CHIEU DIR: kiem tra bang lenh F200 / R200 truoc khi HOME.
const uint8_t DIR_FORWARD_LEVEL = HIGH;
const uint8_t DIR_HOME_LEVEL = LOW;
// true: STOP/mat ket noi nha stepper (ENN HIGH). Neu truc tai doc co the roi
// khi nha, doi thanh false (van mat HOME va phai HOME lai).
const bool STEPPER_DISABLE_ON_STOP = true;

// ----------------------------- TRANG THAI ----------------------------------
enum { JOB_NONE = 0, JOB_HOMING, JOB_MOVING, JOB_JOG_FWD, JOB_JOG_BACK };
enum { SJ_NONE = 0, SJ_HOMING, SJ_SWING_OUT, SJ_RETURN, SJ_SET_POS,
       SJ_OUT_SETTLE, SJ_HOME_SETTLE };

String uartLine;
String usbLine;
bool masterSeen = false;
unsigned long lastPing = 0;

bool pumpArmed = false;
bool pumpRunning = false;
bool pumpLocal = false;
unsigned long armSince = 0;
unsigned long pumpSince = 0;

Preferences prefs;
int servoHomeDeg = 90;
// Goc LENH cuoi cung da xuat PWM, khong phai goc do bang encoder.
// -1 nghia la chua phat lenh servo ke tu khi ESP32 khoi dong.
int servoCurrentCommandDeg = -1;
unsigned long servoLastCommandAt = 0;
bool servoAttached = false;
bool servoHomed = false;
uint8_t servoJob = SJ_NONE;
bool servoViaUart = true;
unsigned long servoSince = 0;
unsigned long servoStepAt = 0;
int servoRampTargetDeg = 90;
uint8_t servoAckRetriesLeft = 0;
unsigned long servoAckLastSentAt = 0;

uint8_t stepJob = JOB_NONE;
bool stepViaUart = true;
uint32_t stepRemaining = 0;
unsigned long lastStepUs = 0;
uint8_t homeHits = 0;
bool stepHomed = false;
uint8_t stepPos = 2;  // 0 = HOME, 1 = TIEN, 2 = KHONG RO

bool capRunning = false;
bool capViaUart = true;
unsigned long capSince = 0;
volatile int32_t encCount = 0;
int32_t encAtStart = 0;

// ============================================================================
// PWM tuong thich ESP32 core 2.x va 3.x
// ============================================================================
void pwmBegin(uint8_t pin, uint8_t ch, uint32_t freq, uint8_t bits) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcAttach(pin, freq, bits);
#else
  ledcSetup(ch, freq, bits);
  ledcAttachPin(pin, ch);
#endif
}
void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

// ============================================================================
// KHUNG UART CHONG NHIEU:  "\n" + PAYLOAD + "*" + CRC8(2 hex) + "\n"
// - "\n" dau khung cat rac con sot lai tren duong truyen.
// - Byte ngoai 0x20..0x7E hoac sai CRC => bo ca khung (khong lam hong lenh sau).
// Ten lenh/ACK giu nguyen; chi them dong goi. MASTER va SLAVE phai cung ban.
// ============================================================================
#define UART_BAUD 115200
uint32_t badFrames = 0;
uint32_t badFramesPrinted = 0;
unsigned long lastBadPrint = 0;
bool uartDirty = false;

uint8_t crc8(const char* s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) {
    c ^= (uint8_t)s[i];
    for (uint8_t b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}
int hexVal(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
  if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
  return -1;
}
void sendFrame(const char* payload) {
  char buf[80];
  snprintf(buf, sizeof(buf), "\n%s*%02X\n", payload, (unsigned)crc8(payload, strlen(payload)));
  Serial2.print(buf);
}
bool decodeFrame(const String& line, String& payload) {
  int len = (int)line.length();
  if (len < 4 || line[len - 3] != '*') return false;
  int a = hexVal(line[len - 2]);
  int b = hexVal(line[len - 1]);
  if (a < 0 || b < 0) return false;
  String p = line.substring(0, len - 3);
  if (crc8(p.c_str(), p.length()) != (uint8_t)(a * 16 + b)) return false;
  payload = p;
  return true;
}
void reportBadFrames() {
  unsigned long now = millis();
  if (badFrames != badFramesPrinted && now - lastBadPrint >= 1000) {
    lastBadPrint = now;
    badFramesPrinted = badFrames;
    Serial.print("UART BAD FRAMES (nhieu) TONG="); Serial.println(badFrames);
  }
}

const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT_RESET";
    case ESP_RST_SW: return "SOFTWARE";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "OTHER_WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    default: return "OTHER";
  }
}

// ============================================================================
// UART OUT
// ============================================================================
void reply(const char* s) {
  sendFrame(s);
  Serial.print("SLAVE TX: "); Serial.println(s);
}
void out(const char* s, bool viaUart) {
  if (viaUart) reply(s);
  else { Serial.print("LOCAL: "); Serial.println(s); }
}
void alarmOut(const char* reason, bool viaUart) {
  if (viaUart) {
    char ab[48];
    snprintf(ab, sizeof(ab), "ALARM:%s", reason);
    sendFrame(ab);
  }
  Serial.print("ALARM:"); Serial.println(reason);
}
bool linkOK() { return masterSeen && (millis() - lastPing <= LINK_TIMEOUT_MS); }
bool anyBusy() {
  return pumpArmed || pumpRunning || stepJob != JOB_NONE || servoJob != SJ_NONE || capRunning;
}

// ============================================================================
// BOM
// ============================================================================
void pumpOff(const char* cause) {
  bool wasOn = pumpRunning;
  unsigned long ms = wasOn ? (millis() - pumpSince) : 0;
  digitalWrite(PIN_PUMP, PUMP_OFF_LEVEL);
  pumpArmed = false;
  pumpRunning = false;
  pumpLocal = false;
  if (wasOn) {
    Serial.print("PUMP OFF CAUSE="); Serial.print(cause);
    Serial.print(" RUN_MS="); Serial.println(ms);
  }
}
void pumpArm() {
  if (!linkOK()) { alarmOut("LINK_LOST", true); return; }
  if (anyBusy()) { alarmOut("BUSY", true); return; }
  digitalWrite(PIN_PUMP, PUMP_OFF_LEVEL);
  pumpArmed = true;
  armSince = millis();
  reply("ACK:PUMP_ARMED");
}
void pumpOn() {
  if (!linkOK() || !pumpArmed || pumpRunning || millis() - armSince > ARM_WINDOW_MS) {
    alarmOut("PUMP_NOT_ARMED", true);
    return;
  }
  pumpArmed = false;
  pumpLocal = false;
  digitalWrite(PIN_PUMP, PUMP_ON_LEVEL);
  pumpSince = millis();
  pumpRunning = true;
  Serial.print("GPIO21 OUTPUT READBACK="); Serial.println(digitalRead(PIN_PUMP));
  reply("ACK:PUMP_ON");
}
void pumpLocalTest() {
  if (anyBusy()) { Serial.println("BUSY"); return; }
  pumpLocal = true;
  digitalWrite(PIN_PUMP, PUMP_ON_LEVEL);
  pumpSince = millis();
  pumpRunning = true;
  Serial.print("LOCAL T: GPIO21 HIGH FOR "); Serial.print(LOCAL_PUMP_MS); Serial.println("MS");
}

// ============================================================================
// STEPPER
// ============================================================================
void stepperEnable(bool en) { digitalWrite(PIN_ENN, en ? LOW : HIGH); }
bool homeSwitchStable() {
  for (uint8_t i = 0; i < 5; i++) {
    if (digitalRead(PIN_HOME) != HIGH) return false;
    delay(2);
  }
  return true;
}
void stepBegin(uint8_t job, uint8_t dirLevel, uint32_t pulses, bool viaUart) {
  stepperEnable(true);
  digitalWrite(PIN_DIR, dirLevel);
  delayMicroseconds(50);
  stepJob = job;
  stepViaUart = viaUart;
  stepRemaining = pulses;
  homeHits = 0;
  lastStepUs = micros();
}
void startHoming(bool viaUart) {
  if (anyBusy()) { alarmOut("BUSY", viaUart); return; }
  stepperEnable(true);
  if (homeSwitchStable()) {
    stepHomed = true;
    stepPos = 0;
    Serial.println("HOME SWITCH DA CHAM SAN");
    out("ACK:HOME_DONE", viaUart);
    return;
  }
  stepHomed = false;
  stepPos = 2;
  stepBegin(JOB_HOMING, DIR_HOME_LEVEL, HOME_MAX_PULSES, viaUart);
  Serial.println("HOMING...");
}
void startMove(uint32_t pulses) {
  if (!linkOK()) { alarmOut("LINK_LOST", true); return; }
  if (anyBusy()) { alarmOut("BUSY", true); return; }
  if (pulses < 1 || pulses > MAX_MOVE_PULSES) { alarmOut("PULSES_RANGE", true); return; }
  if (!stepHomed || stepPos != 0) { alarmOut("NOT_HOMED", true); return; }
  stepBegin(JOB_MOVING, DIR_FORWARD_LEVEL, pulses, true);
  Serial.print("MOVE FORWARD PULSES="); Serial.println(pulses);
}
void startJog(bool forward, uint32_t pulses) {
  if (anyBusy()) { Serial.println("BUSY"); return; }
  if (pulses < 1 || pulses > MAX_JOG_PULSES) {
    Serial.print("JOG 1.."); Serial.println(MAX_JOG_PULSES);
    return;
  }
  stepHomed = false;
  stepPos = 2;
  stepBegin(forward ? JOB_JOG_FWD : JOB_JOG_BACK,
            forward ? DIR_FORWARD_LEVEL : DIR_HOME_LEVEL, pulses, false);
  Serial.print(forward ? "JOG FORWARD " : "JOG TOWARD HOME "); Serial.println(pulses);
}
void stepperService() {
  if (stepJob == JOB_NONE) return;
  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastStepUs) < STEP_INTERVAL_US) return;
  if ((uint32_t)(nowUs - lastStepUs) > 5 * STEP_INTERVAL_US) lastStepUs = nowUs;
  else lastStepUs += STEP_INTERVAL_US;

  if (stepJob == JOB_HOMING || stepJob == JOB_JOG_BACK) {
    if (digitalRead(PIN_HOME) == HIGH) { if (homeHits < 255) homeHits++; }
    else homeHits = 0;
    if (homeHits >= HOME_FILTER_STEPS) {
      uint8_t job = stepJob;
      stepJob = JOB_NONE;
      stepHomed = true;
      stepPos = 0;
      Serial.println("HOME SWITCH HIT");
      if (job == JOB_HOMING) out("ACK:HOME_DONE", stepViaUart);
      return;
    }
  }
  if (stepRemaining == 0) {
    uint8_t job = stepJob;
    stepJob = JOB_NONE;
    if (job == JOB_HOMING) {
      stepHomed = false;
      stepPos = 2;
      stepperEnable(false);
      alarmOut("HOME_TIMEOUT", stepViaUart);
    } else if (job == JOB_MOVING) {
      stepPos = 1;
      out("ACK:MOVE_DONE", stepViaUart);
    } else {
      Serial.println("JOG DONE");
    }
    return;
  }
  digitalWrite(PIN_STEP, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_STEP, LOW);
  stepRemaining--;
}

// ============================================================================
// SERVO (LEDC truc tiep, khong can thu vien servo)
// ============================================================================
void servoWriteDeg(int deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  if (!servoAttached) {
    pwmBegin(PIN_SERVO, SERVO_CH, SERVO_FREQ, SERVO_BITS);
    servoAttached = true;
  }
  long us = SERVO_MIN_US + (long)deg * (SERVO_MAX_US - SERVO_MIN_US) / 180;
  uint32_t duty = (uint32_t)((uint64_t)us * (1UL << SERVO_BITS) / 20000ULL);
  pwmWrite(PIN_SERVO, SERVO_CH, duty);
  servoCurrentCommandDeg = deg; // ghi nhan goc DA LENH, khong do duoc goc thuc te
  servoLastCommandAt = millis();
}
int servoSwingDeg() {
  // Luon lech DUNG 70 do so voi HOME, tranh cat goc khong du 70.
  if (servoHomeDeg + SERVO_SWING_DEG <= 180) return servoHomeDeg + SERVO_SWING_DEG;
  return servoHomeDeg - SERVO_SWING_DEG; // voi 0..180 va 70 do, luon >= 0
}

// USB G<do>: dua servo den goc muon thu ma CHUA doi HOME da luu.
void servoSetTestPosition(int deg) {
  if (anyBusy()) { Serial.println("BUSY: KHONG DOI GOC SERVO"); return; }
  servoWriteDeg(deg);
  servoViaUart = false;
  servoHomed = false;
  servoJob = SJ_SET_POS;
  servoSince = millis();
  Serial.print("SERVO GO TO "); Serial.print(deg);
  Serial.println(" DEG - DOI 700MS ROI GUI Z DE LUU HOME");
}

// USB Z: lay GOC LENH HIEN TAI lam HOME, luu Preferences.
// Servo MG996R khong co cam bien goc: khong the doc goc truc bang phan mem.
void servoSaveCurrentAsHome() {
  if (anyBusy()) { Serial.println("BUSY: CHO SERVO DUNG ROI MOI GUI Z"); return; }
  if (!servoAttached || servoCurrentCommandDeg < 0) {
    Serial.println("CHUA BIET GOC LENH; GUI G90 (HOAC G<DO>) TRUOC, ROI GUI Z");
    return;
  }
  // Khong luu ngay sau mot lenh di chuyen: cho servo on dinh 700ms.
  if (millis() - servoLastCommandAt < SERVO_WAIT_MS) {
    Serial.println("SERVO CHUA ON DINH 700MS; CHO ROI GUI Z");
    return;
  }
  int newHome = servoCurrentCommandDeg;
  if (prefs.putInt("servoHome", newHome) != sizeof(int32_t)) {
    Serial.println("LOI LUU HOME VAO NVS - KHONG THAY DOI HOME");
    return;
  }
  servoHomeDeg = newHome;
  servoHomed = true;
  Serial.print("DA LUU GOC LENH HIEN TAI LAM HOME: "); Serial.println(servoHomeDeg);
  Serial.print("GOC TEST / AUTO SE DEN: "); Serial.println(servoSwingDeg());
  Serial.println("GUI TESTSERVO (HOAC W) DE QUAY 70 DO VA TRO VE HOME");
}

void servoStartHome(bool viaUart) {
  if (anyBusy()) { alarmOut("BUSY", viaUart); return; }
  servoAckRetriesLeft = 0;
  servoViaUart = viaUart;
  servoWriteDeg(servoHomeDeg);
  servoJob = SJ_HOMING;
  servoSince = millis();
  Serial.print("SERVO HOME "); Serial.println(servoHomeDeg);
}
void servoStartCycle(bool viaUart) {
  if (viaUart && !linkOK()) {
    alarmOut("LINK_LOST", viaUart);
    return;
  }
  if (anyBusy()) { alarmOut("BUSY", viaUart); return; }
  if (!servoHomed || servoCurrentCommandDeg < 0) {
    alarmOut("NOT_HOMED", viaUart);
    return;
  }
  servoAckRetriesLeft = 0;
  servoViaUart = viaUart;
  // KHONG nhay truc tiep 70 do. Bat dau tang tung do, khong block loop.
  servoRampTargetDeg = servoSwingDeg();
  servoStepAt = millis();
  servoJob = SJ_SWING_OUT;
  servoSince = millis();
  Serial.print("SERVO SLOW START HOME="); Serial.print(servoHomeDeg);
  Serial.print(" TARGET="); Serial.print(servoRampTargetDeg);
  Serial.print(" STEP_MS="); Serial.println(SERVO_STEP_MS);
}

void servoService() {
  if (servoJob == SJ_NONE) return;
  const unsigned long now = millis();

  // HOME ban dau / lenh G: giu nguyen logic cho on dinh 700ms.
  if (servoJob == SJ_HOMING || servoJob == SJ_SET_POS) {
    if (now - servoSince < SERVO_WAIT_MS) return;
    if (servoJob == SJ_HOMING) {
      servoJob = SJ_NONE;
      servoHomed = true;
      out("ACK:SERVO_HOME", servoViaUart);
    } else {
      servoJob = SJ_NONE;
      Serial.print("SERVO DA CHO ON DINH O GOC LENH ");
      Serial.print(servoCurrentCommandDeg);
      Serial.println(" - CO THE GUI Z DE LUU HOME");
    }
    return;
  }

  // Quay ra va quay ve deu CHAM 1 do / SERVO_STEP_MS.
  // Khong thay doi 50Hz, khong dung delay() keo dai.
  if (servoJob == SJ_SWING_OUT || servoJob == SJ_RETURN) {
    if (servoCurrentCommandDeg == servoRampTargetDeg) {
      servoSince = now;
      if (servoJob == SJ_SWING_OUT) {
        servoJob = SJ_OUT_SETTLE;
        Serial.println("SERVO DA DEN GOC GAT, GIU 700MS");
      } else {
        servoJob = SJ_HOME_SETTLE;
        Serial.println("SERVO DA VE HOME, GIU 700MS");
      }
      return;
    }
    if (now - servoStepAt >= SERVO_STEP_MS) {
      servoStepAt = now;
      const int dir = (servoRampTargetDeg > servoCurrentCommandDeg) ? 1 : -1;
      servoWriteDeg(servoCurrentCommandDeg + dir);
    }
    return;
  }

  if (servoJob == SJ_OUT_SETTLE) {
    if (now - servoSince < SERVO_WAIT_MS) return;
    servoRampTargetDeg = servoHomeDeg;
    servoStepAt = now;
    servoJob = SJ_RETURN;
    Serial.println("SERVO SLOW RETURN HOME");
    return;
  }

  if (servoJob == SJ_HOME_SETTLE) {
    if (now - servoSince < SERVO_WAIT_MS) return;
    servoJob = SJ_NONE;
    servoHomed = true;
    out("ACK:SERVO_CYCLE_DONE", servoViaUart);
    // AUT0: retry two frames 200ms apart. Servo stays HOME, no new movement.
    if (servoViaUart) {
      servoAckRetriesLeft = 2;
      servoAckLastSentAt = now;
    }
    Serial.println("SERVO SLOW 70 DEG CYCLE COMPLETED");
    return;
  }
}

// ACK retry nonblocking; no change to actuator state or motor outputs.
void servoAckRetryService() {
  if (servoAckRetriesLeft == 0) return;
  unsigned long now = millis();
  if (now - servoAckLastSentAt < SERVO_ACK_RETRY_MS) return;
  servoAckLastSentAt = now;
  servoAckRetriesLeft--;
  reply("ACK:SERVO_CYCLE_DONE");
  Serial.println("SERVO ACK RETRY SENT");
}

// ============================================================================
// MOTOR VAN NAP (L298N) - quay nghich: IN1 LOW, IN2 HIGH, PWM255
// ============================================================================
void IRAM_ATTR encoderISR() {
  if (digitalRead(PIN_ENC_B)) encCount++;
  else encCount--;
}
void capStop() {
  pwmWrite(PIN_ENA, MOTOR_CH, 0);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  if (capRunning) {
    Serial.print("CAP MOTOR OFF RUN_MS="); Serial.print(millis() - capSince);
    Serial.print(" ENC_DELTA="); Serial.println((long)(encCount - encAtStart));
  }
  capRunning = false;
}
void capStart(bool viaUart) {
  if (viaUart && !linkOK()) { alarmOut("LINK_LOST", true); return; }
  if (anyBusy()) { alarmOut("BUSY", viaUart); return; }
  if (viaUart && (stepPos != 1)) { alarmOut("NOT_AT_CAP_POS", true); return; }
  capViaUart = viaUart;
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, HIGH);
  pwmWrite(PIN_ENA, MOTOR_CH, 255);
  encAtStart = encCount;
  capSince = millis();
  capRunning = true;
  out("ACK:CAP_ON", viaUart);
}

// ============================================================================
// DUNG KHAN / WATCHDOG
// ============================================================================
void stopEverything(const char* cause) {
  servoAckRetriesLeft = 0;
  pumpOff(cause);
  capStop();
  if (servoJob != SJ_NONE) {
    servoHomed = false;
    servoCurrentCommandDeg = -1; // Z khong duoc luu vi tri khi vua dung giua chu ky
  }
  servoJob = SJ_NONE;
  if (stepJob != JOB_NONE) { stepHomed = false; stepPos = 2; }
  stepJob = JOB_NONE;
  if (STEPPER_DISABLE_ON_STOP) {
    stepperEnable(false);
    stepHomed = false;
    stepPos = 2;
  }
  Serial.print("STOP EVERYTHING: "); Serial.println(cause);
}
void safety() {
  unsigned long now = millis();
  if (masterSeen && now - lastPing > LINK_TIMEOUT_MS) {
    masterSeen = false;
    stopEverything("UART_WATCHDOG");
    reply("ALARM:LINK_LOST");
  }
  if (pumpArmed && now - armSince > ARM_WINDOW_MS) {
    pumpArmed = false;
    Serial.println("ARM EXPIRED");
  }
  if (pumpRunning) {
    if (pumpLocal && now - pumpSince >= LOCAL_PUMP_MS) pumpOff("LOCAL_TIMEOUT");
    else if (!pumpLocal && now - pumpSince >= PUMP_BACKUP_MS) {
      pumpOff("BACKUP_TIMEOUT");
      reply("ALARM:PUMP_TIMEOUT");
    }
  }
  if (capRunning) {
    if (capViaUart && now - capSince >= CAP_BACKUP_MS) {
      capStop();
      reply("ALARM:CAP_TIMEOUT");
    } else if (!capViaUart && now - capSince >= CAP_LOCAL_MS) {
      capStop();
    }
  }
}

// ============================================================================
// LENH
// ============================================================================
void commandUART(String s) {
  s.trim();
  if (!s.length()) return;
  if (s == "PING") {
    masterSeen = true;
    lastPing = millis();
    sendFrame("PONG");
    return;
  }
  Serial.print("SLAVE RX COMMAND=["); Serial.print(s); Serial.println("]");

  if (s == "STOP_ALL") { stopEverything("STOP_ALL"); reply("ACK:STOP_ALL"); }
  else if (s == "PUMP_OFF") { pumpOff("MASTER_OFF"); reply("ACK:PUMP_OFF"); }
  else if (s == "CAP_OFF") { capStop(); reply("ACK:CAP_OFF"); }
  else if (!linkOK()) { alarmOut("LINK_LOST", true); }
  else if (s == "PUMP_ARM") pumpArm();
  else if (s == "PUMP_ON") pumpOn();
  else if (s == "SERVO_HOME") servoStartHome(true);
  else if (s == "SERVO_AUTO") servoStartCycle(true);
  else if (s == "HOME") startHoming(true);
  else if (s.startsWith("MOVE_PULSES:")) {
    long n = s.substring(12).toInt();
    if (n < 1) alarmOut("PULSES_RANGE", true);
    else startMove((uint32_t)n);
  }
  else if (s == "CAP_ON") capStart(true);
  else {
    Serial.print("UNKNOWN UART COMMAND=["); Serial.print(s); Serial.println("]");
    alarmOut("UNKNOWN_COMMAND", true);
  }
}
void readUART() {
  uint16_t budget = 128;
  while (Serial2.available() && budget-- > 0) {
    uint8_t c = (uint8_t)Serial2.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (uartLine.length() > 0 || uartDirty) {
        String payload;
        if (!uartDirty && decodeFrame(uartLine, payload)) commandUART(payload);
        else badFrames++;
      }
      uartLine = "";
      uartDirty = false;
    } else if (c < 0x20 || c > 0x7E) {
      uartDirty = true;
      uartLine = "";
    } else if (uartLine.length() < 80) {
      uartLine += (char)c;
    } else {
      uartDirty = true;
      uartLine = "";
    }
  }
}
void printStatus() {
  Serial.println("---- STATUS ----");
  Serial.print("BUILD="); Serial.println(BUILD_ID);
  Serial.print("LINK="); Serial.println(linkOK() ? "OK" : "LOST");
  Serial.print("PUMP_GPIO21="); Serial.print(digitalRead(PIN_PUMP));
  Serial.print(" RUNNING="); Serial.print(pumpRunning);
  Serial.print(" ARMED="); Serial.println(pumpArmed);
  if (pumpRunning) { Serial.print("PUMP_ON_MS="); Serial.println(millis() - pumpSince); }
  Serial.print("HOME_SWITCH="); Serial.print(digitalRead(PIN_HOME));
  Serial.println(" (HIGH = cham/ngat)");
  Serial.print("STEPPER homed="); Serial.print(stepHomed);
  Serial.print(" pos="); Serial.print(stepPos);
  Serial.print(" job="); Serial.print(stepJob);
  Serial.print(" ENN="); Serial.println(digitalRead(PIN_ENN));
  Serial.print("SERVO homeDeg="); Serial.print(servoHomeDeg);
  Serial.print(" currentCommandDeg="); Serial.print(servoCurrentCommandDeg);
  Serial.print(" swingDeg="); Serial.print(SERVO_SWING_DEG);
  Serial.print(" homed="); Serial.print(servoHomed);
  Serial.print(" job="); Serial.print(servoJob);
  Serial.print(" stepMs="); Serial.println(SERVO_STEP_MS);
  Serial.print("CAP running="); Serial.print(capRunning);
  Serial.print(" ENC="); Serial.println((long)encCount);
}
void printHelp() {
  Serial.println("USB: ?=STATUS X=STOP T=BOM 9s H=HOME V=SERVO HOME W=SERVO TEST 70D SLOW C=MOTOR NAP 2s");
  Serial.println("     G<do>=DAT GOC SERVO  Z=LUU GOC LENH HIEN TAI LAM HOME  TESTSERVO=TEST 70D SLOW");
  Serial.println("     F<n>=STEPPER TIEN n xung  R<n>=STEPPER VE HOME n xung  S<do>=LUU HOME CU");
}
void commandUSB(String s) {
  s.trim();
  s.toUpperCase();
  if (!s.length()) return;
  char c = s[0];
  if (s == "?") printStatus();
  else if (s == "X") stopEverything("USB_STOP");
  else if (s == "T") pumpLocalTest();
  else if (s == "H") startHoming(false);
  else if (s == "V") servoStartHome(false);
  else if (s == "W" || s == "TESTSERVO") servoStartCycle(false);
  else if (s == "Z") servoSaveCurrentAsHome();
  else if (s == "C") capStart(false);
  else if (c == 'G') {
    if (s.length() < 2 || s.length() > 4) {
      Serial.println("SAI LENH: VD G90 (0..180)"); return;
    }
    for (unsigned int i = 1; i < s.length(); i++) {
      if (s[i] < '0' || s[i] > '9') {
        Serial.println("GOC KHONG HOP LE: VD G90"); return;
      }
    }
    long d = s.substring(1).toInt();
    if (d > 180) { Serial.println("GOC SERVO 0..180"); return; }
    servoSetTestPosition((int)d);
  }
  else if (c == 'F' || c == 'R') {
    long n = s.substring(1).toInt();
    if (n < 1) Serial.println("VD: F200");
    else startJog(c == 'F', (uint32_t)n);
  }
  else if (c == 'S') {
    long d = s.substring(1).toInt();
    if (d < 0 || d > 180 || s.length() < 2) { Serial.println("VD: S90 (0..180)"); return; }
    if (anyBusy()) { Serial.println("BUSY"); return; }
    servoHomeDeg = (int)d;
    prefs.putInt("servoHome", servoHomeDeg);
    servoWriteDeg(servoHomeDeg);
    servoHomed = false;
    Serial.print("DA LUU SERVO HOME="); Serial.println(servoHomeDeg);
  }
  else printHelp();
}
void readUSB() {
  uint16_t budget = 80;
  while (Serial.available() && budget-- > 0) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { commandUSB(usbLine); usbLine = ""; }
    else if (usbLine.length() < 32) usbLine += ch;
    else usbLine = "";
  }
}

// ============================================================================
void setup() {
  // Dau ra an toan truoc het: relay OFF, stepper disable, motor dung
  // Dung dung chuoi khoi tao relay da test: LOW -> OUTPUT -> LOW.
  // PUMP_ON van HIGH, PUMP_OFF van LOW; khong tu y dao muc.
  digitalWrite(PIN_PUMP, PUMP_OFF_LEVEL);
  pinMode(PIN_PUMP, OUTPUT);
  digitalWrite(PIN_PUMP, PUMP_OFF_LEVEL);
  pinMode(PIN_ENN, OUTPUT);  digitalWrite(PIN_ENN, HIGH);
  pinMode(PIN_STEP, OUTPUT); digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT);  digitalWrite(PIN_DIR, LOW);
  pinMode(PIN_IN1, OUTPUT);  digitalWrite(PIN_IN1, LOW);
  pinMode(PIN_IN2, OUTPUT);  digitalWrite(PIN_IN2, LOW);
  pinMode(PIN_ENA, OUTPUT);  digitalWrite(PIN_ENA, LOW);
  pinMode(PIN_SERVO, OUTPUT); digitalWrite(PIN_SERVO, LOW);
  pinMode(PIN_HOME, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pwmBegin(PIN_ENA, MOTOR_CH, MOTOR_FREQ, MOTOR_BITS);
  pwmWrite(PIN_ENA, MOTOR_CH, 0);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderISR, RISING);

  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  prefs.begin("bottle", false);
  servoHomeDeg = prefs.getInt("servoHome", 90);
  if (servoHomeDeg < 0 || servoHomeDeg > 180) servoHomeDeg = 90;

  Serial.println();
  Serial.println(BUILD_ID);
  Serial.print("RESET REASON: "); Serial.println(resetReasonName(esp_reset_reason()));
  Serial.println("RELAY GPIO21 HIGH ON, LOW OFF");
  printHelp();
  reply("READY");
}

void loop() {
  readUART();
  reportBadFrames();
  readUSB();
  stepperService();
  servoService();
  servoAckRetryService();
  safety();
  if (stepJob == JOB_NONE) delay(1);
  else yield();
}