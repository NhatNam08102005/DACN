#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ============================================================================
// MASTER ESP32 V4 - AUTO: BANG TAI -> CHIET ROT -> CAP NAP -> VAN NAP
// Build ID: MASTER_AUTO_20261124C
// Ke thua nguyen: GPIO, logic CB1 (HIGH=DETECT, INPUT, loc 30ms), BTS7960
// (PWM255 400ms -> 180, chieu RPWM), UART 115200, Wire.h thuan (khong dung
// LiquidCrystal_I2C). State machine khong chan, dung millis().
// Chua duoc nghiem thu phan cung: xem danh sach kiem tra khi bring-up.
// ============================================================================
#define BUILD_ID "MASTER_AUTO_20261124C_SERVO10S"

// ----------------------------- GPIO ----------------------------------------
#define CB1_PIN 27      // cam bien chiet rot
#define CB2_PIN 35      // cam bien cap nap (input-only, KHONG co pull noi)

#define CB3_PIN 14      // cam bien van nap
#define RPWM_PIN 18     // BTS7960 chieu bang tai
#define LPWM_PIN 19
#define REN_PIN 32
#define LEN_PIN 33
#define TRIG_PIN 13     // HC-SR04
#define ECHO_PIN 23     // qua phan ap 3,3V
#define SDA_PIN 21
#define SCL_PIN 22
#define LCD_ADDR 0x27
#define START_PIN 34    // NUT ON (MKE-M02, 5V->phan ap 3,3V): nhan = HIGH, nha = LOW
#define STOP_PIN 2      // NUT OFF (MKE-M02, 5V->phan ap 3,3V): nhan = HIGH = dung, nha = LOW
#define UART_RX_PIN 16
#define UART_TX_PIN 17

// ----------------------------- PWM -----------------------------------------
#define PWM_FREQ 1000
#define PWM_BITS 8
#define RPWM_CH 0
#define LPWM_CH 1
const int PWM_START = 255;
const int PWM_RUN = 180;
const unsigned long BOOST_MS = 400;

// ----------------------------- THOI GIAN -----------------------------------
unsigned long sensorFilterMs = 10;            // loc cam bien (lenh F<ms> doi tam thoi, 2..100)
const unsigned long STOP_FILTER_MS = 30;      // loc nut STOP chong nhieu
const unsigned long CONFIRM_LOST_MS = 60;     // mat tin hieu CB trong luc delay => huy, khong bom/gat
const unsigned long CLEAR_MS = 50;            // SensorGate: CLEAR on dinh truoc khi ARM
const unsigned long PUMP_DELAY_MS = 1000;     // CB1 detect -> PUMP_ARM
const unsigned long PUMP_RUN_MS = 9000;       // tinh tu ACK:PUMP_ON (theo source test moi nhat)
const unsigned long SERVO_DELAY_MS = 1000;    // CB2 detect -> SERVO_AUTO
const unsigned long PRE_CAP_DELAY_MS = 500;   // stepper tien xong -> CAP_ON
const unsigned long CAP_RUN_MS = 2000;        // tinh tu ACK:CAP_ON
const unsigned long POST_HOME_DELAY_MS = 500; // stepper HOME xong -> bang tai chay
const unsigned long ACK_TIMEOUT_MS = 3000;
const unsigned long SERVO_HOME_TIMEOUT_MS = 4000;
const unsigned long SERVO_CYCLE_TIMEOUT_MS = 10000; // slow servo 70deg x2 + settling; still require ACK
const unsigned long HOME_TIMEOUT_MS = 40000;  // phai > HOME_MAX_PULSES*3,5ms cua SLAVE
const unsigned long PING_START_TIMEOUT_MS = 2500;
const unsigned long GATE_TIMEOUT_MS = 30000;  // CB ket DETECT khong CLEAR duoc
const unsigned long STAGE_TIMEOUT_MS = 30000; // CB2/CB3: chai khong toi
const unsigned long PING_MS = 1000;
const unsigned long LINK_TIMEOUT_MS = 3500;

// ----------------------------- STEPPER -------------------------------------
const unsigned long STEP_INTERVAL_US = 3500;       // chi dung de tinh timeout
const uint16_t STEPPER_PULSES_DEFAULT = 6700;      // ~17,48cm ly thuyet (4000 xung = 10,5cm)
const uint16_t SLAVE_MAX_MOVE_PULSES = 8000;       // phai bang MAX_MOVE_PULSES ben SLAVE
uint16_t stepperPulses = STEPPER_PULSES_DEFAULT;   // doi tam thoi bang lenh N<xung>

// ----------------------------- TRANG THAI ----------------------------------
enum {
  ST_IDLE = 0, ST_PING, ST_SERVO_HOME, ST_STEP_HOME,
  ST_WAIT_CB1, ST_WAIT_CB2, ST_WAIT_CB3,
  ST_PUMP_DELAY, ST_WAIT_ARM, ST_WAIT_ON, ST_PUMPING, ST_WAIT_OFF,
  ST_SERVO_DELAY, ST_SERVO_CYCLE,
  ST_MOVE, ST_PRE_CAP, ST_WAIT_CAP_ON, ST_CAPPING, ST_WAIT_CAP_OFF,
  ST_HOME2, ST_POST_HOME,
  ST_TEST_CONV, ST_FAULT, ST_COUNT
};
const char* const STATE_NAME[ST_COUNT] = {
  "IDLE", "PING/PONG", "SERVO HOME", "STEPPER HOME",
  "CHO CB1", "CHO CB2", "CHO CB3",
  "DELAY BOM", "ARM BOM", "BAT BOM", "DANG BOM", "TAT BOM",
  "DELAY SERVO", "GAT SERVO",
  "STEPPER TIEN", "DELAY NAP", "BAT VAN NAP", "DANG VAN NAP", "TAT VAN NAP",
  "STEPPER HOME 2", "DELAY HOME",
  "TEST BANG TAI", "FAULT"
};

uint8_t state = ST_IDLE;
bool automaticMode = false;
unsigned long stateSince = 0;
unsigned long pumpSince = 0;
unsigned long capSince = 0;
char faultText[24] = "";
bool faultStopSeen = false;

// ----------------------------- CAM BIEN ------------------------------------
const char* const CB_NAME[3] = {"CB1", "CB2", "CB3"};
const uint8_t CB_PIN[3] = {CB1_PIN, CB2_PIN, CB3_PIN};
const char* const KEY_ACT[3] = {"act1v2", "act2v2", "act3v2"};
const char* const KEY_PUL[3] = {"pul1v2", "pul2v2", "pul3v2"};
// Cuc tinh mac dinh: CB1 HIGH=DETECT (theo log cu). CB2/CB3 CHUA XAC NHAN:
// do bang lenh ? roi dat bang H2/L2/H3/L3 (luu NVS).
uint8_t cbActive[3] = {LOW, LOW, LOW};   // trang thai binh thuong = 1 (HIGH), co chai = 0
bool cbPullup[3] = {true, false, true};  // CB1/CB3 pull-up noi chong troi; CB2 (GPIO35) can pull-up NGOAI
int cbRaw[3] = {0, 0, 0};
int cbStable[3] = {0, 0, 0};
unsigned long cbRawSince[3] = {0, 0, 0};
bool gateArmed = false;
unsigned long gateClearSince = 0;
unsigned long lostSince = 0;
bool monitorRaw = false;
Preferences prefs;

// ----------------------------- BANG TAI ------------------------------------
bool conveyorOn = false;
bool boosting = false;
unsigned long conveyorSince = 0;

// ----------------------------- UART / USB ----------------------------------
bool slaveSeen = false;
unsigned long lastPing = 0;
unsigned long lastPong = 0;
bool stopPending = false;
uint8_t stopTries = 0;
unsigned long lastStopTx = 0;
String serialLine;
String uartLine;

// ----------------------------- HC-SR04 / LCD -------------------------------
int distanceCm = -1;
unsigned long lastDistance = 0;
unsigned long lastLcd = 0;
unsigned long lastMonitor = 0;
bool lcdOK = false;
uint8_t lcdRow = 0;
char lcdShadow[2][17] = {"", ""};
const uint8_t LCD_BACKLIGHT = 0x08;
const unsigned long LCD_RECOVER_MS = 3000;  // tu khoi phuc LCD dinh ky

// ----------------------------- NUT BAM -------------------------------------
bool startRaw = false;
bool startStable = false;
unsigned long startSince = 0;

// ============================================================================
// PWM tuong thich ESP32 core 2.x va 3.x
// ============================================================================
bool stopped();
void pwmBegin(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(ch, PWM_FREQ, PWM_BITS);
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
// LCD I2C (PCF8574) CHI DUNG Wire.h, 16x2
// Anh xa: P0=RS P1=RW P2=EN P3=BL P4..P7=D4..D7
// ============================================================================
void lcdExpander(uint8_t data) {
  Wire.beginTransmission(LCD_ADDR);
  Wire.write((uint8_t)(data | LCD_BACKLIGHT));
  Wire.endTransmission();
}
void lcdPulse(uint8_t data) {
  lcdExpander(data | 0x04);
  delayMicroseconds(2);
  lcdExpander(data & (uint8_t)~0x04);
  delayMicroseconds(50);
}
void lcdSend(uint8_t value, uint8_t rs) {
  lcdPulse((uint8_t)((value & 0xF0) | rs));
  lcdPulse((uint8_t)(((value << 4) & 0xF0) | rs));
}
void lcdCommand(uint8_t c) { lcdSend(c, 0); }
void lcdInit() {
  delay(50);
  lcdPulse(0x30); delay(5);
  lcdPulse(0x30); delay(5);
  lcdPulse(0x30); delay(2);
  lcdPulse(0x20); delay(2);   // 4-bit
  lcdCommand(0x28);           // 2 dong, 5x8
  lcdCommand(0x08);           // tat hien thi
  lcdCommand(0x01); delay(3); // xoa
  lcdCommand(0x06);           // tang con tro
  lcdCommand(0x0C);           // bat hien thi, tat con tro
}
// Dua LCD ve lai che do 4-bit khi bi nhieu (bom/relay) lam lech nibble.
// Khong xoa man hinh de khong nhap nhay; cac dong se duoc ve lai.
void lcdRecover() {
  lcdPulse(0x30); delay(5);
  lcdPulse(0x30); delay(1);
  lcdPulse(0x30); delay(1);
  lcdPulse(0x20); delay(1);
  lcdCommand(0x28);
  lcdCommand(0x0C);
  lcdCommand(0x06);
  lcdShadow[0][0] = 0;
  lcdShadow[1][0] = 0;
}
void lcdPrintRow(uint8_t row, const char* text) {
  lcdCommand((uint8_t)(0x80 | (row ? 0x40 : 0x00)));
  uint8_t i = 0;
  for (; i < 16 && text[i]; i++) lcdSend((uint8_t)text[i], 1);
  for (; i < 16; i++) lcdSend(' ', 1);
}
void lcdUpdate() {
  if (!lcdOK) return;
  unsigned long now = millis();
  if (now - lastLcd < 250) return;
  lastLcd = now;
  static unsigned long lastRecover = 0;
  if (now - lastRecover >= LCD_RECOVER_MS) {
    lastRecover = now;
    lcdRecover();
  }
  char line[17];
  if (lcdRow == 0) {
    if (state == ST_FAULT) snprintf(line, sizeof(line), "F:%s", faultText);
    else if (stopped()) snprintf(line, sizeof(line), "STOP BUTTON");
    else snprintf(line, sizeof(line), "%s", STATE_NAME[state]);
  } else {
    char d[6];
    if (distanceCm >= 0) snprintf(d, sizeof(d), "%3d", distanceCm);
    else snprintf(d, sizeof(d), "---");
    snprintf(line, sizeof(line), "CB:%c%c%c D:%s %s",
             cbStable[0] ? '1' : '0',
             cbStable[1] ? '1' : '0',
             cbStable[2] ? '1' : '0',
             d, (slaveSeen && (now - lastPong <= LINK_TIMEOUT_MS)) ? "OK" : "--");
  }
  if (strcmp(line, lcdShadow[lcdRow]) != 0) {
    lcdPrintRow(lcdRow, line);
    strncpy(lcdShadow[lcdRow], line, 16);
    lcdShadow[lcdRow][16] = 0;
  }
  lcdRow ^= 1;
}

// ============================================================================
// TIEN ICH
// ============================================================================
bool stopLevel = false;
bool stopRawPrev = false;
unsigned long stopSince = 0;
bool stopped() { return stopLevel; }
void updateStop() {
  unsigned long now = millis();
  bool r = (digitalRead(STOP_PIN) == HIGH);
  if (r != stopRawPrev) { stopRawPrev = r; stopSince = now; }
  if (stopLevel != stopRawPrev && now - stopSince >= STOP_FILTER_MS) stopLevel = stopRawPrev;
}
bool slaveOK() { return slaveSeen && (millis() - lastPong <= LINK_TIMEOUT_MS); }

void sendSlave(const char* cmd) {
  sendFrame(cmd);
  Serial.print("MASTER TX: "); Serial.println(cmd);
}

void conveyorStop() {
  pwmWrite(RPWM_PIN, RPWM_CH, 0);
  pwmWrite(LPWM_PIN, LPWM_CH, 0);
  digitalWrite(REN_PIN, LOW);
  digitalWrite(LEN_PIN, LOW);
  conveyorOn = false;
  boosting = false;
}
void conveyorRun() {
  if (!conveyorOn) {
    digitalWrite(REN_PIN, HIGH);
    digitalWrite(LEN_PIN, HIGH);
    pwmWrite(LPWM_PIN, LPWM_CH, 0);
    pwmWrite(RPWM_PIN, RPWM_CH, PWM_START);
    conveyorOn = true;
    boosting = true;
    conveyorSince = millis();
    Serial.println("CONVEYOR ON 255");
  } else if (boosting && millis() - conveyorSince >= BOOST_MS) {
    pwmWrite(RPWM_PIN, RPWM_CH, PWM_RUN);
    boosting = false;
    Serial.println("CONVEYOR PWM 180");
  }
}

void changeState(uint8_t s) {
  state = s;
  stateSince = millis();
  if (s >= ST_WAIT_CB1 && s <= ST_WAIT_CB3) {
    gateArmed = false;
    gateClearSince = 0;
  }
  lostSince = 0;
  Serial.print("STATE -> "); Serial.println(STATE_NAME[s]);
}

void requestSlaveStop() {
  stopPending = true;
  stopTries = 1;
  lastStopTx = millis();
  sendSlave("STOP_ALL");
}
void stopAll(const char* cause) {
  conveyorStop();
  automaticMode = false;
  requestSlaveStop();
  changeState(ST_IDLE);
  Serial.print("STOP: "); Serial.println(cause);
}
void fault(const char* cause) {
  conveyorStop();
  automaticMode = false;
  strncpy(faultText, cause, sizeof(faultText) - 1);
  faultText[sizeof(faultText) - 1] = 0;
  requestSlaveStop();
  faultStopSeen = stopped();
  changeState(ST_FAULT);
  Serial.print("FAULT: "); Serial.println(cause);
  Serial.println("Kiem tra roi gui X, hoac nhan roi nha nut STOP de reset");
}

// ============================================================================
// CAM BIEN
// ============================================================================
void applySensorMode(uint8_t i) {
  bool pull = cbPullup[i] && i != 1;  // GPIO35 khong co pull noi
  pinMode(CB_PIN[i], pull ? INPUT_PULLUP : INPUT);
}
void loadConfig() {
  prefs.begin("bottle", false);
  for (uint8_t i = 0; i < 3; i++) {
    uint8_t a = prefs.getUChar(KEY_ACT[i], cbActive[i]);
    cbActive[i] = (a == LOW) ? LOW : HIGH;
    cbPullup[i] = (i != 1) && (prefs.getUChar(KEY_PUL[i], cbPullup[i] ? 1 : 0) != 0);
  }
}
void saveSensor(uint8_t i) {
  prefs.putUChar(KEY_ACT[i], cbActive[i]);
  prefs.putUChar(KEY_PUL[i], cbPullup[i] ? 1 : 0);
}
bool detect(uint8_t i) { return cbStable[i] == cbActive[i]; }
void reportSensor(uint8_t i) {
  Serial.print(CB_NAME[i]); Serial.print(" GPIO"); Serial.print(CB_PIN[i]);
  Serial.print(" RAW="); Serial.print(digitalRead(CB_PIN[i]));
  Serial.print(" STABLE="); Serial.print(cbStable[i]);
  Serial.print(" ACTIVE="); Serial.print(cbActive[i]);
  Serial.print(cbPullup[i] ? " PULLUP" : " INPUT");
  Serial.println(detect(i) ? " DETECT" : " CLEAR");
}
void updateSensors() {
  unsigned long now = millis();
  for (uint8_t i = 0; i < 3; i++) {
    int v = digitalRead(CB_PIN[i]);
    if (v != cbRaw[i]) { cbRaw[i] = v; cbRawSince[i] = now; }
    if (cbStable[i] != cbRaw[i] && now - cbRawSince[i] >= sensorFilterMs) {
      cbStable[i] = cbRaw[i];
      reportSensor(i);
    }
  }
}
// Trong luc delay sau DETECT: neu cam bien mat tin hieu on dinh >= CONFIRM_LOST_MS
// (chai khong con, hoac cam bien troi) thi huy, khong bom/gat.
bool confirmLost(uint8_t i) {
  unsigned long now = millis();
  if (detect(i)) { lostSince = 0; return false; }
  if (!lostSince) lostSince = now;
  if (now - lostSince >= CONFIRM_LOST_MS) {
    Serial.print(CB_NAME[i]); Serial.println(" MAT TIN HIEU TRONG DELAY => HUY, CHAY LAI");
    return true;
  }
  return false;
}
// SensorGate: phai thay CLEAR on dinh >= CLEAR_MS moi ARM, sau do DETECT moi la su kien hop le.
bool sensorEvent(uint8_t i) {
  unsigned long now = millis();
  conveyorRun();
  if (!gateArmed) {
    if (!detect(i)) {
      if (!gateClearSince) gateClearSince = now;
      if (now - gateClearSince >= CLEAR_MS) {
        gateArmed = true;
        Serial.print(CB_NAME[i]); Serial.println(" ARMED");
      }
    } else {
      gateClearSince = 0;
    }
    if (!gateArmed && now - stateSince >= GATE_TIMEOUT_MS) {
      char msg[24];
      snprintf(msg, sizeof(msg), "%s STUCK DETECT", CB_NAME[i]);
      fault(msg);
    }
    return false;
  }
  if (detect(i)) return true;
  if (i != 0 && now - stateSince >= STAGE_TIMEOUT_MS) {
    char msg[24];
    snprintf(msg, sizeof(msg), "%s TIMEOUT", CB_NAME[i]);
    fault(msg);
  }
  return false;
}

// ============================================================================
// QUY TRINH
// ============================================================================
void startPump() {
  if (stopped()) { Serial.println("STOP ACTIVE"); return; }
  if (!slaveOK()) { fault("SLAVE OFFLINE"); return; }
  conveyorStop();
  sendSlave("PUMP_ARM");
  changeState(ST_WAIT_ARM);
}
void startAuto() {
  if (stopped()) { Serial.println("STOP ACTIVE"); return; }
  if (state != ST_IDLE) { Serial.println("BUSY / FAULT: gui X de reset"); return; }
  automaticMode = true;
  sendFrame("PING");
  changeState(ST_PING);
}
void sendMove() {
  char buf[28];
  snprintf(buf, sizeof(buf), "MOVE_PULSES:%u", (unsigned)stepperPulses);
  sendSlave(buf);
}
unsigned long moveTimeoutMs() {
  return (unsigned long)stepperPulses * STEP_INTERVAL_US / 1000UL + 5000UL;
}

void receiveSlave(String message) {
  message.trim();
  if (!message.length()) return;
  if (message == "PONG") { slaveSeen = true; lastPong = millis(); return; }
  Serial.print("MASTER RX: "); Serial.println(message);

  if (message == "READY") {
    if (state != ST_IDLE && state != ST_FAULT) fault("SLAVE REBOOT");
    return;
  }
  if (message.startsWith("ALARM:")) {
    if (state != ST_IDLE && state != ST_FAULT) fault("SLAVE ALARM");
    return;
  }
  if (message == "ACK:STOP_ALL") { stopPending = false; return; }

  // ACK nguy hiem khong dung state -> dung ngay
  if (message == "ACK:PUMP_ON" && state != ST_WAIT_ON) { fault("PUMP_ON UNEXPECTED"); return; }
  if (message == "ACK:CAP_ON" && state != ST_WAIT_CAP_ON) { fault("CAP_ON UNEXPECTED"); return; }

  if (message == "ACK:SERVO_HOME" && state == ST_SERVO_HOME) {
    sendSlave("HOME");
    changeState(ST_STEP_HOME);
  } else if (message == "ACK:HOME_DONE" && state == ST_STEP_HOME) {
    changeState(ST_WAIT_CB1);
  } else if (message == "ACK:PUMP_ARMED" && state == ST_WAIT_ARM) {
    sendSlave("PUMP_ON");
    changeState(ST_WAIT_ON);
  } else if (message == "ACK:PUMP_ON" && state == ST_WAIT_ON) {
    pumpSince = millis();
    changeState(ST_PUMPING);
    Serial.print("PUMP ACK ON => START "); Serial.print(PUMP_RUN_MS); Serial.println("MS");
  } else if (message == "ACK:PUMP_OFF" && state == ST_WAIT_OFF) {
    Serial.print("PUMP ACK OFF, ELAPSED="); Serial.println(millis() - pumpSince);
    if (automaticMode) changeState(ST_WAIT_CB2);
    else changeState(ST_IDLE);
  } else if (message == "ACK:SERVO_CYCLE_DONE" && state == ST_SERVO_CYCLE) {
    Serial.print("SERVO ACK OK, elapsed_ms="); Serial.println(millis() - stateSince);
    changeState(ST_WAIT_CB3);
  } else if (message == "ACK:MOVE_DONE" && state == ST_MOVE) {
    changeState(ST_PRE_CAP);
  } else if (message == "ACK:CAP_ON" && state == ST_WAIT_CAP_ON) {
    capSince = millis();
    changeState(ST_CAPPING);
  } else if (message == "ACK:CAP_OFF" && state == ST_WAIT_CAP_OFF) {
    sendSlave("HOME");
    changeState(ST_HOME2);
  } else if (message == "ACK:HOME_DONE" && state == ST_HOME2) {
    changeState(ST_POST_HOME);
  } else if (message == "ACK:SERVO_CYCLE_DONE") {
    // ACK retransmit after already transitioning to CB3; do not repeat any action.
    Serial.println("SERVO ACK LAP LAI, BO QUA");
  } else {
    Serial.println("ACK/MSG KHONG KHOP STATE - BO QUA");
  }
}

void process() {
  unsigned long now = millis();
  switch (state) {
    case ST_IDLE:
    case ST_FAULT:
      conveyorStop();
      break;
    case ST_TEST_CONV:
      conveyorRun();
      break;
    case ST_PING:
      conveyorStop();
      if (slaveSeen && lastPong >= stateSince) {
        sendSlave("SERVO_HOME");
        changeState(ST_SERVO_HOME);
      } else if (now - stateSince >= PING_START_TIMEOUT_MS) {
        fault("NO PONG");
      }
      break;
    case ST_SERVO_HOME:
      conveyorStop();
      if (now - stateSince >= SERVO_HOME_TIMEOUT_MS) fault("SERVO HOME TIMEOUT");
      break;
    case ST_STEP_HOME:
    case ST_HOME2:
      conveyorStop();
      if (now - stateSince >= HOME_TIMEOUT_MS) fault("HOME TIMEOUT");
      break;

    case ST_WAIT_CB1:
      if (sensorEvent(0)) {
        conveyorStop();
        Serial.println("CB1 DETECT => STOP CONVEYOR, WAIT 1S");
        changeState(ST_PUMP_DELAY);
      }
      break;
    case ST_PUMP_DELAY:
      conveyorStop();
      if (confirmLost(0)) { changeState(ST_WAIT_CB1); break; }
      if (now - stateSince >= PUMP_DELAY_MS) startPump();
      break;
    case ST_WAIT_ARM:
    case ST_WAIT_ON:
    case ST_WAIT_OFF:
      conveyorStop();
      if (now - stateSince >= ACK_TIMEOUT_MS) fault("PUMP ACK TIMEOUT");
      break;
    case ST_PUMPING:
      conveyorStop();
      if (now - pumpSince >= PUMP_RUN_MS) {
        sendSlave("PUMP_OFF");
        changeState(ST_WAIT_OFF);
      }
      break;

    case ST_WAIT_CB2:
      if (sensorEvent(1)) {
        conveyorStop();
        Serial.println("CB2 DETECT => STOP CONVEYOR, WAIT 1S");
        changeState(ST_SERVO_DELAY);
      }
      break;
    case ST_SERVO_DELAY:
      conveyorStop();
      if (confirmLost(1)) { changeState(ST_WAIT_CB2); break; }
      if (now - stateSince >= SERVO_DELAY_MS) {
        sendSlave("SERVO_AUTO");
        changeState(ST_SERVO_CYCLE);
      }
      break;
    case ST_SERVO_CYCLE:
      conveyorStop();
      if (now - stateSince >= SERVO_CYCLE_TIMEOUT_MS) {
        Serial.print("SERVO ACK KHONG DEN; elapsed_ms="); Serial.println(now - stateSince);
        Serial.print("UART bad frames="); Serial.println(badFrames);
        fault("SERVO CYCLE TIMEOUT");
      }
      break;

    case ST_WAIT_CB3:
      if (sensorEvent(2)) {
        conveyorStop();
        Serial.println("CB3 DETECT => STOP CONVEYOR, STEPPER TIEN");
        sendMove();
        changeState(ST_MOVE);
      }
      break;
    case ST_MOVE:
      conveyorStop();
      if (now - stateSince >= moveTimeoutMs()) fault("MOVE TIMEOUT");
      break;
    case ST_PRE_CAP:
      conveyorStop();
      if (now - stateSince >= PRE_CAP_DELAY_MS) {
        sendSlave("CAP_ON");
        changeState(ST_WAIT_CAP_ON);
      }
      break;
    case ST_WAIT_CAP_ON:
    case ST_WAIT_CAP_OFF:
      conveyorStop();
      if (now - stateSince >= ACK_TIMEOUT_MS) fault("CAP ACK TIMEOUT");
      break;
    case ST_CAPPING:
      conveyorStop();
      if (now - capSince >= CAP_RUN_MS) {
        sendSlave("CAP_OFF");
        changeState(ST_WAIT_CAP_OFF);
      }
      break;
    case ST_POST_HOME:
      conveyorStop();
      if (now - stateSince >= POST_HOME_DELAY_MS) {
        Serial.println("CHU KY XONG => BANG TAI CHAY LAI");
        changeState(ST_WAIT_CB1);
      }
      break;
    default:
      fault("BAD STATE");
      break;
  }
}

// ============================================================================
// UART / USB
// ============================================================================
void readSlave() {
  uint16_t budget = 128;
  while (Serial2.available() && budget-- > 0) {
    uint8_t c = (uint8_t)Serial2.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (uartLine.length() > 0 || uartDirty) {
        String payload;
        if (!uartDirty && decodeFrame(uartLine, payload)) receiveSlave(payload);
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
  Serial.print("STATE="); Serial.println(STATE_NAME[state]);
  Serial.print("AUTO="); Serial.println(automaticMode ? "YES" : "NO");
  Serial.print("SLAVE="); Serial.println(slaveOK() ? "ONLINE" : "OFFLINE");
  Serial.print("CONVEYOR="); Serial.println(conveyorOn ? "ON" : "OFF");
  Serial.print("STOP_BUTTON="); Serial.println(stopped() ? "ACTIVE" : "OK");
  Serial.print("STEPPER_PULSES="); Serial.println(stepperPulses);
  Serial.print("SENSOR_FILTER_MS="); Serial.println(sensorFilterMs);
  Serial.print("DISTANCE_CM="); Serial.println(distanceCm);
  for (uint8_t i = 0; i < 3; i++) reportSensor(i);
  if (state == ST_PUMPING) {
    Serial.print("PUMP TIMER="); Serial.println(millis() - pumpSince);
  }
  if (state == ST_FAULT) {
    Serial.print("FAULT="); Serial.println(faultText);
  }
}
void printHelp() {
  Serial.println("LENH: ON/A=AUTO  X/OFF=STOP/RESET  ?=STATUS  M=MONITOR RAW");
  Serial.println("      C=TEST BANG TAI  B=TEST BOM  N<xung>=SO XUNG STEPPER (tam thoi)");
  Serial.println("      H/L[1-3]=CB muc DETECT HIGH/LOW  U/I[1,3]=INPUT_PULLUP/INPUT");
  Serial.println("      K=HIEU CHUAN (khong co chai: muc hien tai = binh thuong)  F<ms>=LOC CB");
}
int sensorIndexFrom(const String& s) {
  if (s.length() == 1) return 0;
  if (s.length() == 2 && s[1] >= '1' && s[1] <= '3') return s[1] - '1';
  return -1;
}
void command(String s) {
  s.trim();
  s.toUpperCase();
  if (!s.length()) return;

  if (s == "X" || s == "OFF") { stopAll("OPERATOR"); return; }
  if (s == "?") { printStatus(); return; }
  if (s == "ON" || s == "A") { startAuto(); return; }
  if (s == "M") {
    monitorRaw = !monitorRaw;
    Serial.println(monitorRaw ? "MONITOR RAW ON" : "MONITOR RAW OFF");
    return;
  }
  if (s == "C") {
    if (state != ST_IDLE || stopped()) Serial.println("BUSY/STOP ACTIVE");
    else { automaticMode = false; changeState(ST_TEST_CONV); }
    return;
  }
  if (s == "B") {
    if (state != ST_IDLE) Serial.println("BUSY");
    else { automaticMode = false; startPump(); }
    return;
  }
  if (s == "K") {
    if (state != ST_IDLE) { Serial.println("CHI HIEU CHUAN KHI IDLE"); return; }
    unsigned long now = millis();
    for (uint8_t i = 0; i < 3; i++) {
      if (now - cbRawSince[i] < 1000) {
        Serial.print(CB_NAME[i]); Serial.println(" CHUA ON DINH 1s - KHONG CO CHAI/VAT, DUNG TAY, THU LAI");
        return;
      }
    }
    for (uint8_t i = 0; i < 3; i++) {
      cbActive[i] = cbStable[i] ? LOW : HIGH;   // muc hien tai = binh thuong, DETECT = muc doi nghich
      saveSensor(i);
      reportSensor(i);
    }
    Serial.println("DA HIEU CHUAN: muc hien tai = KHONG CO CHAI");
    return;
  }
  if (s[0] == 'F') {
    long v = s.substring(1).toInt();
    if (v < 2 || v > 100) { Serial.println("F<ms> 2..100, vd F10"); return; }
    sensorFilterMs = (unsigned long)v;
    Serial.print("SENSOR FILTER MS="); Serial.println(sensorFilterMs);
    return;
  }
  if (s[0] == 'N') {
    if (state != ST_IDLE) { Serial.println("CHI DOI KHI IDLE"); return; }
    long v = s.substring(1).toInt();
    if (v < 1 || v > SLAVE_MAX_MOVE_PULSES) {
      Serial.print("XUNG PHAI 1.."); Serial.println(SLAVE_MAX_MOVE_PULSES);
      return;
    }
    stepperPulses = (uint16_t)v;
    Serial.print("STEPPER_PULSES="); Serial.print(stepperPulses);
    Serial.println(" (tam thoi, mat khi reset)");
    return;
  }
  if (s[0] == 'H' || s[0] == 'L' || s[0] == 'U' || s[0] == 'I') {
    int i = sensorIndexFrom(s);
    if (i < 0) { printHelp(); return; }
    if (state != ST_IDLE) { Serial.println("CHI DOI CB KHI IDLE"); return; }
    if (s[0] == 'H') cbActive[i] = HIGH;
    else if (s[0] == 'L') cbActive[i] = LOW;
    else {
      if (i == 1) { Serial.println("GPIO35 KHONG CO PULL NOI - DUNG PULL-UP NGOAI"); return; }
      cbPullup[i] = (s[0] == 'U');
      applySensorMode(i);
    }
    saveSensor(i);
    cbRaw[i] = digitalRead(CB_PIN[i]);
    cbStable[i] = cbRaw[i];
    cbRawSince[i] = millis();
    Serial.println("DA LUU CAU HINH CB");
    reportSensor(i);
    return;
  }
  printHelp();
}
void readUSB() {
  uint16_t budget = 80;
  while (Serial.available() && budget-- > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { command(serialLine); serialLine = ""; }
    else if (serialLine.length() < 32) serialLine += c;
    else serialLine = "";
  }
}

// ============================================================================
// START / DISTANCE
// ============================================================================
void updateStartButton() {
  unsigned long now = millis();
  bool v = (digitalRead(START_PIN) == HIGH);
  if (v != startRaw) { startRaw = v; startSince = now; }
  if (startStable != startRaw && now - startSince >= 50) {
    startStable = startRaw;
    if (startStable) {
      Serial.println("START BUTTON");
      startAuto();
    }
  }
}
void updateDistance() {
  unsigned long now = millis();
  if (now - lastDistance < 500) return;
  lastDistance = now;
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long d = pulseIn(ECHO_PIN, HIGH, 12000UL);
  distanceCm = d ? (int)(d / 58UL) : -1;  // chi giam sat/hien thi
}

// ============================================================================
// LCD (I2C cham) va HC-SR04 (pulseIn) chay task rieng o core 0 de KHONG chan
// vong lap chinh => cam bien/dung bang tai phan ung nhanh.
void uiTask(void* arg) {
  (void)arg;
  for (;;) {
    updateDistance();
    lcdUpdate();
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void setup() {
  // Dua dau ra ve trang thai an toan truoc het
  pinMode(REN_PIN, OUTPUT); digitalWrite(REN_PIN, LOW);
  pinMode(LEN_PIN, OUTPUT); digitalWrite(LEN_PIN, LOW);
  pinMode(RPWM_PIN, OUTPUT); digitalWrite(RPWM_PIN, LOW);
  pinMode(LPWM_PIN, OUTPUT); digitalWrite(LPWM_PIN, LOW);
  pwmBegin(RPWM_PIN, RPWM_CH);
  pwmBegin(LPWM_PIN, LPWM_CH);
  conveyorStop();

  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  pinMode(STOP_PIN, INPUT_PULLDOWN);
  pinMode(START_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT); digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  loadConfig();
  for (uint8_t i = 0; i < 3; i++) {
    applySensorMode(i);
    cbRaw[i] = digitalRead(CB_PIN[i]);
    cbStable[i] = cbRaw[i];
    cbRawSince[i] = millis();
  }
  stopRawPrev = (digitalRead(STOP_PIN) == HIGH);
  stopLevel = stopRawPrev;
  startRaw = (digitalRead(START_PIN) == HIGH);
  startStable = startRaw;

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);  // 100kHz chong nhieu tot hon 400kHz
  Wire.setTimeOut(20);
  Wire.beginTransmission(LCD_ADDR);
  lcdOK = (Wire.endTransmission() == 0);
  if (lcdOK) { lcdInit(); lcdPrintRow(0, BUILD_ID); lcdPrintRow(1, "KHOI DONG..."); }

  lastPing = millis() - PING_MS;
  Serial.println();
  Serial.println(BUILD_ID);
  Serial.print("RESET REASON: "); Serial.println(resetReasonName(esp_reset_reason()));
  Serial.print("LCD: "); Serial.println(lcdOK ? "OK" : "KHONG THAY");
  printHelp();
  printStatus();
  xTaskCreatePinnedToCore(uiTask, "ui", 4096, NULL, 1, NULL, 0);
}

void loop() {
  unsigned long now = millis();

  updateStop();
  if (stopped() && state != ST_IDLE && state != ST_FAULT) stopAll("PHYSICAL STOP");

  readSlave();
  reportBadFrames();
  readUSB();
  updateSensors();
  updateStartButton();

  if (now - lastPing >= PING_MS) { lastPing = now; sendFrame("PING"); }

  // Gui lai STOP_ALL cho den khi co ACK (toi da 5 lan)
  if (stopPending && now - lastStopTx >= 300) {
    if (stopTries < 5) { stopTries++; lastStopTx = now; sendSlave("STOP_ALL"); }
    else { stopPending = false; Serial.println("CANH BAO: KHONG CO ACK:STOP_ALL"); }
  }

  if (state != ST_IDLE && state != ST_FAULT && state != ST_TEST_CONV &&
      state != ST_PING && !slaveOK()) {
    Serial.print("UART LOST: ms tu PONG cuoi="); Serial.println(now - lastPong);
    fault("UART LOST");
  }

  // Reset FAULT bang nut STOP: nhan roi nha
  if (state == ST_FAULT) {
    if (stopped()) faultStopSeen = true;
    else if (faultStopSeen) {
      faultStopSeen = false;
      changeState(ST_IDLE);
      Serial.println("FAULT DA RESET BANG NUT STOP");
    }
  }

  process();

  if (monitorRaw && now - lastMonitor >= 500) {
    lastMonitor = now;
    Serial.print("RAW CB1="); Serial.print(digitalRead(CB1_PIN));
    Serial.print(" CB2="); Serial.print(digitalRead(CB2_PIN));
    Serial.print(" CB3="); Serial.print(digitalRead(CB3_PIN));
    Serial.print(" STOP="); Serial.print(digitalRead(STOP_PIN));
    Serial.print(" START="); Serial.println(digitalRead(START_PIN));
  }
  delay(1);
}