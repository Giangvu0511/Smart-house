/*
  ================= SLAVE ARDUINO - FIXED VERSION =================
  Thay đổi:
  1. Chuyển RS485 từ SoftwareSerial -> HardwareSerial (Serial1)
  2. Cải thiện timing để tránh mất frame
  3. Thêm debug rõ ràng hơn
  4. Cập nhật relay state ngay sau khi nhận lệnh từ master
  5. FIX: Thay printf() bằng print() cho Arduino AVR
*/

#include <OneWire.h>
#include "JSY_MK194.h"
#include <DallasTemperature.h>
#include <ModbusRTU.h>
#include <math.h>

#include <EEPROM.h>
// *** QUAN TRỌNG: Arduino UNO chỉ có 1 UART phần cứng (Serial) ***
// Nếu dùng UNO: giữ nguyên SoftwareSerial nhưng PHẢI tăng baud lên 19200
// Nếu dùng Mega/Leonardo: dùng Serial1 (hardware UART)

// Uncomment dòng phù hợp với board:
// #define USE_HARDWARE_SERIAL  // Mega/Leonardo
#define USE_SOFTWARE_SERIAL  // UNO (nhưng nên dùng baud 19200)

#ifdef USE_HARDWARE_SERIAL
  // Mega: Serial1 (TX=18, RX=19), Serial2 (TX=16, RX=17)
  #define RS485Serial Serial1
#else
  #include <SoftwareSerial.h>
  #define RX_RS485 3
  #define TX_RS485 5
  SoftwareSerial RS485Serial(RX_RS485, TX_RS485);
#endif

#include <SoftwareSerial.h>

//=================CHỨC NĂNG=========================
#define WATERFLOW
#define JSY
#define TEMPERATURE
#define FIRE
#define SERIAL_CMD
#define RS485

// ======================= PIN =======================
const int RELAY_MAIN_PIN   = 8;
const int FIRE_SENSOR_PIN  = 7;
const int BUZZER_FIRE_PIN  = 13;
const int SENSOR_PWR_PIN   = 9;
bool localRelayOverride = false;
bool localRelayStateOn  = true;

// ===== DS18B20 ===============================
#define ONE_WIRE_BUS 6
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
float tempC = 0;
const float MAX_TEMP = 45.0;
bool enableTemp = true;

const unsigned long TEMP_PERIOD_MS  = 1000;
const unsigned long DS18B20_CONV_MS = 750;

unsigned long lastTempStart = 0;
unsigned long tempStartAt   = 0;
bool tempPending = false;

// ======================= JSY =======================
SoftwareSerial jsySerial(10, 11);
JSY_MK194 jsy(jsySerial);

unsigned long prevJSY = 0;
bool enableJSY = true;

const float MAX_CURRENT = 20.0;
const float MIN_VOLTAGE = 180.0;
const float MAX_VOLTAGE = 250.0;

float cacheP = 0;
float cacheV = 0;
float cacheI = 0;

// ======================= WATER =======================
volatile unsigned int flow_frequency = 0;
unsigned long flowCurrentTime = 0;
unsigned long flowLastTime = 0;
float totalLiters = 0;
float W_m3 = 0;

// ======================= PERSISTENCE (EEPROM) =======================
// Lưu tổng nước theo mL để tránh trôi số float và giữ được khi mất điện
const int EEPROM_ADDR_TOTAL_ML = 0;
uint32_t total_mL = 0;
unsigned long lastEepSaveMs = 0;
const unsigned long EEPROM_SAVE_MS = 30000; // 30s
const byte flowSensorPin = 2;
bool enableWater = true;

void flowISR() {
  flow_frequency++;
}

// ======================= FIRE =======================
bool smokeSystemOn = true;
unsigned long sensorOnAt = 0;
const unsigned long SENSOR_WARMUP_MS = 1500;

bool autoOnPending = false;
unsigned long offAt = 0;
const unsigned long AUTO_ON_MS = 20000;

const unsigned long FIRE_CONFIRM_MS = 2000;
const unsigned long FIRE_CLEAR_MS   = 500;
bool fireStableOn = false;
unsigned long lowSince  = 0;
unsigned long highSince = 0;

bool alarmEnabled = true;
bool fireDetected = false;
// Khi phát hiện khói/cháy: tự động BẬT relay nguồn (theo yêu cầu)
bool fireForceRelayOn = false;

// ======================= MODBUS =======================
ModbusRTU mb;

#define SLAVE_ID 101

#define REG_POWER_X100_LO   0
#define REG_POWER_X100_HI   1
#define REG_FLOW_M3X1000_LO 2
#define REG_FLOW_M3X1000_HI 3
#define REG_TEMP_CX10       4
#define REG_FLAGS           5

#define COIL_RELAY_MAIN 0
#define COIL_SMOKE_PWR  1

bool relayMasterCmd = true;

// ======================= FLAGS =======================
uint16_t faultFlags = 0;
uint16_t lastFaultFlags = 0;

// ======================= TIMERS =======================
unsigned long lastPrint = 0;
unsigned long lastMbUpdate = 0;

// ======================= HELPERS =======================
float readPower()   { return jsy.power; }
float readVoltage() { return jsy.voltage; }
float readCurrent() { return jsy.current; }

static inline void setFlag(uint8_t bit, bool on) {
  if (on) faultFlags |= (1U << bit);
  else    faultFlags &= ~(1U << bit);
}

static inline void writeRegI32(uint16_t regLo, int32_t v) {
  uint16_t lo = (uint16_t)((uint32_t)v & 0xFFFF);
  uint16_t hi = (uint16_t)(((uint32_t)v >> 16) & 0xFFFF);
  mb.Hreg(regLo,     (int16_t)lo);
  mb.Hreg(regLo + 1, (int16_t)hi);
}

static inline void setFireBuzzer(bool on) {
  // Relay/buzzer chuông ở D13 kiểu ACTIVE LOW
  // on=true  -> LOW (BẬT)
  // on=false -> HIGH (TẮT)
  digitalWrite(BUZZER_FIRE_PIN, on ? LOW : HIGH);
}

static inline void setSmokeSensorPower(bool on) {
  digitalWrite(SENSOR_PWR_PIN, on ? LOW : HIGH);
  if (on) sensorOnAt = millis();
}

void doSmokeOffAndScheduleAutoOn() {
  smokeSystemOn = false;
  setSmokeSensorPower(false);
  fireStableOn = false;
  fireDetected = false;
  lowSince = highSince = 0;
  setFlag(5, false);
  setFireBuzzer(false);
  // Sau khi ngắt nguồn cảm biến khói (D9), tự động bật lại sau 20s
  autoOnPending = true;
  offAt = millis();

  // Đồng bộ coil để master/web đọc được trạng thái nguồn cảm biến khói
  mb.Coil(COIL_SMOKE_PWR, false);
}

void doSmokeOnCancelAuto() {
  smokeSystemOn = true;
  setSmokeSensorPower(true);
  fireStableOn = false;
  fireDetected = false;
  lowSince = highSince = 0;
  setFlag(5, false);
  setFireBuzzer(false);
  autoOnPending = false;

  // Đồng bộ coil để master/web đọc được trạng thái nguồn cảm biến khói
  mb.Coil(COIL_SMOKE_PWR, true);
}

// ======================= SETUP =======================
void setupRelays() {
  pinMode(RELAY_MAIN_PIN, OUTPUT);
  digitalWrite(RELAY_MAIN_PIN, HIGH);

  pinMode(BUZZER_FIRE_PIN, OUTPUT);
  digitalWrite(BUZZER_FIRE_PIN, HIGH);
}

void setupPins() {
  pinMode(FIRE_SENSOR_PIN, INPUT_PULLUP);
  pinMode(SENSOR_PWR_PIN, OUTPUT);
  digitalWrite(SENSOR_PWR_PIN, LOW);

  pinMode(flowSensorPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(flowSensorPin), flowISR, RISING);
}

void setupSensors() {
  sensors.begin();
  sensors.setWaitForConversion(false);
}

void setupRS485() {
  #ifdef USE_HARDWARE_SERIAL
    RS485Serial.begin(9600);  // Hardware UART tốt hơn
  #else
    RS485Serial.begin(9600);  // Software - nếu lỗi frame thì tăng lên 19200
  #endif
  
  mb.begin(&RS485Serial);
  mb.slave(SLAVE_ID);

  mb.addHreg(REG_POWER_X100_LO);
  mb.addHreg(REG_POWER_X100_HI);
  mb.addHreg(REG_FLOW_M3X1000_LO);
  mb.addHreg(REG_FLOW_M3X1000_HI);
  mb.addHreg(REG_TEMP_CX10);
  mb.addHreg(REG_FLAGS);

  mb.addCoil(COIL_RELAY_MAIN);
  mb.addCoil(COIL_SMOKE_PWR);

  mb.Coil(COIL_RELAY_MAIN, true);
  mb.Coil(COIL_SMOKE_PWR, true);
}

void setup() {
  Serial.begin(115200);


  // Restore water total after reboot/power loss
#if defined(ESP32) || defined(ESP8266)
  EEPROM.begin(64);
#endif
  EEPROM.get(EEPROM_ADDR_TOTAL_ML, total_mL);
  if (total_mL == 0xFFFFFFFFUL) total_mL = 0;
  totalLiters = total_mL / 1000.0f;
  W_m3 = totalLiters / 1000.0f;

  setupRelays();
  setupPins();
  setupSensors();

  jsySerial.begin(9600);

#ifdef RS485
  setupRS485();
#endif

  doSmokeOnCancelAuto();

  Serial.println("=== SLAVE READY (FIXED) ===");
  Serial.print("Slave ID: ");
  Serial.println(SLAVE_ID);
  #ifdef USE_HARDWARE_SERIAL
    Serial.println("RS485: Hardware Serial");
  #else
    Serial.println("RS485: Software Serial");
  #endif
}

// ======================= LOOP =======================
void loop() {
  unsigned long now = millis();

#ifdef RS485
  processRS485();
  handleMasterControls();
#endif

#ifdef WATERFLOW
  processWaterFlow();
#endif

#ifdef TEMPERATURE
  temperatureTaskAsync();
#endif

#ifdef JSY
  readJSY();
#endif

#ifdef SERIAL_CMD
  readSerialCommand();
#endif

#ifdef FIRE
  handleSmokeAutoOn();
  updateSmokeLogic();
#endif

#ifdef RS485
  if (now - lastMbUpdate >= 200) {
    lastMbUpdate = now;
    updateModbusData();
  }
#endif

  if (now - lastPrint >= 2000) { // 2s để giảm spam
    lastPrint = now;
    Serial.println("===== SLAVE DATA =====");
    Serial.print("ID="); Serial.print(SLAVE_ID);
    Serial.print(" | P="); Serial.print(cacheP, 2); Serial.print("W");
    Serial.print(" | V="); Serial.print(cacheV, 1); Serial.print("V");
    Serial.print(" | I="); Serial.print(cacheI, 2); Serial.println("A");
    
    Serial.print("Flow="); Serial.print(W_m3, 3); Serial.print("m3");
    Serial.print(" | T="); Serial.print(tempC, 1); Serial.print("C");
    Serial.print(" | FLAGS=0x"); Serial.println(faultFlags, HEX);
    
    Serial.print("Relay="); Serial.print(mb.Coil(COIL_RELAY_MAIN) ? "ON" : "OFF");
    Serial.print(" | Smoke="); Serial.println(mb.Coil(COIL_SMOKE_PWR) ? "ON" : "OFF");
    Serial.println();
  }
}

// ======================= WATER FLOW =======================
#ifdef WATERFLOW
void processWaterFlow() {
  // Nếu tắt cảm biến nước: giữ nguyên tổng đã tích lũy, chỉ dừng cập nhật
  if (!enableWater) {
    flow_frequency = 0;
    return;
  }

  flowCurrentTime = millis();
  if (flowCurrentTime - flowLastTime >= 1000) {
    flowLastTime = flowCurrentTime;

    float L_hour = (flow_frequency * 60.0f) / 7.5f;
    float L_sec  = L_hour / 3600.0f;

    // Tích lũy theo mL để ổn định và lưu EEPROM
    uint32_t add_mL = (uint32_t)lroundf(L_sec * 1000.0f);
    total_mL += add_mL;

    totalLiters = total_mL / 1000.0f;
    W_m3 = totalLiters / 1000.0f;

    // Save EEPROM định kỳ để chống mất điện
    if (millis() - lastEepSaveMs >= EEPROM_SAVE_MS) {
      lastEepSaveMs = millis();
      EEPROM.put(EEPROM_ADDR_TOTAL_ML, total_mL);
#if defined(ESP32) || defined(ESP8266)
      EEPROM.commit();
#endif
    }

    flow_frequency = 0;
  }
}
#endif

// ======================= JSY =======================
#ifdef JSY
void checkFaultJSY(float V, float I) {
  setFlag(0, I > MAX_CURRENT);
  setFlag(1, V < MIN_VOLTAGE && V > 10);
  setFlag(2, V > MAX_VOLTAGE);
}

void readJSY() {
  if (!enableJSY) return;

  unsigned long now = millis();
  if (now - prevJSY < 1000) return;
  prevJSY = now;

  jsySerial.listen();

  if (jsy.update()) {
    float P = readPower();
    float V = readVoltage();
    float I = readCurrent();

    if (!isnan(P)) cacheP = P;
    if (!isnan(V)) cacheV = V;
    if (!isnan(I)) cacheI = I;

    checkFaultJSY(cacheV, cacheI);
  }

  #ifndef USE_HARDWARE_SERIAL
    RS485Serial.listen(); // Chỉ cần nếu dùng SoftwareSerial
  #endif
}
#endif

// ======================= TEMPERATURE =======================
#ifdef TEMPERATURE
void checkTemperatureFault() {
  bool notFound = (tempC == DEVICE_DISCONNECTED_C);
  setFlag(3, notFound);

  if (notFound) {
    setFlag(4, false);
    return;
  }

  bool highTemp = (tempC > MAX_TEMP);
  setFlag(4, highTemp);

  if (highTemp) {
    digitalWrite(RELAY_MAIN_PIN, LOW);
  }
}

void temperatureTaskAsync() {
  if (!enableTemp) {
    tempC = 0;
    setFlag(3, false);
    setFlag(4, false);
    return;
  }

  unsigned long now = millis();

  if (!tempPending && (now - lastTempStart >= TEMP_PERIOD_MS)) {
    lastTempStart = now;
    tempStartAt = now;
    tempPending = true;
    sensors.requestTemperatures();
  }

  if (tempPending && (now - tempStartAt >= DS18B20_CONV_MS)) {
    tempC = sensors.getTempCByIndex(0);
    tempPending = false;
    checkTemperatureFault();
  }
}
#endif

// ======================= FIRE =======================
#ifdef FIRE
void handleSmokeAutoOn() {
  if (!autoOnPending) return;
  if (millis() - offAt >= AUTO_ON_MS) {
    autoOnPending = false;
    doSmokeOnCancelAuto();
  }
}

void updateSmokeLogic() {
  if (!smokeSystemOn) {
    setFireBuzzer(false);
    fireStableOn = false;
    fireDetected = false;
    fireForceRelayOn = false;
    lowSince = highSince = 0;
    setFlag(5, false);
    return;
  }

  if (millis() - sensorOnAt < SENSOR_WARMUP_MS) {
    setFireBuzzer(false);
    fireStableOn = false;
    fireDetected = false;
    fireForceRelayOn = false;
    lowSince = highSince = 0;
    setFlag(5, false);
    return;
  }

  int fireState = digitalRead(FIRE_SENSOR_PIN);
  unsigned long now = millis();

  if (fireState == LOW) {
    if (lowSince == 0) lowSince = now;
    highSince = 0;

    if (!fireStableOn && (now - lowSince >= FIRE_CONFIRM_MS)) {
      fireStableOn = true;
      Serial.println("!!! FIRE DETECTED !!!");
    }
  } else {
    if (highSince == 0) highSince = now;
    lowSince = 0;

    if (fireStableOn && (now - highSince >= FIRE_CLEAR_MS)) {
      fireStableOn = false;
      Serial.println("FIRE CLEARED");
    }
  }

  fireDetected = fireStableOn;
  setFlag(5, fireDetected);

  // Theo yêu cầu: nếu cảm biến khói/cháy kích hoạt => tự động BẬT relay
  fireForceRelayOn = fireDetected;

  if (fireDetected && alarmEnabled) setFireBuzzer(true);
  else setFireBuzzer(false);
}
#endif

// ======================= SERIAL CMD =======================
#ifdef SERIAL_CMD
void readSerialCommand() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();

  if (cmd == "ON") {
    localRelayOverride = true;
    localRelayStateOn = true;
    digitalWrite(RELAY_MAIN_PIN, HIGH);
    Serial.println("CMD: RELAY ON");
  }
  else if (cmd == "OFF") {
    localRelayOverride = true;
    localRelayStateOn = false;
    digitalWrite(RELAY_MAIN_PIN, LOW);
    Serial.println("CMD: RELAY OFF");
  }
  else if (cmd == "AUTO") {
    localRelayOverride = false;
    Serial.println("CMD: AUTO MODE");
  }
}
#endif

// ======================= MODBUS UPDATE =======================
#ifdef RS485
void updateModbusData() {
  int32_t power_x100    = (int32_t)lroundf(cacheP * 100.0f);
  int32_t flow_m3x1000  = (int32_t)lroundf(W_m3 * 1000.0f);
  int16_t temp_cx10     = (int16_t)lroundf(tempC * 10.0f);

  writeRegI32(REG_POWER_X100_LO, power_x100);
  writeRegI32(REG_FLOW_M3X1000_LO, flow_m3x1000);

  mb.Hreg(REG_TEMP_CX10, temp_cx10);
  mb.Hreg(REG_FLAGS, (int16_t)faultFlags);
}

void processRS485() {
  mb.task();
}
#endif

// ======================= MASTER CONTROLS =======================
void handleMasterControls() {
  // Đọc lệnh từ master
  bool newRelayCmd = mb.Coil(COIL_RELAY_MAIN);
  bool newSmokeCmd = mb.Coil(COIL_SMOKE_PWR);

  // Xử lý smoke power
  static bool lastSmokeCmd = true;
  if (newSmokeCmd != lastSmokeCmd) {
    lastSmokeCmd = newSmokeCmd;

    if (newSmokeCmd) {
      doSmokeOnCancelAuto();
      Serial.println("[MB] Smoke POWER ON");
    } else {
      doSmokeOffAndScheduleAutoOn();
      Serial.println("[MB] Smoke POWER OFF");
    }
  }

  // Xử lý relay chính
  relayMasterCmd = newRelayCmd;
  
  bool highTemp = (faultFlags & (1U << 4)) != 0;
  if (highTemp) {
    digitalWrite(RELAY_MAIN_PIN, LOW);
    // Đồng bộ coil để master/web thấy relay đang bị ép OFF do quá nhiệt
    mb.Coil(COIL_RELAY_MAIN, false);
    return;
  }

  // Theo yêu cầu: nếu cảm biến khói/cháy kích hoạt => tự động BẬT relay
  // (ưu tiên hơn lệnh master và cả local override; trừ trường hợp quá nhiệt ở trên)
  if (fireForceRelayOn) {
    digitalWrite(RELAY_MAIN_PIN, HIGH);
    mb.Coil(COIL_RELAY_MAIN, true);
    return;
  }

  if (localRelayOverride) {
    digitalWrite(RELAY_MAIN_PIN, localRelayStateOn ? HIGH : LOW);
  } else {
    digitalWrite(RELAY_MAIN_PIN, relayMasterCmd ? HIGH : LOW);
    
    // *** QUAN TRỌNG: Log khi relay thay đổi ***
    static bool lastRelayState = true;
    if (relayMasterCmd != lastRelayState) {
      lastRelayState = relayMasterCmd;
      Serial.print("[MB] Relay ");
      Serial.println(relayMasterCmd ? "ON" : "OFF");
    }
  }
}