/*
  ================= MASTER ESP32 - PHIÊN BẢN HOÀN CHỈNH =================
  Tính năng:
  ✅ 3 phòng đầy đủ (room1, room2, room3)
  ✅ Hệ thống cảnh báo tích hợp Firebase
  ✅ WiFiManager - cấu hình WiFi linh hoạt
  ✅ Tích lũy năng lượng & nước
  ✅ Retry mechanism & error handling
  ✅ Cập nhật summary tổng hợp
*/

#include <Arduino.h>
#include <ModbusRTU.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <HardwareSerial.h>
#include <Firebase_ESP_Client.h>
#include <time.h>

#include <Preferences.h>
// ==================== WIFI CONFIG ====================
#define RESET_WIFI_PIN 0
#define AP_NAME "ESP32-Master-M1"
#define AP_PASS "12345678"

// ==================== FIREBASE ====================
#define API_KEY "AIzaSyCS8GxzQdVulUwfOqlFylPb0ibkzpDJjxY"
#define DATABASE_URL "https://hethongquanlynhadichvu-default-rtdb.asia-southeast1.firebasedatabase.app"
#define DEVICE_EMAIL "admin@example.com"
#define DEVICE_PASS "12345678"

static const char* MASTER_ID = "M1";

// ==================== RS485 UART ====================
static const int RS485_RX = 21;
static const int RS485_TX = 22;
HardwareSerial RS485Serial(2);
ModbusRTU mb;

// ==================== MODBUS MAP ====================
static const uint16_t REG_POWER_X100_LO = 0;
static const uint16_t REG_POWER_X100_HI = 1;
static const uint16_t REG_FLOW_M3X1000_LO = 2;
static const uint16_t REG_FLOW_M3X1000_HI = 3;
static const uint16_t REG_TEMP_CX10 = 4;
static const uint16_t REG_FLAGS = 5;

static const uint16_t COIL_RELAY_MAIN = 0;
static const uint16_t COIL_SMOKE_PWR = 1;

// ==================== FLAG BITS ====================
#define FLAG_OVER_CURRENT (1U << 0)
#define FLAG_UNDER_VOLTAGE (1U << 1)
#define FLAG_OVER_VOLTAGE (1U << 2)
#define FLAG_TEMP_SENSOR_NOT_FOUND (1U << 3)
#define FLAG_HIGH_TEMPERATURE (1U << 4)
#define FLAG_FIRE_DETECTED (1U << 5)

// ==================== ROOM MAP ====================
struct RoomMap {
  uint8_t sid;
  const char* roomKey;
  bool powerRelayState;
  bool bellRelayState;

  float totalPowerWh;
  float totalWaterLiters;
  unsigned long lastAccumTime;

  // Trạng thái cảnh báo
  bool hasActiveAlarm;
  String currentAlarmType;
  String currentAlarmMessage;
};

RoomMap rooms[] = {
  { 101, "room1", false, false, 0, 0, 0, false, "", "" },
  { 102, "room2", false, false, 0, 0, 0, false, "", "" },
  { 103, "room3", false, false, 0, 0, 0, false, "", "" },
};

const uint8_t SLAVE_COUNT = sizeof(rooms) / sizeof(rooms[0]);


// ==================== PERSISTENCE (NVS) ====================
Preferences prefs;
float lastFlowLitersRead[SLAVE_COUNT] = { 0 };  // for delta water accumulation
unsigned long lastSaveMs = 0;
const unsigned long SAVE_EVERY_MS = 15000;  // save totals every 15s (tune as needed)

static inline void loadTotalsFromNVS() {
  prefs.begin("nhadichvu", true);
  for (int i = 0; i < (int)SLAVE_COUNT; i++) {
    String kWh = "pwh_" + String(i);
    String kWL = "wL_" + String(i);
    String kLF = "lf_" + String(i);

    rooms[i].totalPowerWh = prefs.getFloat(kWh.c_str(), 0.0f);
    rooms[i].totalWaterLiters = prefs.getFloat(kWL.c_str(), 0.0f);
    lastFlowLitersRead[i] = prefs.getFloat(kLF.c_str(), 0.0f);

    // restart accumulation timing safely after reboot
    rooms[i].lastAccumTime = 0;
  }
  prefs.end();
}

static inline void saveTotalsToNVS() {
  prefs.begin("nhadichvu", false);
  for (int i = 0; i < (int)SLAVE_COUNT; i++) {
    String kWh = "pwh_" + String(i);
    String kWL = "wL_" + String(i);
    String kLF = "lf_" + String(i);

    prefs.putFloat(kWh.c_str(), rooms[i].totalPowerWh);
    prefs.putFloat(kWL.c_str(), rooms[i].totalWaterLiters);
    prefs.putFloat(kLF.c_str(), lastFlowLitersRead[i]);
  }
  prefs.end();
}
// ==================== DATA ====================
uint16_t hreg[6];

// ==================== STATE ====================
uint8_t slaveIndex = 0;
bool reqPending = false;
unsigned long lastPoll = 0;
const unsigned long POLL_INTERVAL_MS = 5000;

// ==================== WRITE STATE + RETRY ====================
bool writeInProgress = false;
uint16_t writeAddr = 0;
bool writeVal = false;
uint8_t writeSlaveId = 0;
uint8_t writeRetryCount = 0;
const uint8_t MAX_WRITE_RETRY = 3;

// ==================== ERROR COUNTER ====================
uint8_t failCount[sizeof(rooms) / sizeof(rooms[0])] = { 0 };
static const uint8_t MAX_FAIL = 3;

// ==================== FIREBASE OBJECTS ====================
FirebaseData fbdo;
FirebaseData stream;
FirebaseAuth auth;
FirebaseConfig config;
bool firebaseReady = false;

struct PendingWrite {
  bool has = false;
  uint8_t sid = 0;
  uint16_t coil = 0;
  bool val = false;
};
PendingWrite pending;

long long lastPowerCmdAt[sizeof(rooms) / sizeof(rooms[0])] = { 0 };
long long lastBellCmdAt[sizeof(rooms) / sizeof(rooms[0])] = { 0 };

// ==================== AUTO ACTION: SMOKE RESET + DEFAULT RELAY ====================
// Khi phát hiện khói/cháy: (1) bật relay nguồn, (2) tắt nguồn cấp cảm biến khói 20s rồi tự bật lại
// Và khi khởi động: mặc định bật relay nguồn (ON) cho tất cả phòng (yêu cầu dự án)
unsigned long smokePowerReenableAt[sizeof(rooms) / sizeof(rooms[0])] = { 0 };
bool smokePowerResetArmed[sizeof(rooms) / sizeof(rooms[0])] = { 0 };

// Init sequence: bật relay nguồn ON sau khi hệ thống chạy
uint8_t initRelayIndex = 0;
bool initRelayRunning = true;

// ==================== SUMMARY ====================
unsigned long lastSummaryUpdate = 0;
const unsigned long SUMMARY_UPDATE_INTERVAL = 10000;  // 10 giây

static inline void setPending(uint8_t sid, uint16_t coil, bool val) {
  pending.has = true;
  pending.sid = sid;
  pending.coil = coil;
  pending.val = val;
}

// ==================== HELPERS ====================
static inline int32_t joinI32(uint16_t lo, uint16_t hi) {
  return (int32_t)(((uint32_t)hi << 16) | (uint32_t)lo);
}

int findRoomIndexBySid(uint8_t sid) {
  for (int i = 0; i < (int)SLAVE_COUNT; i++) {
    if (rooms[i].sid == sid) return i;
  }
  return -1;
}

int findRoomIndexByKey(const String& key) {
  for (int i = 0; i < (int)SLAVE_COUNT; i++) {
    if (key == rooms[i].roomKey) return i;
  }
  return -1;
}

// ==================== FLAGS DECODE ====================
void printFlagsAsText(uint16_t flags) {
  struct FlagItem {
    uint16_t mask;
    const char* name;
  };
  const FlagItem items[] = {
    { FLAG_OVER_CURRENT, "OVER_CURRENT" },
    { FLAG_UNDER_VOLTAGE, "UNDER_VOLTAGE" },
    { FLAG_OVER_VOLTAGE, "OVER_VOLTAGE" },
    { FLAG_TEMP_SENSOR_NOT_FOUND, "TEMP_SENSOR_NOT_FOUND" },
    { FLAG_HIGH_TEMPERATURE, "HIGH_TEMPERATURE" },
    { FLAG_FIRE_DETECTED, "FIRE_DETECTED" },
  };

  Serial.print("FLAGS=0x");
  Serial.print(flags, HEX);
  Serial.print(" => ");

  bool any = false;
  for (size_t i = 0; i < sizeof(items) / sizeof(items[0]); i++) {
    if (flags & items[i].mask) {
      if (any) Serial.print(", ");
      Serial.print(items[i].name);
      any = true;
    }
  }
  if (!any) Serial.print("OK");
  Serial.println();
}

// ==================== ALERT PROCESSING ====================
void processAlerts(int idx, uint16_t flags) {
  if (!firebaseReady) return;

  bool hasAlarm = false;
  String alarmType = "";
  String alarmMessage = "";
  int bellMuted = 0;
  int powerCut = 0;

  // Kiểm tra cháy/khói - ưu tiên cao nhất
  if (flags & FLAG_FIRE_DETECTED) {
    hasAlarm = true;
    alarmType = "smoke";
    alarmMessage = "Smoke detected";
  }
  // Nhiệt độ cao
  else if (flags & FLAG_HIGH_TEMPERATURE) {
    hasAlarm = true;
    alarmType = "temperature";
    alarmMessage = "High temperature warning";
  }
  // Quá dòng
  else if (flags & FLAG_OVER_CURRENT) {
    hasAlarm = true;
    alarmType = "overcurrent";
    alarmMessage = "Over current detected";
    powerCut = 1;  // Đề xuất cắt điện
  }
  // Quá áp
  else if (flags & FLAG_OVER_VOLTAGE) {
    hasAlarm = true;
    alarmType = "overvoltage";
    alarmMessage = "Over voltage detected";
    powerCut = 1;
  }
  // Dưới áp
  else if (flags & FLAG_UNDER_VOLTAGE) {
    hasAlarm = true;
    alarmType = "undervoltage";
    alarmMessage = "Under voltage warning";
  }


  // ===== AUTO ACTION khi có khói/cháy =====
  if (flags & FLAG_FIRE_DETECTED) {
    // 1) Bật relay nguồn ngay lập tức
    setPending(rooms[idx].sid, COIL_RELAY_MAIN, true);

    // 2) Reset nguồn cảm biến khói: tắt 20s rồi bật lại
    if (!smokePowerResetArmed[idx]) {
      setPending(rooms[idx].sid, COIL_SMOKE_PWR, false);
      smokePowerReenableAt[idx] = millis() + 20000UL;
      smokePowerResetArmed[idx] = true;
      Serial.printf("🟧 [SMOKE_PWR] %s: OFF 20s then ON\n", rooms[idx].roomKey);
    }
  }
  // Cập nhật trạng thái local
  bool stateChanged = (rooms[idx].hasActiveAlarm != hasAlarm) || (rooms[idx].currentAlarmType != alarmType);

  rooms[idx].hasActiveAlarm = hasAlarm;
  rooms[idx].currentAlarmType = alarmType;
  rooms[idx].currentAlarmMessage = alarmMessage;

  // Push lên Firebase
  String alertPath = String("masters/") + MASTER_ID + "/slaves/" + rooms[idx].roomKey + "/alerts/current";

  FirebaseJson alertJson;
  alertJson.set("smokeAlarm", hasAlarm ? 1 : 0);
  alertJson.set("message", alarmMessage);
  alertJson.set("powerCut", powerCut);
  alertJson.set("bellMuted", bellMuted);
  alertJson.set("updatedAt", (int)time(nullptr));

  if (Firebase.RTDB.updateNode(&fbdo, alertPath.c_str(), &alertJson)) {
    if (stateChanged) {
      if (hasAlarm) {
        Serial.printf("🚨 [ALERT] %s: %s\n", rooms[idx].roomKey, alarmMessage.c_str());
      } else {
        Serial.printf("✅ [ALERT] %s: Cleared\n", rooms[idx].roomKey);
      }
    }
  }

  // Cập nhật master-level alert
  updateMasterAlert();
}

void updateMasterAlert() {
  if (!firebaseReady) return;

  bool hasAnyAlarm = false;
  String lastAlarmRoom = "";
  String lastAlarmType = "";

  for (int i = 0; i < SLAVE_COUNT; i++) {
    if (rooms[i].hasActiveAlarm) {
      hasAnyAlarm = true;
      lastAlarmRoom = rooms[i].roomKey;
      lastAlarmType = rooms[i].currentAlarmType;
    }
  }

  String masterAlertPath = String("masters/") + MASTER_ID + "/alerts";
  FirebaseJson json;
  json.set("hasAnyAlarm", hasAnyAlarm ? 1 : 0);
  json.set("lastAlarmRoom", lastAlarmRoom);
  json.set("lastAlarmType", lastAlarmType);
  json.set("updatedAt", (int)time(nullptr));

  Firebase.RTDB.updateNode(&fbdo, masterAlertPath.c_str(), &json);
}

// ==================== ACCUMULATE POWER & WATER ====================
void accumulateEnergyWater(int idx, float P_watt, float flow_m3) {
  unsigned long now = millis();

  // --- Energy accumulation (Wh) ---
  if (rooms[idx].lastAccumTime == 0) {
    rooms[idx].lastAccumTime = now;
  } else {
    unsigned long elapsed = now - rooms[idx].lastAccumTime;
    if (elapsed >= 100) {
      float hours = elapsed / 3600000.0f;
      rooms[idx].totalPowerWh += P_watt * hours;
      rooms[idx].lastAccumTime = now;
    }
  }

  // --- Water accumulation (Liters) with delta to survive slave reset ---
  float flowLitersNow = flow_m3 * 1000.0f;  // slave-reported total liters
  float delta = flowLitersNow - lastFlowLitersRead[idx];
  if (delta < 0) delta = flowLitersNow;  // slave reset or rollover
  rooms[idx].totalWaterLiters += delta;
  lastFlowLitersRead[idx] = flowLitersNow;
}


// ==================== UPDATE SUMMARY ====================
void updateSummary() {
  if (!firebaseReady) return;

  float totalPowerWh = 0;
  float totalWaterLiters = 0;
  float totalPowerW = 0;

  for (int i = 0; i < SLAVE_COUNT; i++) {
    totalPowerWh += rooms[i].totalPowerWh;
    totalWaterLiters += rooms[i].totalWaterLiters;
  }

  // Update master summary
  String masterSummaryPath = String("masters/") + MASTER_ID + "/summary";
  FirebaseJson json;
  json.set("powerWh", (int)totalPowerWh);
  json.set("waterLiters", (int)totalWaterLiters);
  json.set("updatedAt", (int)time(nullptr));

  if (Firebase.RTDB.updateNode(&fbdo, masterSummaryPath.c_str(), &json)) {
    Serial.printf("[SUMMARY] Total: %.0f Wh, %.0f L\n", totalPowerWh, totalWaterLiters);
  }

  // Update total/realtime
  String totalPath = "total/realtime";
  FirebaseJson totalJson;
  totalJson.set("totalPowerWh", (int)totalPowerWh);
  totalJson.set("totalWaterLiters", (int)totalWaterLiters);
  totalJson.set("totalPowerW", totalPowerW);
  totalJson.set("totalWater", 0);
  totalJson.set("updatedAt", (int)time(nullptr));

  Firebase.RTDB.updateNode(&fbdo, totalPath.c_str(), &totalJson);
}

// ==================== FIREBASE: PUSH REALTIME ====================
void pushRealtimeToFirebase(uint8_t sid, float P_watt, float flow_m3, float tempC, uint16_t flags) {
  if (!firebaseReady) return;

  int idx = findRoomIndexBySid(sid);
  if (idx < 0) return;

  accumulateEnergyWater(idx, P_watt, flow_m3);
  processAlerts(idx, flags);

  float waterLiters = flow_m3 * 1000.0f;
  int smokeState = (flags & FLAG_FIRE_DETECTED) ? 1 : 0;

  String base = String("masters/") + MASTER_ID + "/slaves/" + rooms[idx].roomKey + "/realtime";

  FirebaseJson json;
  json.set("powerW", P_watt);
  json.set("powerWh", (int)rooms[idx].totalPowerWh);
  json.set("water", 0);
  json.set("waterLiters", waterLiters);
  json.set("tempC", tempC);
  json.set("smokeState", smokeState);
  json.set("powerRelayState", rooms[idx].powerRelayState ? 1 : 0);
  json.set("bellRelayState", rooms[idx].bellRelayState ? 1 : 0);
  json.set("updatedAt", (int)time(nullptr));

  if (!Firebase.RTDB.updateNode(&fbdo, base.c_str(), &json)) {
    Serial.print("[FB] updateNode fail: ");
    Serial.println(fbdo.errorReason());
  } else {
    Serial.printf("[FB] ✓ %s updated\n", rooms[idx].roomKey);
  }
}

// ==================== FIREBASE STREAM ====================
void streamCallback(FirebaseStream data) {
  Serial.print("[FB STREAM] path=");
  Serial.print(data.dataPath());
  Serial.print(" | type=");
  Serial.println(data.dataType());

  String path = data.dataPath();
  if (!path.startsWith("/")) path = "/" + path;

  if (path == "/" && data.dataTypeEnum() == fb_esp_rtdb_data_type_json) {
    const String js = data.jsonString();
    Serial.print("[FB JSON] ");
    Serial.println(js.substring(0, 200));

    auto extractNumber = [](const String& src, const String& key, long long& out) -> bool {
      const String pat = String("\"") + key + "\":";
      int p = src.indexOf(pat);
      if (p < 0) return false;
      p += pat.length();
      while (p < (int)src.length() && (src[p] == ' ' || src[p] == '\n' || src[p] == '\r' || src[p] == '\t')) p++;
      bool quoted = (p < (int)src.length() && src[p] == '"');
      if (quoted) p++;
      bool neg = false;
      if (p < (int)src.length() && src[p] == '-') {
        neg = true;
        p++;
      }
      long long val = 0;
      bool any = false;
      while (p < (int)src.length()) {
        char c = src[p];
        if (c >= '0' && c <= '9') {
          val = val * 10 + (c - '0');
          any = true;
          p++;
        } else break;
      }
      if (!any) return false;
      out = neg ? -val : val;
      return true;
    };

    for (int i = 0; i < (int)SLAVE_COUNT; i++) {
      const String rk = rooms[i].roomKey;

      long long pUpdated = 0, bUpdated = 0;
      long long pTargetLL = -1, bTargetLL = -1;

      const String kPUpd = rk + "/control/powerRelay/updatedAt";
      const String kPTgt = rk + "/control/powerRelay/targetState";
      const String kBUpd = rk + "/control/bellRelay/updatedAt";
      const String kBTgt = rk + "/control/bellRelay/targetState";

      bool hasPUpd = extractNumber(js, kPUpd, pUpdated);
      bool hasPTgt = extractNumber(js, kPTgt, pTargetLL);
      bool hasBUpd = extractNumber(js, kBUpd, bUpdated);
      bool hasBTgt = extractNumber(js, kBTgt, bTargetLL);

      if (hasPUpd && !hasPTgt) {
        const String fullPath = String("masters/") + MASTER_ID + "/slaves/" + rk + "/control/powerRelay/targetState";
        if (Firebase.RTDB.getInt(&fbdo, fullPath.c_str())) {
          pTargetLL = (long long)fbdo.intData();
          hasPTgt = true;
        }
      }
      if (hasBUpd && !hasBTgt) {
        const String fullPath = String("masters/") + MASTER_ID + "/slaves/" + rk + "/control/bellRelay/targetState";
        if (Firebase.RTDB.getInt(&fbdo, fullPath.c_str())) {
          bTargetLL = (long long)fbdo.intData();
          hasBTgt = true;
        }
      }

      if (hasPUpd && hasPTgt && pUpdated > 0 && pUpdated != lastPowerCmdAt[i]) {
        lastPowerCmdAt[i] = pUpdated;
        const int pTarget = (int)pTargetLL;
        setPending(rooms[i].sid, COIL_RELAY_MAIN, pTarget != 0);
        Serial.printf("[FB→MB] %s sid=%d Power: %s\n", rk.c_str(), rooms[i].sid, pTarget ? "ON" : "OFF");
        return;
      }

      if (hasBUpd && hasBTgt && bUpdated > 0 && bUpdated != lastBellCmdAt[i]) {
        lastBellCmdAt[i] = bUpdated;
        const int bTarget = (int)bTargetLL;
        setPending(rooms[i].sid, COIL_SMOKE_PWR, bTarget != 0);
        Serial.printf("[FB→MB] %s sid=%d Bell: %s\n", rk.c_str(), rooms[i].sid, bTarget ? "ON" : "OFF");
        return;
      }
    }
    return;
  }

  int p2 = path.indexOf('/', 1);
  if (p2 < 0) return;
  String roomKey = path.substring(1, p2);
  int idx = findRoomIndexByKey(roomKey);
  if (idx < 0) return;

  const bool isPower = path.indexOf("/control/powerRelay") >= 0;
  const bool isBell = path.indexOf("/control/bellRelay") >= 0;
  if (!isPower && !isBell) return;

  if (path.endsWith("/targetState")) {
    int target = 0;
    if (data.dataTypeEnum() == fb_esp_rtdb_data_type_boolean) target = data.boolData() ? 1 : 0;
    else if (data.dataTypeEnum() == fb_esp_rtdb_data_type_integer) target = data.intData();
    else if (data.dataTypeEnum() == fb_esp_rtdb_data_type_float) target = (int)data.floatData();
    else if (data.dataTypeEnum() == fb_esp_rtdb_data_type_string) target = data.stringData().toInt();
    else return;

    const uint16_t coil = isPower ? COIL_RELAY_MAIN : COIL_SMOKE_PWR;
    setPending(rooms[idx].sid, coil, target != 0);
    Serial.printf("[FB→MB] %s CMD: %s\n", roomKey.c_str(), target ? "ON" : "OFF");
    return;
  }

  if (data.dataTypeEnum() == fb_esp_rtdb_data_type_json) {
    FirebaseJson* json = data.to<FirebaseJson*>();
    FirebaseJsonData jd;
// --- manualLock: chỉ chặn lệnh thường, KHÔNG chặn lệnh khẩn cấp ---
    int manualLock = 0;
    String source = "";

    json->get(jd, "manualLock");
    if (jd.success) manualLock = jd.to<int>();

    json->get(jd, "source");
    if (jd.success) source = jd.to<String>();

    // Nếu đang khóa thủ công mà KHÔNG phải lệnh khẩn cấp => bỏ qua
    if (manualLock == 1 && source != "web_emergency") {
      Serial.println("[FB] manualLock=1 => ignore (not emergency)");
      return;
    }
    long long updatedAt = 0;
    json->get(jd, "updatedAt");
    if (jd.success) updatedAt = jd.to<long long>();

    json->get(jd, "targetState");
    if (!jd.success) return;
    const int target = jd.to<int>();

    if (isPower) {
      if (updatedAt > 0 && updatedAt == lastPowerCmdAt[idx]) return;
      if (updatedAt > 0) lastPowerCmdAt[idx] = updatedAt;
      setPending(rooms[idx].sid, COIL_RELAY_MAIN, target != 0);
      Serial.printf("[FB→MB] %s Power: %s\n", roomKey.c_str(), target ? "ON" : "OFF");
    } else {
      if (updatedAt > 0 && updatedAt == lastBellCmdAt[idx]) return;
      if (updatedAt > 0) lastBellCmdAt[idx] = updatedAt;
      setPending(rooms[idx].sid, COIL_SMOKE_PWR, target != 0);
      Serial.printf("[FB→MB] %s Bell: %s\n", roomKey.c_str(), target ? "ON" : "OFF");
    }
  }
}

void streamTimeoutCallback(bool timeout) {
  if (timeout) Serial.println("[FB] Stream timeout, resuming...");
}

// ==================== MODBUS READ CALLBACK ====================
bool cbRead(Modbus::ResultCode event, uint16_t transactionId, void* data) {
  (void)transactionId;
  (void)data;

  reqPending = false;
  uint8_t sid = rooms[slaveIndex].sid;

  if (event != Modbus::EX_SUCCESS) {
    failCount[slaveIndex]++;
    Serial.printf("⚠️  Slave %d READ FAIL (%d/%d)\n", sid, failCount[slaveIndex], MAX_FAIL);

    if (failCount[slaveIndex] >= MAX_FAIL) {
      Serial.printf("❌ Slave %d OFFLINE\n", sid);
      failCount[slaveIndex] = 0;
    }
  } else {
    failCount[slaveIndex] = 0;

    int32_t p_x100 = joinI32(hreg[REG_POWER_X100_LO], hreg[REG_POWER_X100_HI]);
    int32_t f_x1000 = joinI32(hreg[REG_FLOW_M3X1000_LO], hreg[REG_FLOW_M3X1000_HI]);
    int16_t t_x10 = (int16_t)hreg[REG_TEMP_CX10];
    uint16_t flags = hreg[REG_FLAGS];

    float P = p_x100 / 100.0f;
    float Flow = f_x1000 / 1000.0f;
    float Temp = t_x10 / 10.0f;

    Serial.println("========== DATA RECEIVED ==========");
    Serial.printf("Slave %d (%s)\n", sid, rooms[slaveIndex].roomKey);
    Serial.printf("P=%.2fW | Flow=%.3fm³ | T=%.1f°C\n", P, Flow, Temp);
    printFlagsAsText(flags);

    pushRealtimeToFirebase(sid, P, Flow, Temp, flags);
    Serial.println();
  }

  slaveIndex++;
  if (slaveIndex >= SLAVE_COUNT) slaveIndex = 0;

  return true;
}

// ==================== MODBUS WRITE CALLBACK ====================
bool cbWrite(Modbus::ResultCode event, uint16_t transactionId, void* data) {
  (void)transactionId;
  (void)data;

  reqPending = false;

  Serial.printf("[WRITE] Slave %d | COIL %d = %s | ",
                writeSlaveId, writeAddr, writeVal ? "ON" : "OFF");

  if (event == Modbus::EX_SUCCESS) {
    Serial.println("✓ OK");
    writeInProgress = false;
    writeRetryCount = 0;

    int idx = findRoomIndexBySid(writeSlaveId);
    if (idx >= 0) {
      if (writeAddr == COIL_RELAY_MAIN) rooms[idx].powerRelayState = writeVal;
      if (writeAddr == COIL_SMOKE_PWR) rooms[idx].bellRelayState = writeVal;

      String base = String("masters/") + MASTER_ID + "/slaves/" + rooms[idx].roomKey + "/realtime";
      FirebaseJson js;
      js.set("powerRelayState", rooms[idx].powerRelayState ? 1 : 0);
      js.set("bellRelayState", rooms[idx].bellRelayState ? 1 : 0);
      js.set("updatedAt", (int)time(nullptr));
      Firebase.RTDB.updateNode(&fbdo, base.c_str(), &js);
    }
  } else {
    Serial.printf("❌ ERR %d\n", (int)event);

    if (writeRetryCount < MAX_WRITE_RETRY) {
      writeRetryCount++;
      Serial.printf("🔄 Retry %d/%d\n", writeRetryCount, MAX_WRITE_RETRY);
    } else {
      Serial.println("❌ Max retry reached");
      writeInProgress = false;
      writeRetryCount = 0;
    }
  }

  return true;
}

// ==================== WRITE COIL ====================
void startWriteCoilTo(uint8_t sid, uint16_t addr, bool val) {
  if (reqPending) return;

  writeSlaveId = sid;
  writeAddr = addr;
  writeVal = val;
  reqPending = true;
  writeInProgress = true;

  bool started = mb.writeCoil(sid, addr, val, cbWrite);
  if (!started) {
    reqPending = false;
    writeInProgress = false;
    Serial.println("[WRITE] Failed to start");
  } else {
    Serial.printf("[WRITE] → Slave %d COIL %d = %s\n", sid, addr, val ? "ON" : "OFF");
  }
}

// ==================== SERIAL CONTROL ====================
void handleSerialControl() {
  if (!Serial.available()) return;

  String line = Serial.readStringUntil('\n');
  line.trim();
  line.toUpperCase();

  char dev = 0, valChar = 0;
  int sid = 0;

  if (sscanf(line.c_str(), " %c%c %d", &dev, &valChar, &sid) == 3) {
    bool val = (valChar == '1');

    if (dev == 'R' && (valChar == '0' || valChar == '1')) {
      startWriteCoilTo((uint8_t)sid, COIL_RELAY_MAIN, val);
      return;
    }

    if (dev == 'S' && (valChar == '0' || valChar == '1')) {
      startWriteCoilTo((uint8_t)sid, COIL_SMOKE_PWR, val);
      return;
    }
  }

  Serial.println("Cmd: R1/R0 <id> (relay), S1/S0 <id> (bell)");
}

// ==================== WIFI + FIREBASE ====================
void connectWiFi() {
  WiFiManager wm;

  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");

  bool ok = wm.autoConnect(AP_NAME, AP_PASS);

  if (!ok) {
    Serial.println("❌ WiFi connection failed, restarting...");
    delay(3000);
    ESP.restart();
  }

  Serial.println("✅ WiFi Connected!");
  Serial.print("📍 IP Address: ");
  Serial.println(WiFi.localIP());
  Serial.print("📶 RSSI: ");
  Serial.print(WiFi.RSSI());
  Serial.println(" dBm");
  Serial.println();
}

void initTimeNTP() {
  Serial.print("⏰ Syncing time");
  configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");

  int attempts = 0;
  while (time(nullptr) < 1000000000 && attempts < 10) {
    delay(300);
    Serial.print(".");
    attempts++;
  }
  Serial.println();

  time_t now = time(nullptr);
  Serial.print("✓ Time: ");
  Serial.println(ctime(&now));
}

void initFirebase() {
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.println("🔥 FIREBASE SETUP");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");

  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;
  auth.user.email = DEVICE_EMAIL;
  auth.user.password = DEVICE_PASS;

  Firebase.reconnectWiFi(true);
  Firebase.begin(&config, &auth);

  Serial.print("🔐 Authenticating");
  unsigned long t0 = millis();
  while (auth.token.uid == "" && millis() - t0 < 15000) {
    delay(250);
    Serial.print('.');
  }
  Serial.println();

  firebaseReady = (auth.token.uid != "");

  if (!firebaseReady) {
    Serial.println("❌ Firebase authentication failed!");
    Serial.println("⚠️  System will continue without cloud sync");
    return;
  }

  Serial.print("✅ Authenticated as: ");
  Serial.println(DEVICE_EMAIL);
  Serial.print("🆔 UID: ");
  String uidStr = String(auth.token.uid.c_str());
  Serial.println(uidStr.substring(0, 16) + "...");
  String streamPath = String("masters/") + MASTER_ID + "/slaves";
  if (!Firebase.RTDB.beginStream(&stream, streamPath.c_str())) {
    Serial.print("❌ Stream setup failed: ");
    Serial.println(stream.errorReason());
  } else {
    Firebase.RTDB.setStreamCallback(&stream, streamCallback, streamTimeoutCallback);
    Serial.print("✅ Stream listening: ");
    Serial.println(streamPath);
  }

  pushDefaultControlStatesToFirebase();

  Serial.println();
}


// ==================== DEFAULT CONTROL STATES (BOOT) ====================
// Đồng bộ trạng thái mặc định lên RTDB để web nhìn thấy "mục tiêu" ngay từ đầu.
// Lưu ý: trạng thái thực tế của relay sẽ được cập nhật lại khi Modbus WRITE thành công.
void pushDefaultControlStatesToFirebase() {
  if (!firebaseReady) return;

  const unsigned long now = (unsigned long)time(nullptr);
  FirebaseJson upd;
  for (int i = 0; i < (int)SLAVE_COUNT; i++) {
    const String base = String("masters/") + MASTER_ID + "/slaves/" + rooms[i].roomKey + "/control";

    // Relay nguồn: mặc định ON
    upd.set(base + "/powerRelay/targetState", 1);
    upd.set(base + "/powerRelay/source", "master_boot");
    upd.set(base + "/powerRelay/updatedAt", (int)now);

    // Nguồn cảm biến khói: mặc định ON (S1)
    upd.set(base + "/bellRelay/targetState", 1);
    upd.set(base + "/bellRelay/source", "master_boot");
    upd.set(base + "/bellRelay/updatedAt", (int)now);
  }

  if (!Firebase.RTDB.updateNode(&fbdo, "/", &upd)) {
    Serial.print("[FB] pushDefaultControlStates fail: ");
    Serial.println(fbdo.errorReason());
  } else {
    Serial.println("[FB] Default control states pushed (POWER=ON, SMOKE_PWR=ON).");
  }
}


// ==================== WIFI RESET HANDLER ====================
void checkWiFiReset() {
  static unsigned long pressStart = 0;
  static bool pressing = false;

  if (digitalRead(RESET_WIFI_PIN) == LOW) {
    if (!pressing) {
      pressing = true;
      pressStart = millis();
    }

    if (millis() - pressStart >= 10000) {
      Serial.println();
      Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
      Serial.println("🔄 RESETTING WIFI SETTINGS");
      Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");

      WiFiManager wm;
      wm.resetSettings();

      Serial.println("✓ WiFi credentials cleared");
      Serial.println("🔃 Restarting in 2 seconds...");
      delay(2000);
      ESP.restart();
    }
  } else {
    pressing = false;
  }
}

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("╔════════════════════════════════════════════╗");
  Serial.println("║   MASTER ESP32 - HOTEL MANAGEMENT SYSTEM   ║");
  Serial.println("║            Full Version v2.0               ║");
  Serial.println("╚════════════════════════════════════════════╝");
  Serial.println();

  pinMode(RESET_WIFI_PIN, INPUT_PULLUP);

  Serial.println("⚙️  Initializing RS485...");
  RS485Serial.begin(9600, SERIAL_8N1, RS485_RX, RS485_TX);
  mb.begin(&RS485Serial);
  mb.master();
  Serial.println("✓ RS485 ready (9600 baud, pins 21/22)");
  Serial.println();

  // Restore accumulated totals after reboot/power loss
  loadTotalsFromNVS();
  Serial.println("✓ Restored totals from NVS");
  Serial.println();

  connectWiFi();

  if (WiFi.status() == WL_CONNECTED) {
    initTimeNTP();
    initFirebase();
  }

  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.println("📋 SYSTEM INFO");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.printf("Master ID: %s\n", MASTER_ID);
  Serial.printf("Slave Count: %d rooms\n", SLAVE_COUNT);
  Serial.printf("Poll Interval: %d seconds\n", POLL_INTERVAL_MS / 1000);
  Serial.println("Reset WiFi: Hold BOOT button for 5s");
  Serial.println();

  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.println("🏠 ROOM CONFIGURATION");
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  for (int i = 0; i < SLAVE_COUNT; i++) {
    Serial.printf("  Room %d: SID=%d, Key=%s\n",
                  i + 1, rooms[i].sid, rooms[i].roomKey);
  }
  Serial.println("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
  Serial.println();

  Serial.println("🚀 System Started!");
  Serial.println("📊 Monitoring...");
  Serial.println();
}

// ==================== LOOP ====================
void loop() {
  mb.task();
  handleSerialControl();
  checkWiFiReset();

  if (firebaseReady) {
    if (!Firebase.RTDB.readStream(&stream)) {
      Serial.print("[FB] Stream error: ");
      Serial.println(stream.errorReason());
    }
  }


  // ===== AUTO: re-enable smoke power after 20s =====
  if (!pending.has && !writeInProgress && !reqPending) {
    for (int i = 0; i < (int)SLAVE_COUNT; i++) {
      if (smokePowerResetArmed[i] && smokePowerReenableAt[i] > 0 && millis() >= smokePowerReenableAt[i]) {
        smokePowerResetArmed[i] = false;
        smokePowerReenableAt[i] = 0;
        setPending(rooms[i].sid, COIL_SMOKE_PWR, true);
        Serial.printf("🟩 [SMOKE_PWR] %s: ON (after 20s)\n", rooms[i].roomKey);
        break;
      }
    }
  }

  // ===== BOOT: default power relay ON for all rooms =====
  if (initRelayRunning && !pending.has && !writeInProgress && !reqPending) {
    if (initRelayIndex < SLAVE_COUNT) {
      setPending(rooms[initRelayIndex].sid, COIL_RELAY_MAIN, true);
      Serial.printf("🔧 [BOOT] Set POWER ON for %s (sid=%d)\n", rooms[initRelayIndex].roomKey, rooms[initRelayIndex].sid);
      initRelayIndex++;
    }
    if (initRelayIndex >= SLAVE_COUNT) {
      initRelayRunning = false;
      Serial.println("🔧 [BOOT] Default POWER ON sequence done.");
    }
  }

  // Priority 1: Write commands
  if (pending.has && !writeInProgress && !reqPending) {
    pending.has = false;
    startWriteCoilTo(pending.sid, pending.coil, pending.val);
    return;
  }

  // Priority 2: Retry failed writes
  if (writeInProgress && !reqPending && writeRetryCount > 0) {
    startWriteCoilTo(writeSlaveId, writeAddr, writeVal);
    return;
  }

  if (writeInProgress) return;

  // Priority 3: Update summary periodically
  if (millis() - lastSummaryUpdate >= SUMMARY_UPDATE_INTERVAL) {
    lastSummaryUpdate = millis();
    updateSummary();
  }

  // Priority 3.5: Save totals periodically (power-loss protection)
  if (millis() - lastSaveMs >= SAVE_EVERY_MS) {
    lastSaveMs = millis();
    saveTotalsToNVS();
  }

  // Priority 4: Poll slaves
  if (millis() - lastPoll >= POLL_INTERVAL_MS) {
    lastPoll = millis();

    if (!reqPending) {
      reqPending = true;
      uint8_t sid = rooms[slaveIndex].sid;

      bool started = mb.readHreg(sid, 0, hreg, 6, cbRead);

      if (!started) {
        reqPending = false;
        failCount[slaveIndex]++;
        Serial.printf("⚠️  Slave %d request not started\n", sid);

        slaveIndex++;
        if (slaveIndex >= SLAVE_COUNT) slaveIndex = 0;
      }
    }
  }
}
