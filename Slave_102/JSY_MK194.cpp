#include "JSY_MK194.h"

JSY_MK194::JSY_MK194(SoftwareSerial &serial) {
  jsySerial = &serial;
  voltage = current = power = powerFactor = 0;
}

/* ===== UTILITY ===== */
uint16_t JSY_MK194::combineBytes(uint8_t highByte, uint8_t lowByte) {
  return ((uint16_t)highByte << 8) | lowByte;
}

/* ===== MODBUS ===== */
void JSY_MK194::sendReadCommand() {
  byte command[] = {0x01,0x03,0x00,0x48,0x00,0x0F,0x85,0xD8};
  for (byte i = 0; i < sizeof(command); i++) {
    jsySerial->write(command[i]);
  }
}

bool JSY_MK194::receiveResponseFrame() {
  int index = 0;
  unsigned long startTime = millis();

  while (index < 35 && millis() - startTime < 1000) {
    if (jsySerial->available()) {
      receivedData[index++] = jsySerial->read();
    }
  }

  return (index == 35 &&
          receivedData[0] == 0x01 &&
          receivedData[1] == 0x03);
}

/* ===== PARSE ===== */
void JSY_MK194::parseVoltage() {
  voltage = combineBytes(receivedData[3], receivedData[4]) / 100.0;
}

void JSY_MK194::parseCurrent() {
  uint16_t currentSmallRaw = combineBytes(receivedData[21], receivedData[22]);
  uint16_t currentLargeRaw = combineBytes(receivedData[23], receivedData[24]);

  float currentSmall = currentSmallRaw / 10000.0;
  float currentLarge = currentLargeRaw / 5000.0;

  if (currentSmallRaw != 0) {
    current = currentSmall;
    usingSmallCurrent = true;
  } else {
    current = currentLarge;
    usingSmallCurrent = false;
  }
}

void JSY_MK194::parsePower() {
  uint32_t powerRaw =
    ((uint32_t)combineBytes(receivedData[9],  receivedData[10]) << 16) |
     combineBytes(receivedData[11], receivedData[12]);

  power = powerRaw / 100.0;
}

/* ===== PF ===== */
float JSY_MK194::calculateSmartPF(float pfFromMeter) {
  const float MIN_CURRENT = 0.08;
  const float MIN_PF = 0.1;

  float pf;

  if (current < MIN_CURRENT) {
    if (voltage * current > 0.1) {
      pf = power / (voltage * current);
    } else {
      pf = 0;
    }
  } else {
    pf = pfFromMeter;
  }

  if (pf < MIN_PF) pf = MIN_PF;
  if (pf > 1.0) pf = 1.0;

  return pf;
}

/* ===== PUBLIC ===== */
bool JSY_MK194::update() {

  sendReadCommand();
  if (!receiveResponseFrame()) return false;

  parseVoltage();
  parseCurrent();
  parsePower();

  float pfRaw;
  if (usingSmallCurrent) {
    pfRaw = combineBytes(receivedData[27], receivedData[28]) / 1000.0;
  } else {
    pfRaw = combineBytes(receivedData[29], receivedData[30]) / 1000.0;
  }

  powerFactor = calculateSmartPF(pfRaw);

  return true;
}
