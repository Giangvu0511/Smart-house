#ifndef JSY_MK194_H
#define JSY_MK194_H

#include <Arduino.h>
#include <SoftwareSerial.h>

class JSY_MK194 {
public:
  JSY_MK194(SoftwareSerial &serial);

  bool update();

  float voltage;
  float current;
  float power;
  float powerFactor;

private:
  SoftwareSerial *jsySerial;
  byte receivedData[35];

  bool usingSmallCurrent;

  uint16_t combineBytes(uint8_t highByte, uint8_t lowByte);

  void sendReadCommand();
  bool receiveResponseFrame();

  void parseVoltage();
  void parseCurrent();
  void parsePower();
  float calculateSmartPF(float pfFromMeter);
};

#endif
