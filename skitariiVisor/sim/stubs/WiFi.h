#pragma once
// Host-side stand-in for the ESP32 WiFi library: a no-op surface so the visor
// sketch compiles and runs off-target without touching a radio. status()
// reports disconnected, so the render exercises the retry path but never
// actually "joins" anything.
#include <Arduino.h>

#define WIFI_STA         0x01
#define WL_CONNECTED     3
#define WL_DISCONNECTED  6

class WiFiClass {
public:
  void mode(uint8_t) {}
  bool begin(const char *ssid, const char *pass) { (void)ssid; (void)pass; return true; }
  int  status() { return WL_DISCONNECTED; }
};

inline WiFiClass WiFi;