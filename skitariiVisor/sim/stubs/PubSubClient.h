#pragma once
// Host-side stand-in for PubSubClient: a no-op MQTT surface so the visor sketch
// compiles and runs off-target without a broker. connected() stays false, so
// the render never pretends to hold a session.
#include <Arduino.h>

class WiFiClient {
public:
  void stop() {}
};

class PubSubClient {
public:
  explicit PubSubClient(WiFiClient &) {}
  void setCallback(void (*cb)(char *, byte *, unsigned int)) { (void)cb; }
  void setServer(const char *, uint16_t) {}
  bool connected() { return false; }
  void loop() {}
  bool connect(const char *) { return false; }
  bool subscribe(const char *) { return false; }
  bool publish(const char *, const byte *, unsigned int) { return false; }
};