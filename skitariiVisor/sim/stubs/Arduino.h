#pragma once
// Host-side stand-in for the Arduino core: just enough surface to compile and
// run the visor sketch off-target. Serial output goes to stderr so a raw video
// stream can be piped on stdout without corruption.
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <cmath>
#include <iostream>
#include <string>

// Arduino core typedef — the sketch's MQTT callback signature uses `byte`.
typedef uint8_t byte;

#define F(x) x
#define PI 3.141592653589793238462643383279
#define TWO_PI 6.283185307179586476925286766559

#define INPUT 0x0
#define OUTPUT 0x1
#define INPUT_PULLUP 0x2
#define HIGH 0x1
#define LOW 0x0
#define LED_BUILTIN 2

extern uint32_t g_host_millis;

inline uint32_t millis() { return g_host_millis; }
inline unsigned long micros() { return (unsigned long)g_host_millis * 1000UL; }
inline void delay(unsigned long ms) { g_host_millis += (uint32_t)ms; }
inline void delayMicroseconds(unsigned int) {}
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t, uint8_t) {}
inline int  digitalRead(uint8_t) { return 0; }

struct HostSerial {
  void begin(unsigned long) {}
  void end() {}
  void flush() {}
  void println() { std::cerr << "\n"; }
  void println(const char *s) { std::cerr << s << "\n"; }
  void print(const char *s) { std::cerr << s; }
  int printf(const char *fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) std::cerr << buf;
    return n;
  }
};

extern HostSerial Serial;
