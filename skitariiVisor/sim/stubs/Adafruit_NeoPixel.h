#pragma once
// Host-side stand-in for Adafruit NeoPixel. Records pixel state and mirrors the
// real library's behaviour of applying setBrightness() inside show(), so the
// render matches what the strip would actually emit.
#include <Arduino.h>
#include <vector>
#include <algorithm>

#define NEO_KHZ800 0x00
#define NEO_KHZ400 0x10
#define NEO_GRB 0x00
#define NEO_RGB 0x00
#define NEO_RBG 0x00
#define NEO_GRBW 0x00
#define NEO_RGBW 0x00
#define NEO_SPDMASK 0x0f

class Adafruit_NeoPixel {
public:
  Adafruit_NeoPixel(uint16_t n, uint8_t pin, uint8_t type = 0)
      : n_(n), pin_(pin), type_(type), buf_(n, 0), shown_(n, 0) {
    registry().push_back(this);
  }
  Adafruit_NeoPixel(const Adafruit_NeoPixel &) = delete;
  Adafruit_NeoPixel &operator=(const Adafruit_NeoPixel &) = delete;

  // Host-only: the controller the sketch created on `pin`, or nullptr. Lets the
  // renderer cope with a controller that is commented out of the sketch.
  static const Adafruit_NeoPixel *onPin(uint8_t pin) {
    for (const Adafruit_NeoPixel *p : registry()) if (p->pin_ == pin) return p;
    return nullptr;
  }

  uint16_t numPixels() const { return n_; }
  uint8_t  getPin() const { return pin_; }
  uint8_t  getType() const { return type_; }
  void begin() { begun_ = true; }

  void show() {
    const unsigned b = brightness_;
    for (uint16_t i = 0; i < n_; i++) {
      const uint32_t c = buf_[i];
      const uint8_t r = (uint8_t)(((c >> 16) & 0xFF) * b / 255);
      const uint8_t g = (uint8_t)(((c >> 8) & 0xFF) * b / 255);
      const uint8_t bl = (uint8_t)((c & 0xFF) * b / 255);
      shown_[i] = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)bl;
    }
  }

  void setBrightness(uint8_t b) { brightness_ = b; }
  uint8_t getBrightness() const { return brightness_; }

  void setPixelColor(uint16_t i, uint32_t c) { if (i < n_) buf_[i] = c; }
  void setPixelColor(uint16_t i, uint8_t r, uint8_t g, uint8_t b) {
    if (i < n_) buf_[i] = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
  }
  uint32_t getPixelColor(uint16_t i) const { return i < n_ ? shown_[i] : 0; }

  void clear() { std::fill(buf_.begin(), buf_.end(), 0u); }

  const std::vector<uint32_t> &shown() const { return shown_; }
  bool begun() const { return begun_; }

private:
  static std::vector<const Adafruit_NeoPixel *> &registry() {
    static std::vector<const Adafruit_NeoPixel *> r;
    return r;
  }
  uint16_t n_;
  uint8_t  pin_;
  uint8_t  type_;
  uint8_t  brightness_ = 0;
  bool     begun_ = false;
  std::vector<uint32_t> buf_;
  std::vector<uint32_t> shown_;
};
