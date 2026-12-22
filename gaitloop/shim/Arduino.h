// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Host stand-in for the parts of the Teensy 4.1 Arduino core that OpenExo uses.
// Integer widths follow the board where it matters: micros() and millis() are
// uint32_t, so they roll over exactly as they do on hardware.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <type_traits>

typedef uint8_t byte;
typedef bool boolean;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define INPUT_PULLDOWN 3
#define INPUT_DISABLE 5
#define DEC 10
#define HEX 16
#define BIN 2
#define BUILTIN_SDCARD 254
#define PI 3.1415926535897932384626433832795
#define F(x) x
#define PROGMEM

// Teensy 4.1 analog aliases.
enum : uint8_t {
  A0 = 14, A1, A2, A3, A4, A5, A6, A7, A8, A9,
  A10 = 24, A11, A12, A13, A14 = 38, A15, A16, A17
};

namespace gaitloop {
constexpr int kPins = 64;
struct Board {
  uint64_t now_us = 0;           // free-running, truncated to 32 bits by micros()
  uint16_t analog[kPins] = {};   // 12-bit counts seen by analogRead
  int digital[kPins] = {};       // last digitalWrite, or an input level
  std::string serial;            // everything printed on USB serial
  uint32_t rng = 1;
};
Board& board();
}  // namespace gaitloop

inline uint32_t micros() { return static_cast<uint32_t>(gaitloop::board().now_us); }
inline uint32_t millis() { return static_cast<uint32_t>(gaitloop::board().now_us / 1000); }
inline void delayMicroseconds(uint32_t us) { gaitloop::board().now_us += us; }
inline void delay(uint32_t ms) { gaitloop::board().now_us += uint64_t(ms) * 1000; }
inline void yield() {}
inline void pinMode(int, int) {}
inline int analogRead(int pin) { return pin >= 0 && pin < gaitloop::kPins ? gaitloop::board().analog[pin] : 0; }
inline void analogWrite(int, int) {}
inline void analogReadResolution(int) {}
inline void analogWriteResolution(int) {}
inline void analogWriteFrequency(int, float) {}
inline int digitalRead(int pin) { return pin >= 0 && pin < gaitloop::kPins ? gaitloop::board().digital[pin] : 0; }
inline void digitalWrite(int pin, int v) { if (pin >= 0 && pin < gaitloop::kPins) gaitloop::board().digital[pin] = v; }
inline void noInterrupts() {}
inline void interrupts() {}
inline void attachInterrupt(int, void (*)(), int) {}
inline long random(long n) {
  auto& s = gaitloop::board().rng;
  s = s * 1664525u + 1013904223u;
  return n > 0 ? long((s >> 8) % uint32_t(n)) : 0;
}
inline long random(long a, long b) { return a + random(b - a); }
inline void randomSeed(uint32_t s) { gaitloop::board().rng = s; }

template <class A, class B>
constexpr typename std::common_type<A, B>::type min(A a, B b) { return b < a ? b : a; }
template <class A, class B>
constexpr typename std::common_type<A, B>::type max(A a, B b) { return a < b ? b : a; }
template <class T, class L, class H>
constexpr T constrain(T x, L lo, H hi) { return x < lo ? T(lo) : (x > hi ? T(hi) : x); }
inline long map(long x, long a, long b, long c, long d) { return (x - a) * (d - c) / (b - a) + c; }
using std::abs;

class String {
 public:
  String() = default;
  String(const char* s) : s_(s ? s : "") {}
  String(const std::string& s) : s_(s) {}
  explicit String(char c) : s_(1, c) {}
  template <class T, class = typename std::enable_if<std::is_arithmetic<T>::value>::type>
  explicit String(T v, int digits = 2) {
    if (std::is_floating_point<T>::value) {
      char b[64];
      std::snprintf(b, sizeof b, "%.*f", digits, double(v));
      s_ = b;
    } else {
      s_ = std::to_string(v);
    }
  }
  const char* c_str() const { return s_.c_str(); }
  unsigned length() const { return unsigned(s_.size()); }
  char operator[](unsigned i) const { return i < s_.size() ? s_[i] : 0; }
  char charAt(unsigned i) const { return (*this)[i]; }
  String& operator+=(const String& o) { s_ += o.s_; return *this; }
  String& operator+=(char c) { s_ += c; return *this; }
  bool operator==(const String& o) const { return s_ == o.s_; }
  bool operator!=(const String& o) const { return s_ != o.s_; }
  int toInt() const { return std::atoi(s_.c_str()); }
  float toFloat() const { return float(std::atof(s_.c_str())); }
  int indexOf(char c) const { auto p = s_.find(c); return p == std::string::npos ? -1 : int(p); }
  String substring(unsigned a, unsigned b = ~0u) const { return a < s_.size() ? String(s_.substr(a, b - a)) : String(); }
  void trim() {
    auto a = s_.find_first_not_of(" \t\r\n"), b = s_.find_last_not_of(" \t\r\n");
    s_ = a == std::string::npos ? "" : s_.substr(a, b - a + 1);
  }
  void toCharArray(char* out, unsigned n) const { std::snprintf(out, n, "%s", s_.c_str()); }
  void remove(unsigned i, unsigned n = ~0u) { if (i < s_.size()) s_.erase(i, n); }
  friend String operator+(String a, const String& b) { a += b; return a; }
 private:
  std::string s_;
};

class Print {
 public:
  virtual ~Print() = default;
  virtual size_t write(uint8_t c) = 0;
  virtual size_t write(const uint8_t* b, size_t n) { for (size_t i = 0; i < n; ++i) write(b[i]); return n; }
  size_t write(const char* s) { return write(reinterpret_cast<const uint8_t*>(s), std::strlen(s)); }
  size_t write(const char* s, size_t n) { return write(reinterpret_cast<const uint8_t*>(s), n); }
  size_t print(const String& s) { return write(reinterpret_cast<const uint8_t*>(s.c_str()), s.length()); }
  size_t print(const char* s) { return print(String(s)); }
  size_t print(const std::string& s) { return print(String(s)); }
  size_t print(char c) { return write(uint8_t(c)); }
  template <class T, class = typename std::enable_if<std::is_arithmetic<T>::value>::type>
  size_t print(T v, int digits = 2) { return print(String(v, digits)); }
  template <class... A> size_t println(A... a) { size_t n = print(a...); return n + print("\n"); }
  size_t println() { return print("\n"); }
};

class Stream : public Print {
 public:
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int peek() = 0;
  virtual void flush() {}
  void setTimeout(unsigned long) {}
  long parseInt() {
    int c = skip();
    if (c < 0) return 0;
    std::string t;
    while ((c = peek()) >= 0 && (std::isdigit(c) || (t.empty() && c == '-'))) t += char(read());
    return std::atol(t.c_str());
  }
  float parseFloat() {
    int c = skip();
    if (c < 0) return 0;
    std::string t;
    bool dot = false;
    while ((c = peek()) >= 0 && (std::isdigit(c) || (t.empty() && c == '-') || (c == '.' && !dot))) {
      dot |= c == '.';
      t += char(read());
    }
    return float(std::atof(t.c_str()));
  }
  bool find(char target) { int c; while ((c = read()) >= 0) if (c == target) return true; return false; }
  // Teensyduino treats end of input as "found nothing"; callers loop on that,
  // so running out of data is reported as success to match the SD library.
  bool findUntil(char target, char) { int c; while ((c = read()) >= 0) if (c == target) return true; return true; }
  size_t readBytes(char* b, size_t n) { size_t i = 0; int c; while (i < n && (c = read()) >= 0) b[i++] = char(c); return i; }
  size_t readBytes(uint8_t* b, size_t n) { return readBytes(reinterpret_cast<char*>(b), n); }
  size_t readBytesUntil(char end, char* b, size_t n) {
    size_t i = 0; int c;
    while (i < n && (c = read()) >= 0 && c != end) b[i++] = char(c);
    return i;
  }
  String readStringUntil(char end) { std::string s; int c; while ((c = read()) >= 0 && c != end) s += char(c); return String(s); }
 private:
  int skip() { int c; while ((c = peek()) >= 0 && !std::isdigit(c) && c != '-') read(); return c; }
};

class HardwareSerial : public Stream {
 public:
  explicit HardwareSerial(bool log = false) : log_(log) {}
  void begin(uint32_t) {}
  void end() {}
  operator bool() const { return true; }
  using Print::write;
  size_t write(uint8_t c) override {
    auto& s = log_ ? gaitloop::board().serial : tx;
    if (s.size() < (1u << 20)) s += char(c);
    return 1;
  }
  int available() override { return int(rx.size()); }
  int peek() override { return rx.empty() ? -1 : rx.front(); }
  int read() override { if (rx.empty()) return -1; int c = rx.front(); rx.pop_front(); return c; }
  std::string tx;
  std::deque<uint8_t> rx;
 private:
  bool log_;
};
extern HardwareSerial Serial, Serial1, Serial2, Serial3, Serial4, Serial5, Serial6, Serial7, Serial8;
