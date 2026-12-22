// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// SD card stand-in, backed by a directory on the host.
#pragma once
#include <fstream>
#include <memory>
#include <sstream>
#include "Arduino.h"

#define FILE_READ 0
#define FILE_WRITE 1

namespace gaitloop { std::string& sd_root(); }

class File : public Stream {
 public:
  File() = default;
  File(std::string name, std::string data) : d_(std::make_shared<Data>(Data{std::move(name), std::move(data), 0})) {}
  operator bool() const { return bool(d_); }
  bool operator!() const { return !d_; }
  using Print::write;
  size_t write(uint8_t) override { return 0; }
  int available() override { return d_ ? int(d_->s.size() - d_->pos) : 0; }
  int peek() override { return available() ? uint8_t(d_->s[d_->pos]) : -1; }
  int read() override { return available() ? uint8_t(d_->s[d_->pos++]) : -1; }
  int read(void* b, size_t n) {
    n = std::min(n, size_t(available()));
    if (n) std::memcpy(b, d_->s.data() + d_->pos, n), d_->pos += n;
    return int(n);
  }
  bool seek(uint64_t p) { if (!d_ || p > d_->s.size()) return false; d_->pos = size_t(p); return true; }
  uint64_t position() const { return d_ ? d_->pos : 0; }
  uint64_t size() const { return d_ ? d_->s.size() : 0; }
  void close() { d_.reset(); }
  const char* name() const { return d_ ? d_->n.c_str() : ""; }
  bool isDirectory() const { return false; }
 private:
  struct Data { std::string n, s; size_t pos; };
  std::shared_ptr<Data> d_;
};

class SDClass {
 public:
  bool begin(int = 0) { return !gaitloop::sd_root().empty(); }
  bool exists(const char* p) { return bool(open(p)); }
  File open(const char* p, int = FILE_READ) {
    std::string rel(p);
    while (!rel.empty() && rel[0] == '/') rel.erase(0, 1);
    std::ifstream f(gaitloop::sd_root() + "/" + rel, std::ios::binary);
    if (!f) return File();
    std::ostringstream o;
    o << f.rdbuf();
    return File(rel, o.str());
  }
};
extern SDClass SD;
