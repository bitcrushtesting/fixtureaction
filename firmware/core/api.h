// JSON-RPC 2.0 on top of the engine. One line in, at most one line out.
#pragma once

#include <string>
#include <string_view>

#include "engine.h"

namespace fixa {

// The longest request line, without the newline.
inline constexpr size_t kMaxLine = 8192;

class Api {
 public:
  Api(Engine& engine, std::string serial) : engine_(engine), serial_(std::move(serial)) {}

  // Activates the saved configuration or, if there is none, the built-in one.
  void Boot();

  // The response without newline; empty if there is nothing to answer.
  std::string Handle(std::string_view line);

  // The next pending notification, or empty.
  std::string NextNotification();

  Engine& engine() { return engine_; }
  const std::string& serial() const { return serial_; }
  // "stored", "builtin" or "api"; empty if there is none.
  const std::string& config_source() const { return config_source_; }
  const std::string& config_error() const { return config_error_; }
  void ConfigLoaded() {
    config_source_ = "api";
    config_error_.clear();
  }

 private:
  Engine& engine_;
  std::string serial_;
  std::string config_source_;
  std::string config_error_;
};

// Collects bytes into lines and drops lines that are too long.
class LineBuffer {
 public:
  // True when `line()` holds a complete line; call `Clear` after using it.
  bool Feed(char c);
  // An over-long line ended: `line()` is empty and the caller should report it.
  bool overflow() const { return overflow_; }
  std::string_view line() const { return line_; }
  void Clear();

 private:
  std::string line_;
  bool overflow_ = false;
};

// The reply to an over-long line.
std::string OverflowResponse();

}  // namespace fixa
