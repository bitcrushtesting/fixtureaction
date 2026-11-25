#pragma once

#include <ArduinoJson.h>

#include <initializer_list>
#include <optional>
#include <string>

#include "types.h"

namespace fixa {

// What a request said, short enough to be repeated in an error message.
inline std::string Quote(std::string_view text) {
  constexpr size_t kMax = 40;
  std::string s = "'" + std::string(text.substr(0, kMax));
  return s + (text.size() > kMax ? "...'" : "'");
}

// Reads parameters and remembers the first problem. Unknown parameters are an
// error: a misspelled optional one must not be silently ignored.
class Reader {
 public:
  Reader(JsonVariantConst json, std::initializer_list<const char*> allowed) : json_(json) {
    if (!json.isNull() && !json.is<JsonObjectConst>()) {
      Problem("expected an object");
      return;
    }
    for (JsonPairConst kv : json.as<JsonObjectConst>()) {
      bool known = false;
      for (const char* a : allowed) known = known || kv.key() == a;
      if (!known) Problem("unknown parameter " + Quote(kv.key().c_str()));
    }
  }

  bool has(const char* key) const { return !json_[key].isUnbound(); }
  bool failed() const { return error_.has_value(); }

  double Number(const char* key, std::optional<double> fallback = {}) {
    return Get<double>(key, fallback, "a number");
  }
  uint32_t Uint(const char* key, std::optional<uint32_t> fallback = {}) {
    return Get<uint32_t>(key, fallback, "a non-negative integer");
  }
  bool Bool(const char* key, std::optional<bool> fallback = {}) {
    return Get<bool>(key, fallback, "true or false");
  }
  std::string Text(const char* key, std::optional<std::string> fallback = {}) {
    if (!has(key) && fallback) return *fallback;
    if (const char* s = json_[key].as<const char*>()) return s;
    Problem(std::string("'") + key + "' must be a string");
    return {};
  }
  // The index of the text in `values`.
  size_t Choice(const char* key, std::initializer_list<const char*> values,
                std::optional<size_t> fallback = {}) {
    if (!has(key) && fallback) return *fallback;
    const char* s = json_[key].as<const char*>();
    std::string list;
    size_t i = 0;
    for (const char* v : values) {
      if (s != nullptr && std::string_view(s) == v) return i;
      list += (i++ == 0 ? "" : ", ") + std::string(v);
    }
    Problem(std::string("'") + key + "' must be one of: " + list);
    return 0;
  }

  void Problem(std::string message, ErrorKind kind = ErrorKind::kInvalidParams) {
    if (!error_) error_ = Error{kind, std::move(message)};
  }
  Result<void> status() const {
    if (error_) return std::unexpected(*error_);
    return {};
  }

 private:
  template <typename T>
  T Get(const char* key, std::optional<T> fallback, const char* what) {
    if (!has(key) && fallback) return *fallback;
    if (json_[key].is<T>()) return json_[key].as<T>();
    Problem(std::string("'") + key + "' must be " + what);
    return T{};
  }

  JsonVariantConst json_;
  std::optional<Error> error_;
};

uint32_t Crc32(std::string_view text);

}  // namespace fixa
