// The hardware configuration: which pin is what, and which chips are on the
// buses. One JSON format for the API, the flash and the build.
#pragma once

#include <ArduinoJson.h>

#include "types.h"

namespace fixa {

// Compiled in; chosen with -DFIXA_CONFIG=<file>.
extern const char* const kBuiltinConfig;

Result<Config> ParseConfig(JsonVariantConst json);
Result<Config> ParseConfig(std::string_view text);

// What each function can use on this chip.
void WriteCapabilities(JsonVariant out);

std::string PinName(Pin pin);

}  // namespace fixa
