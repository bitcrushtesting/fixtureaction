#pragma once

#include <optional>

#include "types.h"

namespace fixa {

// The letter of a supported type, B E J K N R S T.
bool IsThermocouple(char type);
// The temperatures for which the type is defined. Type B starts at 50 degrees:
// below, its voltage does not rise with the temperature.
double ThermocoupleMin(char type);
double ThermocoupleMax(char type);
// EMF in mV against a 0 degree reference. Outside the range: of the nearest end.
double ThermocoupleMv(char type, double celsius);
// The inverse.
double ThermocoupleCelsius(char type, double mv);

}  // namespace fixa
