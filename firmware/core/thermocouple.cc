#include "thermocouple.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <span>

namespace fixa {
namespace {

// A polynomial plus a * exp(b * (t - c)^2).
struct Piece {
  double from, to;
  std::span<const double> coefficients;
  double a, b, c;
};

#include "thermocouple_tables.inc"

std::span<const Piece> Pieces(char type) {
  switch (type) {
    case 'B': return kB;
    case 'E': return kE;
    case 'J': return kJ;
    case 'K': return kK;
    case 'N': return kN;
    case 'R': return kR;
    case 'S': return kS;
    case 'T': return kT;
  }
  return {};
}

}  // namespace

bool IsThermocouple(char type) { return !Pieces(type).empty(); }

double ThermocoupleMin(char type) { return type == 'B' ? 50 : Pieces(type).front().from; }

double ThermocoupleMax(char type) { return Pieces(type).back().to; }

double ThermocoupleMv(char type, double celsius) {
  const auto pieces = Pieces(type);
  const double t = std::clamp(celsius, pieces.front().from, pieces.back().to);
  const Piece* piece = &pieces.back();
  for (const Piece& p : pieces) {
    if (t <= p.to) {
      piece = &p;
      break;
    }
  }
  double mv = 0;
  for (const double c : piece->coefficients) mv = mv * t + c;
  if (piece->a != 0) mv += piece->a * std::exp(piece->b * (t - piece->c) * (t - piece->c));
  return mv;
}

double ThermocoupleCelsius(char type, double mv) {
  double lo = ThermocoupleMin(type);
  double hi = ThermocoupleMax(type);
  if (mv <= ThermocoupleMv(type, lo)) return lo;
  if (mv >= ThermocoupleMv(type, hi)) return hi;
  // 2000 degrees down to 2 millidegrees.
  for (int i = 0; i < 20; ++i) {
    const double mid = (lo + hi) / 2;
    (ThermocoupleMv(type, mid) < mv ? lo : hi) = mid;
  }
  return (lo + hi) / 2;
}

}  // namespace fixa
