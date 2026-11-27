#pragma once

#include <stdint.h>
#include <stdlib.h>   // strtod

namespace mesh {
namespace ota {

// Parse "F,BW,SF,CR[,MIN]" (commas and/or spaces). Same ranges as `tempradio`. MIN defaults to 20.
inline bool ota_parse_lane_spec(const char* s, float& f, float& bw, uint8_t& sf, uint8_t& cr, uint16_t& mins) {
  double v[5] = {0, 0, 0, 0, 20}; int n = 0;
  while (*s && n < 5) {
    while (*s == ' ' || *s == ',') s++;
    if (!*s) break;
    char* e; double x = strtod(s, &e);
    if (e == s) return false;
    v[n++] = x; s = e;
    if (*s && *s != ' ' && *s != ',') return false;
  }
  while (*s == ' ' || *s == ',') s++;
  if (*s || n < 4) return false;
  if (!(v[0] >= 150.0 && v[0] <= 2500.0)) return false;
  // only the bandwidths an SX126x/LR11xx can actually set (a typo like 50 would leave the radio half-set)
  static const double BWS[] = {7.8, 10.4, 15.6, 20.8, 31.25, 41.7, 62.5, 125, 250, 500};
  bool bw_ok = false;
  for (double b : BWS) if (v[1] > b - 0.06 && v[1] < b + 0.06) { bw_ok = true; break; }
  if (!bw_ok) return false;
  for (int i = 2; i < 5; i++) if (v[i] != (double)(long)v[i]) return false;   // SF, CR, MIN are whole numbers
  if (v[2] < 5 || v[2] > 12 || v[3] < 5 || v[3] > 8 || v[4] < 1 || v[4] > 120) return false;
  f = (float)v[0]; bw = (float)v[1]; sf = (uint8_t)v[2]; cr = (uint8_t)v[3]; mins = (uint16_t)v[4];
  return true;
}

} // namespace ota
} // namespace mesh
