#pragma once

#include <stdint.h>
#include <stdlib.h>   // strtod, strtol
#include <string.h>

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


// ---- automatic fast lane (`ota config autolane/lanes/lanewin`) ----
// A lane in exact integer units, so two nodes can compare lanes byte-for-byte (no float equality) and it
// fits the OTA_LANE wire message: frequency in kHz, bandwidth in units of 10 Hz (7.8 kHz -> 780,
// 31.25 kHz -> 3125, 500 kHz -> 50000), SF, CR, and the longest the radios may stay on it (minutes).
#ifndef OTA_MAX_LANES
#define OTA_MAX_LANES 3            // approved lanes a node keeps (`ota config lanes a;b;c`)
#endif
struct LaneSpec { uint32_t f_khz; uint16_t bw10; uint8_t sf, cr; uint16_t mins; };
static const uint8_t OTA_LANE_PACKED = 10;   // persisted/wire size of one LaneSpec (packed, LE)

inline LaneSpec lane_spec_make(float f, float bw, uint8_t sf, uint8_t cr, uint16_t mins) {
  LaneSpec l;
  l.f_khz = (uint32_t)(f * 1000.0f + 0.5f);
  l.bw10 = (uint16_t)(bw * 100.0f + 0.5f);
  l.sf = sf; l.cr = cr; l.mins = mins;
  return l;
}
inline float lane_freq(const LaneSpec& l) { return (float)l.f_khz / 1000.0f; }
inline float lane_bw(const LaneSpec& l)   { return (float)l.bw10 / 100.0f; }
// Same radio settings (the time limit is each node's own business).
inline bool lane_same(const LaneSpec& a, const LaneSpec& b) {
  return a.f_khz == b.f_khz && a.bw10 == b.bw10 && a.sf == b.sf && a.cr == b.cr;
}
inline void lane_pack(uint8_t* p, const LaneSpec& l) {
  p[0] = (uint8_t)l.f_khz; p[1] = (uint8_t)(l.f_khz >> 8); p[2] = (uint8_t)(l.f_khz >> 16); p[3] = (uint8_t)(l.f_khz >> 24);
  p[4] = (uint8_t)l.bw10; p[5] = (uint8_t)(l.bw10 >> 8); p[6] = l.sf; p[7] = l.cr;
  p[8] = (uint8_t)l.mins; p[9] = (uint8_t)(l.mins >> 8);
}
inline LaneSpec lane_unpack(const uint8_t* p) {
  LaneSpec l;
  l.f_khz = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
  l.bw10 = (uint16_t)(p[4] | (p[5] << 8)); l.sf = p[6]; l.cr = p[7]; l.mins = (uint16_t)(p[8] | (p[9] << 8));
  return l;
}
// A stored/received lane is usable only if it would also pass the CLI parser (guards corrupt prefs and
// stray wire values: the radio is never retuned to something a person couldn't have typed).
inline bool lane_valid(const LaneSpec& l) {
  if (l.f_khz < 150000 || l.f_khz > 2500000) return false;
  static const uint16_t BWS[] = {780, 1040, 1560, 2080, 3125, 4170, 6250, 12500, 25000, 50000};
  bool ok = false; for (uint16_t b : BWS) if (l.bw10 == b) { ok = true; break; }
  return ok && l.sf >= 5 && l.sf <= 12 && l.cr >= 5 && l.cr <= 8 && l.mins >= 1 && l.mins <= 120;
}

// Parse up to `max` lanes separated by ';' ("915.5,500,5,5,20; 920,500,5,5"). Returns the count (>= 1),
// or -1 if any entry is malformed (all-or-nothing, so a typo never leaves half a list).
inline int ota_parse_lane_list(const char* s, LaneSpec* out, int max) {
  int n = 0;
  char buf[48];
  while (*s) {
    while (*s == ' ' || *s == ';') s++;
    if (!*s) break;
    const char* e = strchr(s, ';');
    size_t len = e ? (size_t)(e - s) : strlen(s);
    if (len == 0 || len >= sizeof(buf) || n >= max) return -1;
    memcpy(buf, s, len); buf[len] = 0;
    float f, bw; uint8_t sf, cr; uint16_t mins;
    if (!ota_parse_lane_spec(buf, f, bw, sf, cr, mins)) return -1;
    out[n++] = lane_spec_make(f, bw, sf, cr, mins);
    s += len;
  }
  return n > 0 ? n : -1;
}

// Time window for AUTOMATIC lanes, in local hours: "2-5 -8" = 02:00 to 05:00 at UTC-8. start > end wraps
// past midnight ("23-5"); start == end = all day. Manual `ota lane` / `ota pull ... F,BW,SF,CR` ignore it.
inline bool ota_parse_window(const char* s, uint8_t& start, uint8_t& end, int8_t& utc_off) {
  char* e;
  long a = strtol(s, &e, 10); if (e == s || *e != '-') return false;
  s = e + 1;
  long b = strtol(s, &e, 10); if (e == s) return false;
  s = e; while (*s == ' ') s++;
  long o = 0;
  if (*s) { o = strtol(s, &e, 10); if (e == s) return false; s = e; while (*s == ' ') s++; if (*s) return false; }
  if (a < 0 || a > 23 || b < 0 || b > 23 || o < -12 || o > 14) return false;
  start = (uint8_t)a; end = (uint8_t)b; utc_off = (int8_t)o;
  return true;
}
// Is the window open at `epoch` (UTC seconds)? Window off = always open. A clock that was never set
// (before 2024) can't tell the time, so a configured window then stays CLOSED (the safe answer).
inline bool ota_lane_window_open(uint32_t epoch, bool on, uint8_t start, uint8_t end, int8_t utc_off) {
  if (!on) return true;
  if (epoch < 1704067200UL) return false;                              // 2024-01-01: clock not set
  int h = (int)((epoch / 3600UL) % 24UL) + utc_off;
  h = ((h % 24) + 24) % 24;
  if (start == end) return true;
  if (start < end) return h >= start && h < end;
  return h >= start || h < end;                                        // wraps midnight
}

} // namespace ota
} // namespace mesh
