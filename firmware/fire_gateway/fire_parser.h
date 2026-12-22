// fire_parser.h - parses the panel's ASCII lines (same format as protocol.py).
// Line: HH:MM:SS DD/MM/YY EVENT ADDR ZONE DEVICE TEXT
// States: ALARM, TROUBLE, SUPERVISORY (NORMAL after RESTORE). Keep-alive: POLL.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FP_LOOPS 10
#define FP_DET 159
#define FP_MOD 159
#define FP_MAX_NODES 4
#define FP_MAX_LINE 200

enum FpEvent : uint8_t { EV_ALARM, EV_TROUBLE, EV_SUPERVISORY, EV_RESTORE, EV_ACK, EV_SILENCE, EV_RESET, EV_POLL, EV_TIMESYNC, EV_READING, EV_COUNT };
static const char* const FP_EV_NAME[EV_COUNT] = {"ALARM", "TROUBLE", "SUPERVISORY", "RESTORE", "ACK", "SILENCE", "RESET", "POLL", "TIMESYNC", "READING"};

enum FpState : uint8_t { ST_NORMAL, ST_ALARM, ST_TROUBLE, ST_SUPERVISORY, ST_COUNT };
static const char* const FP_ST_NAME[ST_COUNT] = {"NORMAL", "ALARM", "TROUBLE", "SUPERVISORY"};

// state an event leads to, or -1 if the event is not a state change
static inline int fp_state_of(FpEvent e) {
  switch (e) {
    case EV_ALARM: return ST_ALARM;
    case EV_TROUBLE: return ST_TROUBLE;
    case EV_SUPERVISORY: return ST_SUPERVISORY;
    case EV_RESTORE: return ST_NORMAL;
    default: return -1;
  }
}
static inline bool fp_is_operator(FpEvent e) { return e == EV_ACK || e == EV_SILENCE || e == EV_RESET; }

struct FireMsg {
  char ts[20];          // 2026-10-18T14:32:07
  FpEvent ev;
  uint8_t node;         // 1..FP_MAX_NODES
  uint8_t loop;         // 0 = panel-level line
  char kind;            // 'D' / 'M' / 0
  uint16_t num;
  char addr[12];
  int zone;             // -1 = none
  char dev[14];
  char text[40];
  bool hasValue;
  float value;
};

// copy that keeps the text JSON-safe (no quotes, backslashes or control characters)
static inline void fp_copy(char* d, size_t n, const char* s) {
  size_t i = 0;
  for (; s[i] && i + 1 < n; i++) {
    char c = s[i];
    d[i] = (c == '"' || c == '\\') ? '\'' : ((c < 32 || c > 126) ? '?' : c);
  }
  d[i] = 0;
}

class FireLineAssembler {
 public:
  uint32_t linesOk = 0, badLines = 0, oversize = 0;

  // feed one byte; returns true when a complete valid line was parsed into m
  bool feed(char c, FireMsg& m) {
    if (c == '\r' || c == '\n') {
      bool ok = false;
      if (skipping) skipping = false;
      else if (n > 0) {
        buf[n] = 0;
        ok = parse(buf, m);
        if (ok) linesOk++; else badLines++;
      }
      n = 0;
      return ok;
    }
    if (skipping) return false;
    if (n >= FP_MAX_LINE) { skipping = true; oversize++; n = 0; return false; }
    buf[n++] = c;
    return false;
  }

 private:
  char buf[FP_MAX_LINE + 1];
  uint16_t n = 0;
  bool skipping = false;

  static bool dig(const char* s, int k) {
    for (int i = 0; i < k; i++) if (s[i] < '0' || s[i] > '9') return false;
    return true;
  }
  static int n2(const char* s) { return (s[0] - '0') * 10 + (s[1] - '0'); }
  static char* tok(char*& p) {
    while (*p == ' ') p++;
    if (!*p) return nullptr;
    char* s = p;
    while (*p && *p != ' ') p++;
    if (*p) *p++ = 0;
    return s;
  }

  static bool parse(char* s, FireMsg& m) {
    if (strlen(s) < 20) return false;
    if (!(dig(s, 2) && s[2] == ':' && dig(s + 3, 2) && s[5] == ':' && dig(s + 6, 2) && s[8] == ' ' &&
          dig(s + 9, 2) && s[11] == '/' && dig(s + 12, 2) && s[14] == '/' && dig(s + 15, 2) && s[17] == ' '))
      return false;
    int hh = n2(s), mi = n2(s + 3), ss = n2(s + 6), dd = n2(s + 9), mo = n2(s + 12), yy = n2(s + 15);
    if (hh > 23 || mi > 59 || ss > 59 || mo < 1 || mo > 12 || dd < 1 || dd > 31) return false;
    snprintf(m.ts, sizeof m.ts, "20%02d-%02d-%02dT%02d:%02d:%02d", yy, mo, dd, hh, mi, ss);

    char* p = s + 18;
    char* evS = tok(p);
    char* adS = tok(p);
    char* znS = tok(p);
    char* dvS = tok(p);
    if (!evS || !adS || !znS || !dvS) return false;

    int ev = -1;
    for (int i = 0; i < EV_COUNT; i++) if (!strcmp(evS, FP_EV_NAME[i])) ev = i;
    if (ev < 0) return false;
    m.ev = (FpEvent)ev;

    size_t al = strlen(adS);
    if ((al != 3 && al != 10) || adS[0] != 'N' || !dig(adS + 1, 2)) return false;
    int node = n2(adS + 1);
    if (node < 1 || node > FP_MAX_NODES) return false;
    m.node = node; m.loop = 0; m.kind = 0; m.num = 0; m.zone = -1;
    bool isState = fp_state_of(m.ev) >= 0;

    if (al == 10) {                                   // point address N01L02D045
      if (adS[3] != 'L' || !dig(adS + 4, 2) || (adS[6] != 'D' && adS[6] != 'M') || !dig(adS + 7, 3)) return false;
      int lp = n2(adS + 4), nu = atoi(adS + 7), lim = adS[6] == 'D' ? FP_DET : FP_MOD;
      if (lp < 1 || lp > FP_LOOPS || nu < 1 || nu > lim || (!isState && m.ev != EV_READING)) return false;
      if (strlen(znS) != 4 || znS[0] != 'Z' || !dig(znS + 1, 3)) return false;
      m.loop = lp; m.kind = adS[6]; m.num = nu; m.zone = atoi(znS + 1);
    } else if (isState && strcmp(dvS, "PANEL")) {      // panel-level lines must be device PANEL
      return false;
    }

    size_t dl = strlen(dvS);
    if (dl >= sizeof m.dev) return false;
    for (size_t i = 0; i < dl; i++)
      if (!((dvS[i] >= 'A' && dvS[i] <= 'Z') || (dvS[i] >= '0' && dvS[i] <= '9') || dvS[i] == '-')) return false;
    fp_copy(m.addr, sizeof m.addr, adS);
    fp_copy(m.dev, sizeof m.dev, dvS);

    while (*p == ' ') p++;
    size_t tl = strlen(p);
    while (tl && p[tl - 1] == ' ') p[--tl] = 0;
    fp_copy(m.text, sizeof m.text, p);

    m.hasValue = false; m.value = 0;
    const char* v = strstr(m.text, "OBSC ");
    if (!v) v = strstr(m.text, "TEMP ");
    if (v) { m.value = (float)atof(v + 5); m.hasValue = true; }
    return true;
  }
};
