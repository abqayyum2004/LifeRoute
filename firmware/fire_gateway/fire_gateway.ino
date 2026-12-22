// Fire panel gateway for XIAO ESP32-S3: panel --> ESP32 --Wi-Fi/TCP--> server.py
// Arduino IDE: Board = XIAO_ESP32S3, USB CDC On Boot = Enabled.
// Libraries: "Adafruit SSD1306" and "Adafruit GFX Library". Keep fire_parser.h in the same folder.
//
// States: ALARM, TROUBLE, SUPERVISORY only. They come ONLY from the panel; the ESP32 never creates one.
// Any change is sent to the server immediately. Every 30 s a status/health report is sent.
//
// ESP32 -> server (TCP): "@ {json}" lines.
//   * normal queue (40 msgs, drop oldest): status, operator, cmd, link, tickets
//   * PRIORITY queue (200 compact records): every state change (alarm / trouble / supervisory / restore).
//     A record is removed only after it was sent; if the queue is full the least important
//     (supervisory, then restore/trouble, alarms last) and oldest record is evicted.
// Server -> ESP32 (TCP): "!ACK 1"  "!SILENCE 1"  "!RESET 1"   (node 0 = all panels)
// Buttons: ACK / SILENCE / RESET -> all panels (node 0).
// USB (simulator): panel lines come in, commands go out as "> ACK N01" (N00 = all).
// Spike watch: the panel does the alarm verification. It shares the spike value as a READING line, then the 2nd and
//   3rd readings, and sends ALARM only if they are still over the level. The ESP32 forwards every ALARM at once and
//   never holds or creates one. It only watches the readings: if the panel does NOT alarm (a reading fell under the
//   level, or no ALARM within VERIFY_GRACE_MS after the last reading) the spike becomes a ticket (sensor fault).
// Panel -> ESP32: the panel sends a POLL line every ~2 s. The ESP32 consumes it (never forwarded). No POLL for
//   POLL_STALE_MS (10 s) = panel offline: OLED flashes it and a panel_link event goes to the server (not a panel trouble).
//   Every 30 s ONE status/poll report goes to the server with all the ESP32 knows (path, per-panel state + counts,
//   ticket summary), so the server can run its own checks: panel offline 10 s, gateway offline 90 s.
// Server link: Wi-Fi/TCP normally. When it has been down for SERIAL_SHIFT_MS the ESP32 shifts to "temporary serial":
//   the same "@ {json}" lines leave over the USB cable, the PC relay (panel_to_esp32.py) passes them to the server and
//   returns server commands ("!ACK 1"). Wi-Fi keeps retrying; when TCP is back the ESP32 returns to Wi-Fi by itself.
// Tickets: an unconfirmed spike (above), or a panel ALARM that clears by itself within SPIKE_MAX_MS (no RESET).
//   More than SPIKE_LIMIT tickets for one point inside SPIKE_WINDOW_MS = "nuisance" flag on the ticket / dashboard.
// Real panel: uncomment PANEL_UART (Serial1 RX=D7, TX=D6) and adapt the command text.

#include "secrets.h"             // copy secrets.example.h to secrets.h (git-ignored) and fill it in
#define SERVER_PORT 9000
#define GATEWAY_ID "esp32-1"
// #define PANEL_UART
#define PANEL_BAUD 9600
#define SERIAL_SHIFT_MS 6000UL         // server link down this long -> temporary serial
#define USB_ALIVE_MS 15000UL           // the PC must have sent something (panel line / ping) this recently

// Spike watch (readings shared by the panel)
#define VERIFY_READINGS 2              // readings after the spike reading before the panel's ALARM is expected
#define VERIFY_GRACE_MS 3000UL         // after the last reading: no ALARM from the panel within this = ticket
#define VERIFY_TIMEOUT_MS 12000UL      // readings stop coming and no ALARM = ticket
#define HEAT_ALARM_C 57.0f             // reading at/over this starts a watch (heat, deg C)
#define SMOKE_ALARM_OBSC 2.5f          // same for smoke / multi-sensor (%/ft)

// Spike / nuisance detection
#define SPIKE_MAX_MS 15000UL           // alarm that clears itself within this time = spike
#define SPIKE_LIMIT 5                  // more than this many spikes inside the window -> TROUBLE
#define SPIKE_WINDOW_MS (24UL * 3600UL * 1000UL)   // 24 h. For testing use (10UL * 60UL * 1000UL)

// SSD1306 128x64 OLED on hardware SPI
#define OLED_SCK D8
#define OLED_MOSI D10
#define OLED_CS D0
#define OLED_DC D1
#define OLED_RES D2
// Physical buttons: wire each between the pin and GND (internal pull-up is used)
#define BTN_ACK D3
#define BTN_SILENCE D4
#define BTN_RESET D5
#define RESET_HOLD_MS 1000     // RESET must be held this long (0 = instant press)

#include <WiFi.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "fire_parser.h"

#ifdef PANEL_UART
  #define PANEL_PORT Serial1
#else
  #define PANEL_PORT Serial
#endif

#define DBG(...) do { Serial.print("# "); Serial.printf(__VA_ARGS__); Serial.print("\n"); } while (0)
static const unsigned long STATUS_EVERY_MS = 30000;      // health report to the server
static const unsigned long POLL_STALE_MS = 10000;        // no POLL line for this long = panel not answering
static FireLineAssembler lineAsm;
static bool linkUp = false;
static bool serialMode = false;                          // server link goes over USB (temporary serial)
static bool netOff = false;                              // test switch: "!NET 0" forces Wi-Fi/server off
static unsigned long lastUsbRx = 0, tcpDownSince = 0;

enum { VIA_PANEL, VIA_GW };                              // where an event came from
static const char* const VIA_NAME[2] = {"panel", "gateway"};

// Declared before the first function: the Arduino IDE generates prototypes above this point.
struct PanelEntry { bool used; uint8_t node; uint8_t st; char text[40]; };
struct Btn { uint8_t pin; const char* act; uint16_t holdMs; bool down; bool fired; unsigned long since, upSince; };
struct AlmTrk { bool used; uint32_t idx; uint32_t startMs; float val; };          // alarm currently running
#define NU_HIST 16
#define PEND_SLOTS 16
struct Cand { bool used, low; uint32_t idx, t0, tDone; uint8_t n; FireMsg m; };  // spike reading waiting for the panel's decision
struct Nuis { bool used; uint8_t node, loop; char kind; uint16_t num; uint8_t n; uint16_t dur; float peak; uint32_t t[NU_HIST]; };
// compact priority record: 1 byte states + packed 6-byte timestamp, JSON is rebuilt when sent
struct PrioRec {
  bool used;
  uint8_t st, prev, node, loop, via;
  char kind;
  uint16_t num;
  int16_t zone;
  uint8_t ts[6];                 // yy mo dd hh mi ss (panel time)
  bool hasVal;
  float value;
  uint32_t seq;                  // order of arrival
  uint32_t qms;                  // millis() when queued (age is reported when sent)
  char dev[14];
  char text[40];
};

// ---------------- display / health state ----------------
static Adafruit_SSD1306 oled(128, 64, &SPI, OLED_DC, OLED_RES, OLED_CS);
static bool oledOk = false;
static uint16_t nodeCnt[FP_MAX_NODES][ST_COUNT];         // active points per panel and state
static unsigned long lastPoll[FP_MAX_NODES];             // millis() of the last POLL line
static bool polled[FP_MAX_NODES];
static bool commsLost[FP_MAX_NODES];
static bool alarmUnacked = false;
static char lastEv1[24] = "waiting for panel", lastEv2[24] = "";
static char lastTs[20] = "2000-01-01T00:00:00";          // newest panel timestamp (used for gateway events)

static uint16_t total(uint8_t st) {
  uint16_t s = 0;
  for (int i = 0; i < FP_MAX_NODES; i++) s += nodeCnt[i][st];
  return s;
}

// ---------------- TCP link with store-and-forward ----------------
#define Q_LEN 40
#define Q_SZ 1024
static char q[Q_LEN][Q_SZ];
static uint8_t qh = 0, qn = 0;
static uint32_t dropped = 0;
static WiFiClient tcp;

static void emit(const char* json) {
  if (qn == Q_LEN) { qh = (qh + 1) % Q_LEN; qn--; dropped++; }     // drop oldest
  strlcpy(q[(qh + qn) % Q_LEN], json, Q_SZ);
  qn++;
}

// ---------------- priority queue (state changes) ----------------
#define PQ_LEN 200
static const uint8_t PQ_RANK[ST_COUNT] = {1, 3, 2, 0};   // keep-rank by state: NORMAL, ALARM, TROUBLE, SUPERVISORY
static PrioRec pq[PQ_LEN];
static uint32_t pqSeq = 0, pqDropped = 0;

static uint16_t pqCount() {
  uint16_t c = 0;
  for (auto& e : pq) if (e.used) c++;
  return c;
}

static void pqPush(const FireMsg& m, uint8_t st, uint8_t prev, uint8_t via) {
  PrioRec* r = nullptr;
  for (auto& e : pq) if (!e.used) { r = &e; break; }
  if (!r) {                                                // full: evict least important, then oldest
    r = &pq[0];
    for (auto& e : pq)
      if (PQ_RANK[e.st] < PQ_RANK[r->st] || (PQ_RANK[e.st] == PQ_RANK[r->st] && (int32_t)(e.seq - r->seq) < 0)) r = &e;
    pqDropped++;
  }
  memset(r, 0, sizeof *r);
  r->used = true; r->st = st; r->prev = prev; r->node = m.node; r->loop = m.loop; r->via = via;
  r->kind = m.kind; r->num = m.num; r->zone = (int16_t)m.zone;
  r->hasVal = m.hasValue; r->value = m.value;
  r->seq = ++pqSeq; r->qms = millis();
  strlcpy(r->dev, m.dev, sizeof r->dev);
  strlcpy(r->text, m.text, sizeof r->text);
  int Y = 0, Mo = 0, D = 0, H = 0, Mi = 0, S = 0;
  sscanf(m.ts, "%d-%d-%dT%d:%d:%d", &Y, &Mo, &D, &H, &Mi, &S);
  r->ts[0] = (uint8_t)(Y - 2000); r->ts[1] = Mo; r->ts[2] = D; r->ts[3] = H; r->ts[4] = Mi; r->ts[5] = S;
}

// rebuilds the full "@ {json}\n" line of a record
static int pqJson(const PrioRec& r, char* j, size_t sz) {
  char addr[12], zone[8], val[16];
  if (r.loop) snprintf(addr, sizeof addr, "N%02d%s%02d%c%03d", r.node, "L", r.loop, r.kind, r.num);
  else snprintf(addr, sizeof addr, "N%02d", r.node);
  if (r.zone >= 0) snprintf(zone, sizeof zone, "%d", r.zone); else strcpy(zone, "null");
  if (r.hasVal) snprintf(val, sizeof val, "%.1f", r.value); else strcpy(val, "null");
  return snprintf(j, sz,
           "@ {\"panel_ts\":\"20%02d-%02d-%02dT%02d:%02d:%02d\",\"type\":\"%s\",\"node\":%d,\"addr\":\"%s\",\"zone\":%s,"
           "\"device\":\"%s\",\"state\":\"%s\",\"prev\":\"%s\",\"value\":%s,\"text\":\"%s\","
           "\"via\":\"%s\",\"age_s\":%lu}\n",
           r.ts[0], r.ts[1], r.ts[2], r.ts[3], r.ts[4], r.ts[5], r.loop ? "point" : "panel", r.node, addr, zone,
           r.dev, FP_ST_NAME[r.st], FP_ST_NAME[r.prev], val, r.text,
           VIA_NAME[r.via < 2 ? r.via : 0], (unsigned long)((millis() - r.qms) / 1000));
}

static bool outReady() { return serialMode || tcp.connected(); }
static bool outWrite(const char* p, size_t n) {
  if (serialMode) return Serial.write((const uint8_t*)p, n) == n;
  return tcp.write((const uint8_t*)p, n) == n;
}

static void flushQ() {
  int budget = serialMode ? 3 : 1000;                      // USB is slow: a few lines per pass
  while (outReady() && budget-- > 0) {                     // priority queue first, oldest first
    PrioRec* r = nullptr;
    for (auto& e : pq) if (e.used && (!r || (int32_t)(e.seq - r->seq) < 0)) r = &e;
    if (!r) break;
    char j[Q_SZ];
    int n = pqJson(*r, j, sizeof j);
    if (n <= 0 || n >= (int)sizeof j || !outWrite(j, n)) break;
    r->used = false;                                       // deleted once sent
  }
  while (qn && outReady() && budget-- > 0) {
    char j[Q_SZ + 4];
    int n = snprintf(j, sizeof j, "@ %s\n", q[qh]);
    if (n <= 0 || n >= (int)sizeof j || !outWrite(j, n)) break;
    qh = (qh + 1) % Q_LEN; qn--;
  }
}

// ---------------- state table (change detection) ----------------
#define PTS_PER_NODE (FP_LOOPS * (FP_DET + FP_MOD))
static uint8_t pt[FP_MAX_NODES * PTS_PER_NODE];            // one state per point
static PanelEntry pl[16];                                  // panel-level troubles reported by the panel (AC fail...)

static inline uint32_t ptIndex(const FireMsg& m) {
  return ((uint32_t)(m.node - 1) * FP_LOOPS + (m.loop - 1)) * (FP_DET + FP_MOD) +
         (m.kind == 'M' ? FP_DET : 0) + (m.num - 1);
}
static PanelEntry* plFind(uint8_t node, const char* text) {
  for (auto& e : pl) if (e.used && e.node == node && !strcmp(e.text, text)) return &e;
  return nullptr;
}
static PanelEntry* plAlloc() {
  for (auto& e : pl) if (!e.used) return &e;
  return &pl[0];
}

static void onState(const FireMsg& m, uint8_t via);

// ---------------- spike tickets ----------------
#define TRK_SLOTS 32
#define NU_SLOTS 24
static AlmTrk trk[TRK_SLOTS];
static Nuis nu[NU_SLOTS];
static unsigned long lastResetMs[FP_MAX_NODES];
static bool resetSeen[FP_MAX_NODES];
static uint32_t ticketNo = 0;

static void markReset(int node) {                          // node 0 = all
  for (int i = 0; i < FP_MAX_NODES; i++)
    if (node == 0 || node == i + 1) { lastResetMs[i] = millis(); resetSeen[i] = true; }
}
static bool resetSince(uint8_t node, uint32_t startMs) {
  return resetSeen[node - 1] && (long)(lastResetMs[node - 1] - startMs) >= 0;
}

static void trkStart(uint32_t idx, float val) {
  AlmTrk* s = nullptr;
  for (auto& e : trk) if (e.used && e.idx == idx) { s = &e; break; }
  if (!s) for (auto& e : trk) if (!e.used) { s = &e; break; }
  if (!s) { s = &trk[0]; for (auto& e : trk) if ((long)(e.startMs - s->startMs) < 0) s = &e; }   // oldest
  s->used = true; s->idx = idx; s->startMs = millis(); s->val = val;
}
static bool trkTake(uint32_t idx, AlmTrk& out) {
  for (auto& e : trk) if (e.used && e.idx == idx) { out = e; e.used = false; return true; }
  return false;
}

static void nuPrune(Nuis& e, unsigned long now) {
  uint8_t k = 0;
  while (k < e.n && (now - e.t[k]) > SPIKE_WINDOW_MS) k++;
  if (k) { memmove(e.t, e.t + k, (e.n - k) * sizeof(uint32_t)); e.n -= k; }
}

// a spike the panel did not confirm (or an alarm that cleared by itself): issue a ticket; nuisance = over the limit
static void spikeSeen(const FireMsg& m, float peak, unsigned long dur) {
  unsigned long now = millis();
  Nuis* e = nullptr;
  for (auto& x : nu) if (x.used && x.node == m.node && x.loop == m.loop && x.kind == m.kind && x.num == m.num) { e = &x; break; }
  if (!e) {
    for (auto& x : nu) if (!x.used) { e = &x; break; }
    if (!e) { e = &nu[0]; for (auto& x : nu) if (x.n < e->n) e = &x; }       // evict the least busy one
    memset(e, 0, sizeof *e);
    e->used = true; e->node = m.node; e->loop = m.loop; e->kind = m.kind; e->num = m.num;
  }
  nuPrune(*e, now);
  if (e->n == NU_HIST) { memmove(e->t, e->t + 1, (NU_HIST - 1) * sizeof(uint32_t)); e->n--; }
  e->t[e->n++] = now;
  e->peak = peak; e->dur = (uint16_t)((dur + 500) / 1000);
  bool trouble = e->n > SPIKE_LIMIT;

  char j[Q_SZ];
  snprintf(j, sizeof j,
           "{\"panel_ts\":\"%s\",\"type\":\"ticket\",\"ticket_id\":%lu,\"kind\":\"SPIKE\",\"node\":%d,\"addr\":\"%s\","
           "\"zone\":%d,\"device\":\"%s\",\"peak\":%.1f,\"duration_s\":%lu,\"count\":%d,\"limit\":%d,"
           "\"window_s\":%lu,\"nuisance\":%s}",
           m.ts, (unsigned long)++ticketNo, m.node, m.addr, m.zone, m.dev, peak, (dur + 500) / 1000,
           e->n, SPIKE_LIMIT, (unsigned long)(SPIKE_WINDOW_MS / 1000), trouble ? "true" : "false");
  emit(j);
  snprintf(lastEv1, sizeof lastEv1, "TICKET #%lu SPIKE", (unsigned long)ticketNo);
  snprintf(lastEv2, sizeof lastEv2, "%s %.0f x%d", m.addr, peak, e->n);

}

// every few seconds: forget tickets that left the window
static void nuisanceMaintain() {
  static unsigned long next = 0;
  unsigned long t = millis();
  if ((long)(t - next) < 0) return;
  next = t + 10000;
  for (auto& e : nu) {
    if (!e.used) continue;
    nuPrune(e, t);
    if (!e.n) e.used = false;
  }
}

// ---------------- spike watch ----------------
// The ESP32 never holds or creates an alarm. A reading at/over the alarm level starts a watch; the panel's own
// ALARM (or any other state line for the point) ends it. If the panel does not alarm, the spike is a ticket.
static Cand cand[PEND_SLOTS];

static float alarmLevel(const char* dev) { return strcmp(dev, "HEAT") ? SMOKE_ALARM_OBSC : HEAT_ALARM_C; }
static Cand* candFind(uint32_t idx) {
  for (auto& c : cand) if (c.used && c.idx == idx) return &c;
  return nullptr;
}
static void candDrop(uint32_t idx) { Cand* c = candFind(idx); if (c) c->used = false; }

static void candTicket(Cand& c) {                          // the panel did not alarm: sensor fault ticket
  c.used = false;
  snprintf(lastEv1, sizeof lastEv1, "SENSOR FAULT");
  snprintf(lastEv2, sizeof lastEv2, "%s %.0f", c.m.addr, c.m.hasValue ? c.m.value : 0.0f);
  spikeSeen(c.m, c.m.hasValue ? c.m.value : 0, millis() - c.t0);
}

// Send smoke readings to the server's fire model. Live only, never queued: a reading replayed after an outage would
// look fresh. Sends values from READING_FWD_OBSC up, then the first lower one so the server drops the old value.
#define READING_FWD_OBSC 1.75f
static uint8_t fwdHigh[(sizeof pt / sizeof pt[0] + 7) / 8];
static void forwardReading(const FireMsg& m, uint32_t idx) {
  if (!strcmp(m.dev, "HEAT") || !outReady()) return;
  uint8_t bit = 1 << (idx & 7);
  bool high = m.value >= READING_FWD_OBSC;
  if (!high && !(fwdHigh[idx >> 3] & bit)) return;
  char j[240];
  int n = snprintf(j, sizeof j, "@ {\"panel_ts\":\"%s\",\"type\":\"reading\",\"node\":%d,\"addr\":\"%s\",\"zone\":%d,\"device\":\"%s\",\"value\":%.2f}\n",
                   m.ts, m.node, m.addr, m.zone, m.dev, m.value);
  if (n <= 0 || n >= (int)sizeof j || !outWrite(j, n)) return;
  if (high) fwdHigh[idx >> 3] |= bit; else fwdHigh[idx >> 3] &= ~bit;
}

static void onReading(const FireMsg& m) {
  if (!m.loop || m.kind != 'D' || !m.hasValue) return;
  uint32_t idx = ptIndex(m);
  forwardReading(m, idx);
  float level = alarmLevel(m.dev);
  Cand* c = candFind(idx);
  if (!c) {
    if (m.value < level || pt[idx] == ST_ALARM) return;    // normal reading: nothing to watch
    for (auto& e : cand) if (!e.used) { c = &e; break; }
    if (!c) return;
    memset(c, 0, sizeof *c);
    c->used = true; c->idx = idx; c->t0 = millis(); c->n = 1; c->m = m;
    snprintf(lastEv1, sizeof lastEv1, "WATCHING %s", m.addr);
    snprintf(lastEv2, sizeof lastEv2, "%s %s", m.dev, m.text);
    return;
  }
  c->n++;
  if (m.value < level) { candTicket(*c); return; }         // dropped back: the panel will not alarm
  if (c->n > VERIFY_READINGS && !c->tDone) c->tDone = millis() ? millis() : 1;   // all readings seen: panel decides now
  else snprintf(lastEv2, sizeof lastEv2, "reading %u still over", c->n);
}

static void verifyMaintain() {                             // the panel stayed silent: ticket
  unsigned long t = millis();
  for (auto& c : cand)
    if (c.used && ((c.tDone && (t - c.tDone) > VERIFY_GRACE_MS) || (t - c.t0) > VERIFY_TIMEOUT_MS)) candTicket(c);
}

// ---------------- panel events -> priority queue (sent at once on change) ----------------
static void onState(const FireMsg& m, uint8_t via) {
  uint8_t newSt = (uint8_t)fp_state_of(m.ev), prev = ST_NORMAL;
  uint8_t* cell = nullptr;
  PanelEntry* pe = nullptr;
  if (m.loop) { cell = &pt[ptIndex(m)]; prev = *cell; }
  else { pe = plFind(m.node, m.text); if (pe) prev = pe->st; }
  if (prev == newSt) return;                               // publish on change only

  uint16_t* nc = nodeCnt[m.node - 1];
  if (prev != ST_NORMAL && nc[prev]) nc[prev]--;
  if (newSt != ST_NORMAL) nc[newSt]++;
  if (newSt == ST_ALARM) alarmUnacked = true;
  snprintf(lastEv1, sizeof lastEv1, "%s %s", FP_ST_NAME[newSt], m.addr);
  snprintf(lastEv2, sizeof lastEv2, "%s %s", m.dev, m.text);

  // spike watch: an alarm that goes back to normal within a few seconds without a RESET
  bool spike = false;
  float peak = 0;
  unsigned long dur = 0;
  if (m.loop) {
    uint32_t idx = ptIndex(m);
    if (newSt == ST_ALARM) trkStart(idx, m.hasValue ? m.value : 0);
    else if (prev == ST_ALARM) {
      AlmTrk a;
      if (trkTake(idx, a) && newSt == ST_NORMAL) {
        dur = millis() - a.startMs;
        peak = a.val;
        spike = dur <= SPIKE_MAX_MS && !resetSince(m.node, a.startMs);
      }
    }
  }

  if (cell) *cell = newSt;
  else if (newSt == ST_NORMAL) { if (pe) pe->used = false; }
  else {
    if (!pe) pe = plAlloc();
    pe->used = true; pe->node = m.node; pe->st = newSt;
    strlcpy(pe->text, m.text, sizeof pe->text);
  }
  pqPush(m, newSt, prev, via);
  if (spike) spikeSeen(m, peak, dur);                      // after the state is stored
}

static void emitPanelLink(int node, bool up) {
  char j[80];
  snprintf(j, sizeof j, "{\"type\":\"panel_link\",\"node\":%d,\"up\":%s}", node, up ? "true" : "false");
  emit(j);
}

static void onMsg(const FireMsg& m, uint8_t via) {
  strlcpy(lastTs, m.ts, sizeof lastTs);
  if (!linkUp) { linkUp = true; emit("{\"type\":\"link\",\"state\":\"up\"}"); }
  if (m.ev == EV_POLL) {                                   // "all points still answer"
    if (!polled[m.node - 1]) emitPanelLink(m.node, true);   // first answer from this panel
    lastPoll[m.node - 1] = millis();
    polled[m.node - 1] = true;
  } else if (fp_is_operator(m.ev)) {
    if (m.ev == EV_ACK) alarmUnacked = false;
    if (m.ev == EV_RESET) markReset(m.node);
    snprintf(lastEv1, sizeof lastEv1, "%s N%02u", FP_EV_NAME[m.ev], m.node);
    lastEv2[0] = 0;
    char j[160];
    snprintf(j, sizeof j, "{\"panel_ts\":\"%s\",\"type\":\"operator\",\"action\":\"%s\",\"node\":%u}",
             m.ts, FP_EV_NAME[m.ev], m.node);
    emit(j);
  } else if (m.ev == EV_READING) onReading(m);
  else if (fp_state_of(m.ev) >= 0) { if (m.loop) candDrop(ptIndex(m)); onState(m, via); }   // the panel decided
}

// ---------------- commands (dashboard or buttons); node 0 = all panels ----------------
static void sendPanelCmd(const char* act, int node) {
  char b[40];
#ifdef PANEL_UART
  snprintf(b, sizeof b, "CMD %s N%02d\r\n", act, node);
#else
  snprintf(b, sizeof b, "> %s N%02d\n", act, node);
#endif
  PANEL_PORT.print(b);
}

static void runCommand(const char* act, int node) {
#ifdef PANEL_UART
  if (node == 0) { for (int n = 1; n <= FP_MAX_NODES; n++) sendPanelCmd(act, n); }
  else sendPanelCmd(act, node);
#else
  sendPanelCmd(act, node);                                 // simulator understands N00 = all
#endif
  if (!strcmp(act, "RESET")) markReset(node);              // RESET clears alarms on purpose: not a spike
  if (!strcmp(act, "ACK")) alarmUnacked = false;           // local ack, works even when the panel link is down
  char j[120];
  snprintf(j, sizeof j, "{\"type\":\"cmd\",\"action\":\"%s\",\"node\":%d,\"ok\":true}", act, node);
  emit(j);
}

static void onCommand(const char* s) {
  char act[10] = "";
  int node = -1;
  int k = sscanf(s, "%9s %d", act, &node);
  if (k == 2 && !strcmp(act, "PC")) return;                // presence ping from the PC relay
  if (k == 2 && !strcmp(act, "NET")) {                     // test: "!NET 0" = Wi-Fi/server off, "!NET 1" = on
    netOff = (node == 0);
    if (netOff) tcp.stop();
    DBG("network %s", netOff ? "forced off" : "on");
    return;
  }
  bool ok = k == 2 && node >= 0 && node <= FP_MAX_NODES &&
            (!strcmp(act, "ACK") || !strcmp(act, "SILENCE") || !strcmp(act, "RESET"));
  if (ok) runCommand(act, node);
  else {
    char j[120];
    snprintf(j, sizeof j, "{\"type\":\"cmd\",\"action\":\"?\",\"node\":%d,\"ok\":false}", node);
    emit(j);
  }
}

static void readTcp() {
  static char b[32];
  static int n = 0;
  int budget = 256;
  while (tcp.connected() && tcp.available() && budget-- > 0) {
    char c = (char)tcp.read();
    if (c == '\n' || c == '\r') {
      if (n > 1 && b[0] == '!') { b[n] = 0; onCommand(b + 1); }
      n = 0;
    } else if (n < 31) b[n++] = c;
    else n = 0;
  }
}

// ---------------- physical buttons: ACK / SILENCE / RESET for ALL panels ----------------
static Btn btns[3] = {
  {BTN_ACK,     "ACK",     0,             false, false, 0, 0},
  {BTN_SILENCE, "SILENCE", 0,             false, false, 0, 0},
  {BTN_RESET,   "RESET",   RESET_HOLD_MS, false, false, 0, 0},
};

static void pollButtons() {
  unsigned long t = millis();
  for (auto& b : btns) {
    if (digitalRead(b.pin) == LOW) {                       // pressed
      b.upSince = 0;
      if (!b.down) { b.down = true; b.fired = false; b.since = t; }
      else if (!b.fired && t - b.since >= (b.holdMs ? b.holdMs : 40)) {   // 40 ms debounce
        b.fired = true;
        snprintf(lastEv1, sizeof lastEv1, "BTN %s ALL", b.act);
        lastEv2[0] = 0;
        DBG("button %s -> all panels", b.act);
        runCommand(b.act, 0);
      }
    } else if (b.down) {                                   // released (debounced)
      if (!b.upSince) b.upSince = t;
      if (t - b.upSince >= 40) { b.down = false; b.upSince = 0; }
    }
  }
}

static void maintainLink() {
  static unsigned long last = 0, wifiSince = 0;
  if (netOff || tcp.connected() || millis() - last < 3000) return;
  last = millis();
  if (WiFi.status() != WL_CONNECTED) {
    if (!wifiSince) wifiSince = millis();
    DBG("waiting for Wi-Fi (status %d)", (int)WiFi.status());
    if (millis() - wifiSince > 15000) {
      DBG("retrying Wi-Fi join to %s", WIFI_SSID);
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      wifiSince = millis();
    }
    return;
  }
  wifiSince = 0;
  DBG("connecting to %s:%d", SERVER_HOST, SERVER_PORT);
  if (tcp.connect(SERVER_HOST, SERVER_PORT, 2000)) {
    tcp.setNoDelay(true);
    tcp.print("@ {\"type\":\"hello\",\"id\":\"" GATEWAY_ID "\",\"token\":\"" GATEWAY_TOKEN "\"}\n");
    DBG("server connected, queued=%u prio=%u", qn, pqCount());
  }
}

// ---------------- panel input ----------------
// USB bytes are panel data in simulator mode; with PANEL_UART they are ignored.
static void readUsb() {
  static bool atStart = true, inCmd = false;               // a line starting with '!' is a command from the PC relay
  static char cb[32];
  static int cn = 0;
  int budget = 1024;
  while (Serial.available() && budget-- > 0) {
    char c = (char)Serial.read();
    lastUsbRx = millis();
    bool eol = (c == '\r' || c == '\n');
    if (inCmd) {
      if (eol) { cb[cn] = 0; if (cn > 0) onCommand(cb); inCmd = false; cn = 0; atStart = true; }
      else if (cn < 31) cb[cn++] = c;
      else { inCmd = false; cn = 0; }
      continue;
    }
    if (atStart && c == '!') { inCmd = true; cn = 0; atStart = false; continue; }
    atStart = eol;
#ifndef PANEL_UART
    FireMsg m;
    if (lineAsm.feed(c, m)) onMsg(m, VIA_PANEL);
#endif
  }
}

static void readPanelUart() {
#ifdef PANEL_UART
  int budget = 1024;
  while (Serial1.available() && budget-- > 0) {
    FireMsg m;
    if (lineAsm.feed((char)Serial1.read(), m)) onMsg(m, VIA_PANEL);
  }
#endif
}

// server link: Wi-Fi/TCP normally; temporary serial (through the PC relay) when TCP has been down for a while
static void updateRoute() {
  unsigned long t = millis();
  if (tcp.connected()) {
    tcpDownSince = 0;
    if (serialMode) { serialMode = false; emit("{\"type\":\"route\",\"path\":\"wifi\"}"); DBG("route: wifi"); }
    return;
  }
  if (!tcpDownSince) tcpDownSince = t ? t : 1;
  bool usbAlive = lastUsbRx && (t - lastUsbRx) < USB_ALIVE_MS;
  bool want = usbAlive && (t - tcpDownSince) >= SERIAL_SHIFT_MS;
  if (want && !serialMode) { serialMode = true; emit("{\"type\":\"route\",\"path\":\"serial\"}"); DBG("route: temporary serial"); }
  else if (!want && serialMode && !usbAlive) { serialMode = false; DBG("route: serial lost"); }
}

// panel not answering its status check (POLL): panel_link event (offline / online), shown on OLED + website
static void checkComms() {
  static unsigned long next = 0;
  unsigned long t = millis();
  if ((long)(t - next) < 0) return;
  next = t + 1000;
  for (int i = 0; i < FP_MAX_NODES; i++) {
    if (!polled[i]) continue;
    bool stale = (t - lastPoll[i]) > POLL_STALE_MS;
    if (stale != commsLost[i]) {
      commsLost[i] = stale;
      emitPanelLink(i + 1, !stale);
    }
  }
}

// every 30 s: ONE poll/status report with everything the gateway knows
static void publishStatus() {
  char j[Q_SZ];
  int n = snprintf(j, sizeof j,
           "{\"type\":\"status\",\"path\":\"%s\",\"wifi_rssi\":%d,\"queue\":%u,\"pq\":%u,\"pq_drop\":%lu,\"dropped\":%lu,"
           "\"link_up\":%s,\"lines_ok\":%lu,\"bad_lines\":%lu,\"oversize\":%lu,\"uptime_s\":%lu,\"nodes\":[",
           serialMode ? "serial" : "wifi", WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0, qn, pqCount(),
           (unsigned long)pqDropped, (unsigned long)dropped, linkUp ? "true" : "false",
           (unsigned long)lineAsm.linesOk, (unsigned long)lineAsm.badLines,
           (unsigned long)lineAsm.oversize, millis() / 1000);
  for (int i = 0; i < FP_MAX_NODES; i++) {
    long age = polled[i] ? (long)((millis() - lastPoll[i]) / 1000) : -1;
    int up = !polled[i] ? -1 : (commsLost[i] ? 0 : 1);
    n += snprintf(j + n, sizeof j - n, "%s{\"n\":%d,\"age\":%ld,\"up\":%d,\"a\":%u,\"t\":%u,\"s\":%u}",
                  i ? "," : "", i + 1, age, up, nodeCnt[i][ST_ALARM], nodeCnt[i][ST_TROUBLE], nodeCnt[i][ST_SUPERVISORY]);
  }
  // ticket summary: the sensors with the most spike tickets inside the window (server merges it with its own count)
  n += snprintf(j + n, sizeof j - n, "],\"tickets\":%lu,\"tk\":[", (unsigned long)ticketNo);
  bool used[NU_SLOTS] = {};
  for (int k = 0; k < 8; k++) {
    int best = -1;
    for (int i = 0; i < NU_SLOTS; i++)
      if (nu[i].used && !used[i] && nu[i].n && (best < 0 || nu[i].n > nu[best].n)) best = i;
    if (best < 0 || n > (int)sizeof j - 140) break;
    used[best] = true;
    const Nuis& e = nu[best];
    n += snprintf(j + n, sizeof j - n, "%s{\"a\":\"N%02d%s%02d%c%03d\",\"c\":%u,\"p\":%.1f,\"d\":%u}",
                  k ? "," : "", e.node, "L", e.loop, e.kind, e.num, e.n, e.peak, e.dur);
  }
  snprintf(j + n, sizeof j - n, "]}");
  emit(j);
}

// "# hb <ip> <path>" every 5 s on USB: tells the PC relay the board is alive and whether it is on wifi or serial
static void heartbeat() {
  static unsigned long next = 0;
  unsigned long t = millis();
  if ((long)(t - next) < 0) return;
  next = t + 5000;
  DBG("hb %s %s", WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "-", serialMode ? "serial" : "wifi");
}

// ---------------- OLED (simple) ----------------
static void drawOled() {
  static unsigned long next = 0;
  unsigned long t = millis();
  if (!oledOk || (long)(t - next) < 0) return;
  next = t + 250;
  if (total(ST_ALARM) == 0) alarmUnacked = false;
  bool wifi = WiFi.status() == WL_CONNECTED;

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  if (alarmUnacked && (t / 500) % 2 == 0) {                // flashing banner until ACK
    oled.fillRect(0, 0, 128, 10, SSD1306_WHITE);
    oled.setTextColor(SSD1306_BLACK);
    oled.setCursor(25, 1);
    oled.print("** ALARM **");
    oled.setTextColor(SSD1306_WHITE);
  } else {
    oled.setCursor(0, 1);
    char rs[12];
    if (serialMode) strcpy(rs, "SERIAL"); else if (wifi) snprintf(rs, sizeof rs, "%ddBm", WiFi.RSSI()); else rs[0] = 0;
    oled.printf("W:%s S:%s %s", wifi ? "OK" : "--", tcp.connected() ? "OK" : (serialMode ? "USB" : "--"), rs);
  }
  oled.setCursor(0, 14);
  oled.printf("ALM:%u TRB:%u SUP:%u", total(ST_ALARM), total(ST_TROUBLE), total(ST_SUPERVISORY));

  char pb[32], lost[16] = "";
  int n = snprintf(pb, sizeof pb, "Poll"), nl = 0;
  bool any = false;
  for (int i = 0; i < FP_MAX_NODES; i++) {
    if (!polled[i]) continue;
    any = true;
    bool ok = (t - lastPoll[i] < POLL_STALE_MS);
    n += snprintf(pb + n, sizeof pb - n, " %d%s", i + 1, ok ? "ok" : "NO");
    if (!ok) nl += snprintf(lost + nl, sizeof lost - nl, "%s%d", nl ? "," : "", i + 1);
  }
  if (!any) snprintf(pb + n, sizeof pb - n, " waiting");
  if (nl && (t / 500) % 2 == 0) {                          // panel connection issue: flashing bar
    oled.fillRect(0, 24, 128, 10, SSD1306_WHITE);
    oled.setTextColor(SSD1306_BLACK);
    oled.setCursor(2, 26);
    oled.printf("PANEL %s OFFLINE", lost);
    oled.setTextColor(SSD1306_WHITE);
  } else {
    oled.setCursor(0, 26);
    oled.print(pb);
  }

  oled.drawFastHLine(0, 37, 128, SSD1306_WHITE);
  oled.setCursor(0, 41);
  oled.print(lastEv1);
  oled.setCursor(0, 51);
  oled.print(lastEv2);
  oled.display();
}

void setup() {
  Serial.setRxBufferSize(4096);
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  pinMode(BTN_ACK, INPUT_PULLUP);
  pinMode(BTN_SILENCE, INPUT_PULLUP);
  pinMode(BTN_RESET, INPUT_PULLUP);
#ifdef PANEL_UART
  Serial1.setRxBufferSize(2048);
  Serial1.begin(PANEL_BAUD, SERIAL_8N1, D7, D6);
#endif
  SPI.begin(OLED_SCK, -1, OLED_MOSI, OLED_CS);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0, true, false);
  if (oledOk) {
    oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(0, 0); oled.print("Fire gateway"); oled.setCursor(0, 12); oled.print("Starting...");
    oled.display();
  } else DBG("OLED init failed (check SPI wiring)");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  delay(500);
  DBG("fire gateway starting");
}

void loop() {
  static unsigned long nextStatus = 5000;                  // first report after 5 s, then every 30 s
  readUsb();
  readPanelUart();
  maintainLink();
  readTcp();
  pollButtons();
  checkComms();
  verifyMaintain();
  nuisanceMaintain();
  updateRoute();
  flushQ();
  drawOled();
  heartbeat();
  unsigned long t = millis();
  if ((long)(t - nextStatus) >= 0) { nextStatus = t + STATUS_EVERY_MS; publishStatus(); }
  delay(1);
}
