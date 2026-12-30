// ===== SENTINEL CONTROL PANEL UI (portrait 320x480) =====
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <TFT_eSPI.h>
#include <math.h>

// ---------- types (kept above every function on purpose) ----------
enum FlightMode   : uint8_t { FM_STANDBY, FM_MANUAL, FM_AUTO, FM_DEMO };
enum FlightAction : uint8_t { FA_NONE, FA_LAND, FA_RTH };
enum UiPage       : uint8_t { PG_HOME, PG_FUNC, PG_JOY };
enum BtnId        : uint8_t { B_HOME, B_RTH, B_FUNC, B_LAND, B_MANUAL, B_ENTER };
enum FuncId       : uint8_t { FN_AUTO, FN_DEMO, FN_STANDBY, FN_JOY, FN_COUNT };
enum FieldId : uint8_t {
  F_LINK, F_MSG, F_RSSI,
  F_HOME_MODE, F_HOME_ACT, F_HOME_BAT, F_HOME_ALT, F_HOME_DIST, F_HOME_SATS, F_HOME_FIRE, F_HOME_FIRESUB,
  F_FN_D0, F_FN_D1, F_JOY_J1, F_JOY_J2, F_THR,
  F_COUNT
};
struct Field { char txt[48]; uint16_t col; };
struct Deb { uint8_t pin; bool raw; bool down; bool evt; uint32_t t; uint32_t downAt; uint16_t ms; };
struct AxisNav { int center; int8_t dir; uint32_t nextT; };
struct StickDraw { int px; int py; };
// Real drone data goes in here later. NAN = "not available" and is drawn as "--".
struct Telemetry {
  bool link = false;
  uint16_t thr = 1000;
  float battPct = NAN, alt = NAN, dist = NAN, sats = NAN, cam = NAN, therm = NAN;
};

// ---------- hardware / settings ----------
TFT_eSPI tft = TFT_eSPI();
const uint8_t SCREEN_ROTATION = 0;   // portrait. If the UI is upside down, use 2
// tray order: HOME, RTH, FUNCTIONS, LAND, MANUAL, ENTER  (reorder to match your physical buttons)
const uint8_t BTN_PIN[6] = {27, 13, 14, 17, 36, 39};
const bool NEED_TWO_PRESS[6] = {true, true, true, true, true, false};   // set MANUAL to false for a one-press takeover
const int J1X = 32, J1Y = 33, J2X = 34, J2Y = 35;   // joystick clicks (D25/D26) are ignored on purpose
const int ARM_PIN = 21;                              // toggle switch: D21 <-> GND, ON = armed
const bool J1_INVERT_X = false, J1_INVERT_Y = false;
const bool J2_INVERT_X = true,  J2_INVERT_Y = true;  // J2 is wired inverted

// Joy 1 has little travel in the case: lower = more sensitive
const int J1_TRIGGER = 300;   // how far from center counts as a move
const int J1_RELEASE = 120;   // must return inside this before the next move
const float J1_GAIN = 4.0f;   // stretches the Joy Input Test display only

// ---------- look ----------
#define C565(r,g,b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
const uint16_t C_BG = C565(8, 12, 20), C_PANEL = C565(20, 28, 44), C_PANEL2 = C565(40, 54, 80);
const uint16_t C_TEXT = C565(232, 238, 248), C_DIM = C565(122, 136, 162), C_ACCENT = C565(0, 200, 255);
const uint16_t C_GREEN = C565(0, 224, 120), C_YELLOW = C565(255, 204, 0), C_ORANGE = C565(255, 140, 0), C_RED = C565(255, 64, 64);
const uint16_t C_GREEN_D = C565(0, 128, 70), C_RED_D = C565(200, 30, 30);
const int SCR_W = 320, TOP_H = 30, BAN_Y = 34, BAN_H = 80, CONT_Y = 120, CONT_B = 384, MSG_Y = 388, TRAY_Y = 414;

const char* MODE_NAME[] = {"STANDBY", "MANUAL", "AUTONOMOUS", "DEMO"};
const char* ACT_NAME[] = {"No active command", "Auto landing", "Returning home"};
const char* BTN_NAME[6] = {"HOME", "RTH", "FUNCTIONS", "LAND", "MANUAL", "ENTER"};
const char* BTN_PROMPT[6] = {"HOME: press again to open", "RTH: press again to return home", "FUNCTIONS: press again to open",
                             "LAND: press again to land", "MANUAL: press again to take over", ""};
const char* FN_NAME[FN_COUNT] = {"AUTONOMOUS", "DEMO", "STANDBY", "JOY INPUT TEST"};
const char* FN_DESC[FN_COUNT][2] = {
  {"Waits for fire, arms + sprays,", "then disarms. Keep ARM ON."},
  {"Scripted demo flight.", "Needs the ARM switch ON."},
  {"Cancels all modes + actions.", "Drone idles."},
  {"Test sticks + buttons.", "Nothing is sent to the drone."}
};

// ---------- state ----------
uint8_t mode = FM_STANDBY, action = FA_NONE, page = PG_HOME, fnSel = 0;
bool pageChanged = true, armed = false, armLockout = false, armSwitchOn = false;
bool autoPending = false;   // AUTONOMOUS picked while the ARM switch is OFF: waiting for the switch
int8_t hlBtn = -1;
uint32_t hlUntil = 0, navLockUntil = 0, bootQuietUntil = 0;
char toastMsg[48]; uint16_t toastCol = C_TEXT; uint32_t toastUntil = 0;
Telemetry tel;
Field fld[F_COUNT];
uint8_t trayKey[6], fnKey[FN_COUNT], joyMask = 0;
Deb btn[6], armDeb;
AxisNav j1yN;
int j1xr, j1yr, j2xr, j2yr;
int j1xC = 2048, j2xC = 2048, j2yC = 2048;
StickDraw sd1, sd2;
int8_t homeManual = -1;   // which layout the HOME page row 258..318 is currently drawn in (-1 = unknown)
int thrFill = -1;

// ---------- drawing helpers ----------
void label(const char* s, int x, int y, uint8_t font, uint16_t fg, uint16_t bg, int pad, uint8_t datum, uint8_t sz) {
  tft.setTextSize(sz); tft.setTextDatum(datum); tft.setTextColor(fg, bg);
  tft.setTextPadding(pad); tft.drawString(s, x, y, font);
  tft.setTextPadding(0); tft.setTextSize(1);
}
void lbl(const char* s, int x, int y, uint8_t font, uint16_t fg, uint16_t bg) {
  label(s, x, y, font, fg, bg, 0, TL_DATUM, 1);
}
// redraws only when text or colour changed (no flicker)
void putText(uint8_t id, const char* s, int x, int y, int pad, uint8_t font, uint16_t fg, uint16_t bg, uint8_t datum, uint8_t sz) {
  Field& f = fld[id];
  if (f.col == fg && strncmp(f.txt, s, sizeof(f.txt) - 1) == 0) return;
  strncpy(f.txt, s, sizeof(f.txt) - 1); f.txt[sizeof(f.txt) - 1] = 0; f.col = fg;
  label(s, x, y, font, fg, bg, pad, datum, sz);
}
void putL(uint8_t id, const char* s, int x, int y, int pad, uint8_t font, uint16_t fg, uint16_t bg) {
  putText(id, s, x, y, pad, font, fg, bg, TL_DATUM, 1);
}
void card(int x, int y, int w, int h, const char* title) {
  tft.fillRoundRect(x, y, w, h, 8, C_PANEL);
  tft.drawRoundRect(x, y, w, h, 8, C_PANEL2);
  if (title) lbl(title, x + 10, y + 5, 2, C_DIM, C_PANEL);
}
void fnum(char* b, size_t n, float v, int dec) {
  if (isnan(v)) strncpy(b, "--", n); else snprintf(b, n, "%.*f", dec, v);
}
void invalidate() {   // forget what's drawn in the content area (top bar, banner, message strip, tray persist)
  memset(&fld[F_HOME_MODE], 0, sizeof(Field) * (F_COUNT - F_HOME_MODE));
  memset(fnKey, 0xFF, sizeof(fnKey));
  homeManual = -1; thrFill = -1;
}

// ---------- messages ----------
void toast(const char* m, uint16_t col, uint32_t ms) {
  strncpy(toastMsg, m, sizeof(toastMsg) - 1); toastMsg[sizeof(toastMsg) - 1] = 0;
  toastCol = col; toastUntil = millis() + ms;
}
#define TOAST(m, c) toast(m, c, 2500)
const char* hintFor() {
  if (page == PG_FUNC) return "J1 up/down: choose   ENTER: select";
  if (page == PG_JOY) return "Test only. Hold HOME 1.2s to exit";
  if (armed && mode == FM_MANUAL) return "J2: aim nozzle  Hold ENTER: spray";
  return "1st press highlights, 2nd press goes";
}
void updateMsg() {
  if (millis() < toastUntil) putL(F_MSG, toastMsg, 8, MSG_Y + 3, 304, 2, toastCol, C_PANEL);
  else if (hlBtn >= 0 && millis() < hlUntil) putL(F_MSG, BTN_PROMPT[hlBtn], 8, MSG_Y + 3, 304, 2, C_YELLOW, C_PANEL);
  else putL(F_MSG, hintFor(), 8, MSG_Y + 3, 304, 2, C_DIM, C_PANEL);
}

// ---------- input ----------
void debUpdate(Deb* d) {
  bool r = (digitalRead(d->pin) == LOW);
  if (r != d->raw) { d->raw = r; d->t = millis(); }
  if (millis() - d->t >= d->ms && d->down != d->raw) {
    d->down = d->raw;
    if (d->down) { d->evt = true; d->downAt = millis(); }
  }
}
int8_t navAxis(AxisNav* a, int raw, bool invert, bool repeat, int trig, int rel) {
  int d = raw - a->center; if (invert) d = -d;
  int8_t nd = a->dir;
  if (d > trig) nd = 1; else if (d < -trig) nd = -1; else if (abs(d) < rel) nd = 0;
  int8_t ev = 0;
  if (nd != a->dir) { a->dir = nd; if (nd != 0) { ev = nd; a->nextT = millis() + 450; } }
  else if (repeat && nd != 0 && millis() > a->nextT) { ev = nd; a->nextT = millis() + 250; }
  return ev;
}
int readAvg(int pin) { long s = 0; for (int i = 0; i < 4; i++) s += analogRead(pin); return s / 4; }
void readSticks() { j1xr = readAvg(J1X); j1yr = readAvg(J1Y); j2xr = readAvg(J2X); j2yr = readAvg(J2Y); }
void calibrateSticks() {
  long a = 0, b = 0, c = 0, d = 0;
  for (int i = 0; i < 32; i++) { a += readAvg(J1X); b += readAvg(J1Y); c += readAvg(J2X); d += readAvg(J2Y); delay(6); }
  int cx = a / 32, cy = b / 32, c2x = c / 32, c2y = d / 32;
  if (abs(cx - 2048) > 700) cx = 2048;
  if (abs(cy - 2048) > 700) cy = 2048;
  if (abs(c2x - 2048) > 700) c2x = 2048;
  if (abs(c2y - 2048) > 700) c2y = 2048;
  j1xC = cx; j1yN.center = cy; j2xC = c2x; j2yC = c2y;
}

// ---------- control logic ----------
// ---------- drone link (ESP-NOW) ----------
// The drone replies with a small heartbeat; that is what drives LINK OK, RSSI and the signal bars.
// Stick data is only sent when armed && mode == FM_MANUAL && page == PG_HOME (otherwise sticks read centred).
uint8_t DRONE_MAC[] = {0xB4, 0xBF, 0xE9, 0xE6, 0xC4, 0x04};

struct __attribute__((packed)) PanelPacket {   // panel -> drone (must match drone sketch)
  int16_t roll, pitch, thr, yaw;               // 1000..2000, 1500 = centre
  uint8_t armReq, mode, action;                // mode = FlightMode, action = FlightAction
};
struct __attribute__((packed)) DroneTelem { uint8_t armed; uint8_t flags; uint16_t thr; };   // drone -> panel (thr = throttle the drone is sending, 1000..2000)

volatile uint32_t lastTelemMs = 0;
volatile int8_t   lastRssi = -100;
volatile uint16_t rxThr = 1000;
volatile uint8_t  rxFlags = 0;                 // from the drone: heat / fire / autonomous state
const uint8_t FL_HEAT = 1, FL_FIRE = 2, FL_WATCH = 4, FL_ENGAGED = 8, FL_SPRAY = 16;
volatile uint16_t sentOk = 0, sentTotal = 0;
float rssiAvg = -100;
int   linkQuality = 0;                         // % of sends ACKed at MAC level, last second
const int STICK_DEAD = 120;                    // raw ADC counts

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(DroneTelem)) {
    if (info && info->rx_ctrl) lastRssi = info->rx_ctrl->rssi;
    DroneTelem t; memcpy(&t, data, sizeof(t)); rxThr = t.thr; rxFlags = t.flags;
    lastTelemMs = millis();
  }
}
#else
void promiscCb(void *buf, wifi_promiscuous_pkt_type_t type) {   // old core: RSSI only available here
  wifi_promiscuous_pkt_t *p = (wifi_promiscuous_pkt_t *)buf;
  if (memcmp(p->payload + 10, DRONE_MAC, 6) == 0) lastRssi = p->rx_ctrl.rssi;
}
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (len == sizeof(DroneTelem)) {
    DroneTelem t; memcpy(&t, data, sizeof(t)); rxThr = t.thr; rxFlags = t.flags;
    lastTelemMs = millis();
  }
}
#endif
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 0)
void onSent(const wifi_tx_info_t *info, esp_now_send_status_t st) {
#else
void onSent(const uint8_t *mac, esp_now_send_status_t st) {
#endif
  sentTotal++; if (st == ESP_NOW_SEND_SUCCESS) sentOk++;
}

int barsFromRssi(int r) { return r > -55 ? 4 : (r > -65 ? 3 : (r > -75 ? 2 : (r > -85 ? 1 : 0))); }

int stickOut(int d, float gain) {              // raw deviation -> 1000..2000
  if (abs(d) < STICK_DEAD) return 1500;
  d += (d > 0) ? -STICK_DEAD : STICK_DEAD;
  float v = constrain(d / 2000.0f * gain, -1.0f, 1.0f);
  return 1500 + (int)(v * 500);
}

void linkBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);      // must match the drone (channel 1)
#if ESP_ARDUINO_VERSION_MAJOR < 3
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(&promiscCb);
#endif
  if (esp_now_init() != ESP_OK) { toast("ESP-NOW init failed", C_RED, 6000); return; }
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, DRONE_MAC, 6);
  peer.channel = 0; peer.encrypt = false;
  esp_now_add_peer(&peer);
}

void linkSendState() { }   // state is sent continuously by linkTick()

void linkTick() {
  uint32_t now = millis();
  static uint32_t tSend = 0, tQ = 0;
  static bool prevLink = false;

  bool alive = (lastTelemMs != 0) && (now - lastTelemMs) < 500;
  if (alive != prevLink) {
    if (alive) TOAST("Drone connected", C_GREEN);
    else if (armed) toast("LINK LOST - drone failsafe", C_RED, 5000);
    prevLink = alive;
  }
  tel.link = alive;
  tel.thr = rxThr;
  if (alive) rssiAvg = 0.9f * rssiAvg + 0.1f * lastRssi; else rssiAvg = lastRssi;

  if (now - tQ >= 1000) {
    tQ = now;
    noInterrupts(); uint16_t ok = sentOk, tot = sentTotal; sentOk = 0; sentTotal = 0; interrupts();
    linkQuality = tot ? (ok * 100 / tot) : 0;
  }

  if (now - tSend >= 20) {                              // 50 Hz
    tSend = now;
    PanelPacket p;
    p.roll = p.pitch = p.thr = p.yaw = 1500;
    bool live = armed && mode == FM_MANUAL && page == PG_HOME;
    if (live) {
      int dx = j1xr - j1xC, dy = j1yr - j1yN.center;
      p.yaw = 1500;                                               // yaw locked: Joy1 left/right does nothing
      p.thr = stickOut(J1_INVERT_Y ? dy : -dy, J1_GAIN);          // stick up = more throttle
      int a2x = J2_INVERT_X ? 4095 - j2xr : j2xr, a2xc = J2_INVERT_X ? 4095 - j2xC : j2xC;
      int a2y = J2_INVERT_Y ? 4095 - j2yr : j2yr, a2yc = J2_INVERT_Y ? 4095 - j2yC : j2yC;
      p.roll  = stickOut(a2x - a2xc, 1.0f);
      p.pitch = stickOut(-(a2y - a2yc), 1.0f);                    // stick forward = high
    }
    p.armReq = armed ? 1 : 0;
    p.mode = mode;
    p.action = (live && btn[B_ENTER].down) ? 3 : action;           // MANUAL: hold ENTER = spray (action 3); J2 left/right (roll) aims the nozzle
    esp_now_send(DRONE_MAC, (uint8_t *)&p, sizeof(p));
  }
}

void gotoPage(uint8_t p);   // defined below
void refuse() {
  toast(armLockout ? "Locked: flip switch OFF, then ON" : "Arm switch OFF - nothing can fly", C_ORANGE, 2500);
}
void setMode(uint8_t m) {
  autoPending = false;
  if (m == FM_AUTO && !armed) {                       // autonomous can be picked first; it starts when the switch goes ON
    if (armLockout) { refuse(); return; }
    autoPending = true; mode = FM_STANDBY; action = FA_NONE; hlBtn = -1;
    toast("Turn ON the ARM switch to start", C_ORANGE, 4000);
    gotoPage(PG_HOME);
    linkSendState();
    return;
  }
  if (m != FM_STANDBY && !armed) { refuse(); return; }
  mode = m; action = FA_NONE; hlBtn = -1;
  switch (m) {
    case FM_STANDBY: TOAST("Standby - all actions cancelled", C_GREEN); break;
    case FM_MANUAL:  TOAST("Manual override on", C_ORANGE); break;
    case FM_AUTO:    TOAST("Autonomous: watching for fire", C_ACCENT); break;
    default:         TOAST("Demo mode engaged", C_ACCENT); break;
  }
  linkSendState();
}
void doAction(uint8_t a) {
  if (!armed) { refuse(); return; }
  action = a;
  TOAST(a == FA_LAND ? "Auto land commanded" : "Return home commanded", C_YELLOW);
  linkSendState();
}
void gotoPage(uint8_t p) {
  if (p == page) return;
  page = p; pageChanged = true; hlBtn = -1; navLockUntil = millis() + 400;
}
void selectFunction() {
  switch (fnSel) {
    case FN_AUTO:    setMode(FM_AUTO); break;
    case FN_DEMO:    setMode(FM_DEMO); break;
    case FN_STANDBY: setMode(FM_STANDBY); break;
    default:         gotoPage(PG_JOY); break;
  }
}
void onButton(int i) {
  if (i == B_ENTER) { if (page == PG_FUNC) { hlBtn = -1; selectFunction(); } return; }  // otherwise ignored
  if (NEED_TWO_PRESS[i] && !(hlBtn == i && millis() < hlUntil)) { hlBtn = i; hlUntil = millis() + 4000; return; }
  hlBtn = -1;
  switch (i) {
    case B_HOME:   gotoPage(PG_HOME); break;
    case B_FUNC:   gotoPage(PG_FUNC); break;
    case B_RTH:    doAction(FA_RTH); break;
    case B_LAND:   doAction(FA_LAND); break;
    case B_MANUAL: setMode(FM_MANUAL); break;
  }
}
void handleArmSwitch() {
  debUpdate(&armDeb);
  if (armDeb.down == armSwitchOn) return;
  armSwitchOn = armDeb.down;
  hlBtn = -1;
  if (!armSwitchOn) {
    armed = false; armLockout = false; mode = FM_STANDBY; action = FA_NONE; autoPending = false;
    toast("Switch OFF - everything stopped", C_GREEN, 3000);     // master switch: ends autonomous completely
  } else {
    armed = true;
    if (autoPending) {                                           // autonomous was waiting for the switch
      autoPending = false; mode = FM_AUTO;
      toast("Autonomous ON - watching for fire", C_ACCENT, 3500);
    } else {
      toast("Armed - keep clear of props", C_RED, 3500);         // plain arming starts nothing; pick a mode in FUNCTIONS
    }
  }
  linkSendState();
}
void handleInputs() {
  for (int i = 0; i < 6; i++) debUpdate(&btn[i]);
  handleArmSwitch();   // always live, on every page

  if (millis() < bootQuietUntil) { for (int i = 0; i < 6; i++) btn[i].evt = false; return; }

  if (page == PG_JOY) {   // test page: buttons are inert, hold HOME to leave
    for (int i = 0; i < 6; i++) btn[i].evt = false;
    if (btn[B_HOME].down && millis() - btn[B_HOME].downAt > 1200) gotoPage(PG_HOME);
    return;
  }
  for (int i = 0; i < 6; i++) if (btn[i].evt) { btn[i].evt = false; onButton(i); }

  int8_t ey = navAxis(&j1yN, j1yr, J1_INVERT_Y, true, J1_TRIGGER, J1_RELEASE);
  if (page == PG_FUNC && millis() > navLockUntil) {
    if (ey > 0 && fnSel < FN_COUNT - 1) fnSel++;
    else if (ey < 0 && fnSel > 0) fnSel--;
  }
}

// ---------- persistent UI: top bar, arm banner, tray ----------
void drawTopStatic() {
  tft.fillRect(0, 0, SCR_W, TOP_H, C_PANEL);
  tft.drawFastHLine(0, TOP_H, SCR_W, C_ACCENT);
  lbl("SENTINEL", 8, 2, 4, C_ACCENT, C_PANEL);
}
void updateTop() {
  putText(F_LINK, tel.link ? "LINK OK" : "NO LINK", 312, 1, 80, 2, tel.link ? C_GREEN : C_ORANGE, C_PANEL, TR_DATUM, 1);
  char b[24];
  if (tel.link) snprintf(b, sizeof b, "%d dBm  Q%d%%", (int)rssiAvg, linkQuality); else strcpy(b, "-- dBm  Q--");
  putText(F_RSSI, b, 312, 20, 100, 1, tel.link ? C_TEXT : C_DIM, C_PANEL, TR_DATUM, 1);

  static int lastKey = -1;
  int bars = tel.link ? barsFromRssi((int)rssiAvg) : 0;
  int key = bars + (tel.link ? 10 : 0);
  if (key != lastKey) {
    lastKey = key;
    for (int i = 0; i < 4; i++) {
      int h = 5 + i * 5, x = 186 + i * 9;
      uint16_t c = (i < bars) ? (bars >= 3 ? C_GREEN : (bars == 2 ? C_YELLOW : C_RED)) : C_PANEL2;
      tft.fillRect(x, 27 - 20, 7, 20 - h + 0, C_PANEL);   // clear above bar
      tft.fillRect(x, 27 - h, 7, h, c);
    }
  }
}
void updateBanner() {
  static int lastSt = -1;
  uint8_t fl = tel.link ? rxFlags : 0;
  int st;
  if (armLockout) st = 2;
  else if (autoPending) st = 5;
  else if (armed && mode == FM_AUTO) st = (fl & FL_ENGAGED) ? 4 : 3;
  else st = armed ? 1 : 0;
  if (st == lastSt) return;
  lastSt = st;
  uint16_t fill, fg = C_TEXT; const char *t1, *t2; uint8_t sz = 1;
  switch (st) {
    case 2:  fill = C_ORANGE; fg = C_BG; t1 = "LOCKED"; t2 = "Flip switch OFF, then ON"; sz = 2; break;
    case 5:  fill = C_ORANGE; fg = C_BG; t1 = "TURN ARM SWITCH ON"; t2 = "to start autonomous mode"; break;
    case 3:  fill = C565(0, 90, 140); t1 = "AUTO: WATCHING"; t2 = "Motors start only on fire"; break;
    case 4:  fill = C_RED_D; t1 = "AUTO: ENGAGED"; t2 = "Fire locked - drone active"; break;
    case 1:  fill = C_RED_D; t1 = "ARMED"; t2 = "Switch ON - drone can fly"; sz = 2; break;
    default: fill = C_GREEN_D; t1 = "DISARMED"; t2 = "Switch OFF - nothing can fly"; sz = 2; break;
  }
  tft.fillRoundRect(8, BAN_Y, 304, BAN_H, 10, fill);
  label(t1, 160, BAN_Y + 34, 4, fg, fill, 0, MC_DATUM, sz);
  label(t2, 160, BAN_Y + 68, 2, fg, fill, 0, MC_DATUM, 1);
}
void updateTray() {
  bool hlOn = (hlBtn >= 0 && millis() < hlUntil);
  for (int i = 0; i < 6; i++) {
    bool down = btn[i].down, hl = hlOn && hlBtn == i, cur = false;
    switch (i) {
      case B_HOME:   cur = (page == PG_HOME); break;
      case B_FUNC:   cur = (page == PG_FUNC); break;
      case B_RTH:    cur = (action == FA_RTH); break;
      case B_LAND:   cur = (action == FA_LAND); break;
      case B_MANUAL: cur = (mode == FM_MANUAL); break;
    }
    bool dim = (i == B_ENTER && page != PG_FUNC && !(armed && mode == FM_MANUAL));
    uint8_t key = (down ? 1 : 0) | (hl ? 2 : 0) | (cur ? 4 : 0) | (dim ? 8 : 0);
    if (trayKey[i] == key) continue;
    trayKey[i] = key;
    int x = 6 + (i % 3) * 105, y = TRAY_Y + (i / 3) * 33;
    uint16_t bg = down ? C_ACCENT : (hl ? C_YELLOW : C_PANEL);
    uint16_t fg = (down || hl) ? C_BG : (dim ? C_DIM : C_TEXT);
    tft.fillRoundRect(x, y, 100, 30, 6, bg);
    tft.drawRoundRect(x, y, 100, 30, 6, cur ? C_GREEN : C_PANEL2);
    if (cur) tft.drawRoundRect(x + 1, y + 1, 98, 28, 5, C_GREEN);
    label(BTN_NAME[i], x + 50, y + 15, 2, fg, bg, 0, MC_DATUM, 1);
  }
}

// ---------- pages ----------
void drawJoyBtn(int i) {
  int x = 8 + (i % 3) * 104, y = 330 + (i / 3) * 28;
  uint16_t bg = btn[i].down ? C_RED : C_PANEL2;
  tft.fillRect(x, y, 96, 24, bg); tft.drawRect(x, y, 96, 24, C_DIM);
  label(BTN_NAME[i], x + 48, y + 12, 2, C_TEXT, bg, 0, MC_DATUM, 1);
}
void drawStick(int bx, int by, int vx, int vy, StickDraw* sd) {
  int px = bx + 9 + (vx * 124) / 4095, py = by + 9 + (vy * 124) / 4095;
  if (px == sd->px && py == sd->py) return;
  if (sd->px >= 0) tft.fillCircle(sd->px, sd->py, 9, C_PANEL);
  tft.drawFastHLine(bx, by + 71, 142, C_PANEL2); tft.drawFastVLine(bx + 71, by, 142, C_PANEL2);
  tft.drawRect(bx, by, 142, 142, C_ACCENT);
  tft.fillCircle(px, py, 8, C_ACCENT);
  sd->px = px; sd->py = py;
}

void drawPageStatic() {
  tft.fillRect(0, CONT_Y - 4, SCR_W, CONT_B - CONT_Y + 6, C_BG);
  invalidate();
  switch (page) {
    case PG_HOME:
      card(8, 120, 304, 66, "MODE");
      card(8, 192, 148, 60, "BATTERY");       card(164, 192, 148, 60, "ALTITUDE (m)");
      card(8, 258, 148, 60, "HOME DIST (m)"); card(164, 258, 148, 60, "GPS SATS");
      card(8, 324, 304, 60, "FIRE");
      break;
    case PG_FUNC:
      break;   // rows are drawn by updateFunc
    case PG_JOY:
      label("Test only - not sent to drone", 160, 127, 2, C_YELLOW, C_BG, 0, MC_DATUM, 1);
      tft.fillRect(8, 140, 142, 142, C_PANEL); tft.fillRect(170, 140, 142, 142, C_PANEL);
      sd1.px = sd1.py = -1; sd2.px = sd2.py = -1;
      label("JOY 1", 79, 290, 2, C_DIM, C_BG, 0, MC_DATUM, 1);
      label("JOY 2", 241, 290, 2, C_DIM, C_BG, 0, MC_DATUM, 1);
      joyMask = 0;
      for (int i = 0; i < 6; i++) { drawJoyBtn(i); if (btn[i].down) joyMask |= (1 << i); }
      break;
  }
}

const char* fireText(uint16_t* col) {
  if (!tel.link) { *col = C_DIM; return "--"; }
  if (rxFlags & FL_FIRE) { *col = C_RED; return "FIRE!"; }
  if (rxFlags & FL_HEAT) { *col = C_ORANGE; return "THERMAL"; }
  *col = C_GREEN; return "CLEAR";
}

void updateHome() {
  uint8_t fl = tel.link ? rxFlags : 0;
  uint16_t mc = mode == FM_STANDBY ? C_TEXT : (mode == FM_MANUAL ? C_ORANGE : C_ACCENT);
  if (autoPending) mc = C_ACCENT;
  putText(F_HOME_MODE, autoPending ? MODE_NAME[FM_AUTO] : MODE_NAME[mode], 160, 152, 280, 4, mc, C_PANEL, MC_DATUM, 1);
  const char* at = ACT_NAME[action]; uint16_t ac = (action == FA_NONE) ? C_DIM : C_YELLOW;
  if (autoPending) { at = "Waiting for ARM switch ON"; ac = C_ORANGE; }
  else if (mode == FM_MANUAL && armed) {
    if (!tel.link)               { at = "No drone link";            ac = C_ORANGE; }
    else if (fl & FL_SPRAY)      { at = "SPRAYING";                 ac = C_RED; }
    else                         { at = "J2 aim - hold ENTER spray"; ac = C_YELLOW; }
  }
  else if (mode == FM_AUTO) {
    if (!tel.link)               { at = "No drone link";            ac = C_ORANGE; }
    else if (fl & FL_SPRAY)      { at = "FIRE - SPRAYING";          ac = C_RED; }
    else if (fl & FL_ENGAGED)    { at = "FIRE LOCKED - engaged";    ac = C_RED; }
    else if (fl & FL_FIRE)       { at = "Fire seen - locking...";   ac = C_YELLOW; }
    else if (fl & FL_HEAT)       { at = "Heat seen - checking..."; ac = C_YELLOW; }
    else                         { at = "Watching for fire";        ac = C_GREEN; }
  }
  putText(F_HOME_ACT, at, 160, 176, 280, 2, ac, C_PANEL, MC_DATUM, 1);

  char b[20];
  if (isnan(tel.battPct)) strcpy(b, "--"); else snprintf(b, sizeof b, "%d%%", (int)tel.battPct);
  uint16_t bc = isnan(tel.battPct) ? C_DIM : (tel.battPct > 40 ? C_GREEN : (tel.battPct > 20 ? C_YELLOW : C_RED));
  putL(F_HOME_BAT, b, 18, 218, 126, 4, bc, C_PANEL);
  fnum(b, sizeof b, tel.alt, 1);  putL(F_HOME_ALT, b, 174, 218, 126, 4, isnan(tel.alt) ? C_DIM : C_TEXT, C_PANEL);
  // Row 258..318: HOME DIST + GPS SATS normally; becomes a live THROTTLE bar in MANUAL mode
  bool man = (mode == FM_MANUAL);
  if ((int8_t)man != homeManual) {
    homeManual = man; thrFill = -1;
    tft.fillRect(8, 258, 304, 60, C_BG);
    if (man) card(8, 258, 304, 60, "THROTTLE");
    else { card(8, 258, 148, 60, "HOME DIST (m)"); card(164, 258, 148, 60, "GPS SATS"); }
    memset(&fld[F_HOME_DIST], 0, sizeof(Field) * 2);   // DIST and SATS are adjacent in FieldId
    memset(&fld[F_THR], 0, sizeof(Field));
  }
  if (man) {
    int thr = tel.thr;
    int pct = constrain((thr - 1000) / 10, 0, 100);
    int fill = pct * 284 / 100;
    if (fill != thrFill) {
      tft.fillRect(18, 284, 284, 24, C_PANEL2);
      if (fill > 0) tft.fillRect(18, 284, fill, 24, pct > 70 ? C_ORANGE : C_ACCENT);
      thrFill = fill;
    }
    char tb[24];
    if (tel.link) snprintf(tb, sizeof tb, "%d  (%d%%)", thr, pct); else strcpy(tb, "--");
    putText(F_THR, tb, 302, 262, 160, 2, tel.link ? C_TEXT : C_DIM, C_PANEL, TR_DATUM, 1);
  } else {
    fnum(b, sizeof b, tel.dist, 0); putL(F_HOME_DIST, b, 18, 284, 126, 4, isnan(tel.dist) ? C_DIM : C_TEXT, C_PANEL);
    fnum(b, sizeof b, tel.sats, 0); putL(F_HOME_SATS, b, 174, 284, 126, 4, isnan(tel.sats) ? C_DIM : C_TEXT, C_PANEL);
  }

  uint16_t fc; const char* ft = fireText(&fc);
  putL(F_HOME_FIRE, ft, 18, 350, 150, 4, fc, C_PANEL);
  const char* sub = !tel.link ? "NO LINK" : ((fl & FL_FIRE) ? "THERMAL >100C" : ((fl & FL_HEAT) ? "WARM" : "NO FIRE"));
  putText(F_HOME_FIRESUB, sub, 302, 329, 180, 2, C_DIM, C_PANEL, TR_DATUM, 1);
}

void updateFunc() {
  for (int i = 0; i < FN_COUNT; i++) {
    bool isSel = (i == fnSel);
    bool act = (i == FN_AUTO && (mode == FM_AUTO || autoPending)) || (i == FN_DEMO && mode == FM_DEMO) || (i == FN_STANDBY && mode == FM_STANDBY);
    bool lock = (i == FN_DEMO) && !armed;
    bool hint = (i == FN_AUTO) && !armed && !autoPending;      // autonomous can be picked first, then switch ARM on
    uint8_t key = (isSel ? 1 : 0) | (act ? 2 : 0) | (lock ? 4 : 0) | (hint ? 8 : 0);
    if (fnKey[i] == key) continue;
    fnKey[i] = key;
    int y = 120 + i * 56; uint16_t bg = isSel ? C_PANEL2 : C_PANEL;
    tft.fillRoundRect(8, y, 304, 50, 8, bg);
    tft.drawRoundRect(8, y, 304, 50, 8, isSel ? C_ACCENT : C_PANEL2);
    if (isSel) tft.drawRoundRect(9, y + 1, 302, 48, 7, C_ACCENT);
    lbl(FN_NAME[i], 20, y + 12, 4, lock ? C_DIM : C_TEXT, bg);
    if (lock) label("Arm first", 300, y + 17, 2, C_ORANGE, bg, 0, TR_DATUM, 1);
    if (hint) label("then ARM", 300, y + 17, 2, C_YELLOW, bg, 0, TR_DATUM, 1);
    if (act) tft.fillCircle(290, y + 25, 8, C_GREEN);
  }
  putL(F_FN_D0, FN_DESC[fnSel][0], 12, 346, 296, 2, C_TEXT, C_BG);
  putL(F_FN_D1, FN_DESC[fnSel][1], 12, 364, 296, 2, C_DIM, C_BG);
}

void updateJoy() {
  uint8_t mask = 0;
  for (int i = 0; i < 6; i++) if (btn[i].down) mask |= (1 << i);
  if (mask != joyMask) { for (int i = 0; i < 6; i++) if (((mask ^ joyMask) >> i) & 1) drawJoyBtn(i); joyMask = mask; }

  // Joy 1: deviation from its calibrated center, stretched so the dot reaches the edges
  int dx = j1xr - j1xC, dy = j1yr - j1yN.center;
  if (J1_INVERT_X) dx = -dx;
  if (J1_INVERT_Y) dy = -dy;
  int s1x = constrain(2048 + (int)(dx * J1_GAIN), 0, 4095);
  int s1y = constrain(2048 + (int)(dy * J1_GAIN), 0, 4095);
  int a2x = J2_INVERT_X ? 4095 - j2xr : j2xr, a2y = J2_INVERT_Y ? 4095 - j2yr : j2yr;
  drawStick(8, 140, s1x, s1y, &sd1);
  drawStick(170, 140, a2x, a2y, &sd2);

  char b[24];
  snprintf(b, sizeof b, "dX%+5d dY%+5d", dx, dy); putText(F_JOY_J1, b, 79, 308, 140, 2, C_TEXT, C_BG, MC_DATUM, 1);
  snprintf(b, sizeof b, "X%4d Y%4d", a2x, a2y);   putText(F_JOY_J2, b, 241, 308, 140, 2, C_TEXT, C_BG, MC_DATUM, 1);
}

void updatePage() {
  switch (page) {
    case PG_HOME: updateHome(); break;
    case PG_FUNC: updateFunc(); break;
    case PG_JOY:  updateJoy(); break;
  }
}

// ---------- setup / loop ----------
void setup() {
  for (int i = 0; i < 6; i++) {
    bool noisy = (BTN_PIN[i] == 36 || BTN_PIN[i] == 39);   // input-only pins with external pull-ups
    pinMode(BTN_PIN[i], noisy ? INPUT : INPUT_PULLUP);
    btn[i].pin = BTN_PIN[i]; btn[i].ms = noisy ? 80 : 40;
  }
  pinMode(ARM_PIN, INPUT_PULLUP);
  armDeb.pin = ARM_PIN; armDeb.ms = 60;
  memset(trayKey, 0xFF, sizeof(trayKey));

  tft.init(); tft.setRotation(SCREEN_ROTATION); tft.fillScreen(C_BG);
  label("SENTINEL", 160, 190, 4, C_ACCENT, C_BG, 0, MC_DATUM, 2);
  label("CONTROL PANEL", 160, 240, 2, C_DIM, C_BG, 0, MC_DATUM, 1);
  label("Calibrating - hands off sticks", 160, 280, 2, C_YELLOW, C_BG, 0, MC_DATUM, 1);
  calibrateSticks();
  linkBegin();
  delay(700);

  bool sw = (digitalRead(ARM_PIN) == LOW);
  armDeb.raw = armDeb.down = sw; armDeb.t = millis(); armSwitchOn = sw;
  if (sw) { armLockout = true; toast("Arm switch ON at boot - flip OFF", C_ORANGE, 6000); }

  tft.fillScreen(C_BG);
  drawTopStatic();
  tft.fillRect(0, MSG_Y, SCR_W, 22, C_PANEL);
  bootQuietUntil = millis() + 500;
}

void loop() {
  readSticks();
  handleInputs();
  linkTick();
  if (pageChanged) { pageChanged = false; drawPageStatic(); }
  updateTop();
  updateBanner();
  updatePage();
  updateMsg();
  updateTray();
  delay(5);
}