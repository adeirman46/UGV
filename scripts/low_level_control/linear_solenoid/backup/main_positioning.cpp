/*
  Arduino Nano -> gimbal antena
    2x aktuator linear YH (12 V, 300 mm, Hall) lewat 2 relay board 2CH 30 A
    1x solenoid 12 V 5 A (penekan tombol antena) lewat relay module 4CH, CH1

  WIRING
    Relay board 1 (2CH 30 A): CH1 -> D6 (extend), CH2 -> D7 (retract), COM -> GND, jumper = H
    Relay board 2 (2CH 30 A): CH1 -> D8 (extend), CH2 -> D9 (retract), COM -> GND, jumper = H
      10k dari CH1 ke COM dan CH2 ke COM di tiap relay board 2CH.
    Hall aktuator 1 : A -> D2, B -> D4, VCC -> 5V, GND -> GND
    Hall aktuator 2 : A -> D3, B -> D5, VCC -> 5V, GND -> GND
      (D2 & D3 = pin interrupt Nano, sinyal A wajib di situ)
    Relay module 4CH (Tongling, aktif LOW):
      IN1 -> D10, VCC -> 5V, GND -> GND, jumper VCC-JD-VCC tetap ON
      COM1 <- +12V (lewat fuse 7.5 A), NO1 -> solenoid +, solenoid - -> GND
      Dioda 1N5408 paralel solenoid, strip (katoda) ke +
    Semua +12V dari DC-DC 72->12 V 30 A (fuse 30 A). Semua GND satu jalur.
    5V dari buck 12->5 V ke pin 5V Nano, hall, dan VCC relay module 4CH.

  PERINTAH Serial Monitor (115200, Newline)
    20 50     aktuator 1 ke 20 %, aktuator 2 ke 50 %   (boleh "20,50")
    0 0       dua aktuator ke titik nol gimbal
    1g20      aktuator 1 saja ke 20 %
    1m12.5    aktuator 1 ke 12.5 mm (dipakai untuk cari titik nol)
    h         homing dua aktuator (wajib setiap habis nyala)
    1h  2h    homing satu aktuator
    c         kalibrasi count/mm dua aktuator, bergiliran (sekali saja, disimpan di EEPROM)
    1c  2c    kalibrasi satu aktuator
    z         posisi sekarang dua aktuator = 0 %    (1z / 2z untuk satu saja)
    1z12.5    0 % aktuator 1 = 12.5 mm
    f         posisi sekarang dua aktuator = 100 %  (1f / 2f, 1f280)
    1r  2r    reset: 0 % = 0 mm, 100 % = 300 mm
    1s  2s    stop satu aktuator
    w         solenoid TEKAN (tahan, lepas otomatis setelah SOL_MAX_ON_MS)
    s         solenoid LEPAS
    d         solenoid tap (tekan sampai full stroke, lalu lepas)
    x         STOP SEMUA (aktuator + solenoid)
    p         status

  Library: "Encoder" by Paul Stoffregen (Library Manager).
*/

#include <Arduino.h>

#include <Encoder.h>
#include <EEPROM.h>

// ============================ pins ============================
const uint8_t A1_EXT = 6, A1_RET = 7;
const uint8_t A2_EXT = 8, A2_RET = 9;
const uint8_t SOL_PIN = 10;
Encoder enc1(2, 4);
Encoder enc2(3, 5);

// ===================== settings aktuator ======================
const bool RELAY_ACTIVE_HIGH = true;   // jumper relay board 2CH di H
const bool ALLOW_SIMULTANEOUS = false; // 2 aktuator full load ~58 A > DC-DC 30 A
const float STROKE_MM = 300.0;
const float TOL_MM = 1.0;
const float START_LEAD_MM = 1.5; // tebakan awal "meluncur" setelah relay off (dipelajari otomatis)
const float MIN_SPAN_MM = 5.0;   // jarak minimum antara titik 0 % dan 100 %
const unsigned long MIN_ON_MS = 40;
const unsigned long DEADTIME_MS = 150; // jeda sebelum ganti arah
const unsigned long SETTLE_MS = 200;
const unsigned long STALL_MS = 400; // relay on tapi tidak ada pulsa = ujung / macet
const float END_ZONE_MM = 3.0;
const int MAX_TRIES = 3;

// duty cycle label: maks 2 menit on / 18 menit off
const float HEAT_LIMIT_MS = 120000.0;
const float COOL_RATIO = 2.0 / 18.0;
const float HEAT_RESERVE_MS = 10000.0;

// ===================== settings solenoid ======================
const uint8_t SOL_ON_LVL = LOW; // relay module Tongling aktif LOW. Kalau terbalik, tukar dua ini.
const uint8_t SOL_OFF_LVL = HIGH;
const unsigned long SOL_TAP_MS = 100;     // lama ON untuk 'd' (relay ~10 ms + gerak plunger)
const unsigned long SOL_RELEASE_MS = 80;  // jeda minimum sebelum tap berikutnya
const unsigned long SOL_MAX_ON_MS = 5000; // auto-lepas untuk 'w'. 0 = tanpa batas
// 1 aktuator (~29 A) + solenoid (5 A) > DC-DC 30 A.
// true: 'w'/'d' ditolak saat aktuator jalan, aktuator menunggu saat solenoid ON.
const bool SOL_EXCLUSIVE = true;

// ==============================================================
enum State
{
  IDLE,
  HOMING,
  CAL_EXTEND,
  MOVING,
  SETTLING
};
enum Cmd
{
  C_NONE,
  C_HOME,
  C_CAL,
  C_GOTO
};

struct Act
{
  char name;
  uint8_t pinExt, pinRet;
  Encoder *enc;
  bool invert; // true kalau count turun saat extend
  int eeAddr;

  float cpm;            // count per mm
  float zeroMm, fullMm; // posisi mm untuk 0 % dan 100 %
  bool homed, cal;
  State state;
  int dir, lastDir;
  unsigned long stopMs, startMs, lastMoveMs, settleStart;
  long lastCount, stopCount;
  float targetMm;
  float leadMm[2]; // [0] retract, [1] extend
  int tries;
  float heat;
  Cmd queued;
  float queuedMm;
};

Act acts[2];

// EEPROM: kalibrasi di 0 / 16 (sama dengan sketch lama, jadi tetap terbaca)
//         titik 0 % / 100 % di 32 / 48
struct SavedCal
{
  uint32_t magic;
  float cpm;
};
struct SavedZero
{
  uint32_t magic;
  float zeroMm, fullMm;
};
const uint32_t MAGIC = 0xAC7A0302;
const uint32_t MAGIC_Z = 0x6B0A0001;
const int ZERO_OFFSET = 32;

// solenoid
enum SolMode
{
  SOL_IDLE,
  SOL_HOLD,
  SOL_TAP
};
SolMode solMode = SOL_IDLE;
unsigned long solOnSince = 0, solOffSince = 0;

// --------------------------------------------------------------
long countOf(Act &a)
{
  long c = a.enc->read();
  return a.invert ? -c : c;
}
float posMm(Act &a) { return a.cpm > 0 ? countOf(a) / a.cpm : 0; }

float pctToMm(Act &a, float pct) { return a.zeroMm + pct / 100.0 * (a.fullMm - a.zeroMm); }
float mmToPct(Act &a, float mm)
{
  float span = a.fullMm - a.zeroMm;
  return fabs(span) < 0.01 ? 0 : (mm - a.zeroMm) * 100.0 / span;
}

void tag(Act &a)
{
  Serial.print('[');
  Serial.print(a.name);
  Serial.print(F("] "));
}

void relayWrite(uint8_t pin, bool on)
{
  digitalWrite(pin, (on == RELAY_ACTIVE_HIGH) ? HIGH : LOW);
}

// Satu-satunya fungsi yang menyentuh relay aktuator. Tidak pernah langsung balik arah.
void applyDir(Act &a, int d)
{
  if (d == a.dir)
    return;
  if (d != 0 && a.dir != 0)
    d = 0;
  if (d != 0 && millis() - a.stopMs < DEADTIME_MS)
    return;

  relayWrite(a.pinExt, false);
  relayWrite(a.pinRet, false);
  if (d > 0)
    relayWrite(a.pinExt, true);
  if (d < 0)
    relayWrite(a.pinRet, true);

  if (d == 0)
  {
    a.lastDir = a.dir;
    a.stopMs = millis();
    a.stopCount = countOf(a);
  }
  else
  {
    a.startMs = a.lastMoveMs = millis();
    a.lastCount = countOf(a);
  }
  a.dir = d;
}

void saveCal(Act &a)
{
  SavedCal s = {MAGIC, a.cpm};
  EEPROM.put(a.eeAddr, s);
}
void loadCal(Act &a)
{
  SavedCal s;
  EEPROM.get(a.eeAddr, s);
  if (s.magic == MAGIC && s.cpm > 0 && s.cpm < 100000)
    a.cpm = s.cpm;
}

void saveZero(Act &a)
{
  SavedZero z = {MAGIC_Z, a.zeroMm, a.fullMm};
  EEPROM.put(a.eeAddr + ZERO_OFFSET, z);
}
void loadZero(Act &a)
{
  a.zeroMm = 0;
  a.fullMm = STROKE_MM;
  SavedZero z;
  EEPROM.get(a.eeAddr + ZERO_OFFSET, z);
  if (z.magic == MAGIC_Z &&
      z.zeroMm >= 0 && z.zeroMm <= STROKE_MM &&
      z.fullMm >= 0 && z.fullMm <= STROKE_MM &&
      fabs(z.fullMm - z.zeroMm) >= MIN_SPAN_MM)
  {
    a.zeroMm = z.zeroMm;
    a.fullMm = z.fullMm;
  }
}

void printStatus(Act &a)
{
  static const char *names[] = {"IDLE", "HOMING", "CAL_EXTEND", "MOVING", "SETTLING"};
  float p = posMm(a);
  tag(a);
  Serial.print(names[a.state]);
  Serial.print(F(" homed="));
  Serial.print(a.homed);
  Serial.print(F(" pos="));
  Serial.print(p, 1);
  Serial.print(F(" mm = "));
  Serial.print(mmToPct(a, p), 1);
  Serial.print(F(" % | 0%="));
  Serial.print(a.zeroMm, 1);
  Serial.print(F(" mm 100%="));
  Serial.print(a.fullMm, 1);
  Serial.print(F(" mm | cpm="));
  Serial.print(a.cpm, 3);
  Serial.print(F(" heat="));
  Serial.print((int)(100.0 * a.heat / HEAT_LIMIT_MS));
  Serial.println('%');
}

void stopAct(Act &a)
{
  applyDir(a, 0);
  a.state = IDLE;
  a.cal = false;
  a.queued = C_NONE;
}

bool actBusy()
{
  for (int i = 0; i < 2; i++)
    if (acts[i].state != IDLE || acts[i].queued != C_NONE)
      return true;
  return false;
}

// ========================== solenoid ==========================
void solWrite(bool on)
{
  digitalWrite(SOL_PIN, on ? SOL_ON_LVL : SOL_OFF_LVL);
  if (on)
    solOnSince = millis();
  else
  {
    solOffSince = millis();
    solMode = SOL_IDLE;
  }
}

void solPress()
{
  if (SOL_EXCLUSIVE && solMode == SOL_IDLE && actBusy())
  {
    Serial.println(F("W: ditolak, aktuator masih jalan (SOL_EXCLUSIVE)"));
    return;
  }
  if (solMode == SOL_IDLE)
    solWrite(true);
  solMode = SOL_HOLD; // tap yang sedang jalan jadi tahan
  Serial.println(F("W: solenoid TEKAN"));
}

void solRelease()
{
  solWrite(false);
  Serial.println(F("S: solenoid LEPAS"));
}

void solTap()
{
  if (solMode != SOL_IDLE)
  {
    Serial.println(F("D: diabaikan, solenoid masih ON (kirim s dulu)"));
    return;
  }
  if (SOL_EXCLUSIVE && actBusy())
  {
    Serial.println(F("D: ditolak, aktuator masih jalan"));
    return;
  }
  if (millis() - solOffSince < SOL_RELEASE_MS)
  {
    Serial.println(F("D: terlalu cepat, tunggu"));
    return;
  }
  solWrite(true);
  solMode = SOL_TAP;
  Serial.println(F("D: TAP"));
}

void solUpdate()
{
  if (solMode == SOL_IDLE)
    return;
  unsigned long t = millis() - solOnSince;
  if (solMode == SOL_TAP && t >= SOL_TAP_MS)
  {
    solWrite(false);
  }
  else if (solMode == SOL_HOLD && SOL_MAX_ON_MS > 0 && t >= SOL_MAX_ON_MS)
  {
    solWrite(false);
    Serial.println(F("! solenoid auto-lepas (SOL_MAX_ON_MS)"));
  }
}

// ========================== aktuator ==========================
// Gerak ke posisi butuh kalibrasi (sekali) dan homing (tiap nyala).
// Kalau belum, sebut perintah persis yang harus dikirim.
bool readyToMove(Act &a)
{
  if (a.cpm <= 0)
  {
    tag(a);
    Serial.print(F("!! belum kalibrasi, kirim c (atau "));
    Serial.print(a.name);
    Serial.println(F("c)"));
    return false;
  }
  if (!a.homed)
  {
    tag(a);
    Serial.print(F("!! belum homing, kirim h (atau "));
    Serial.print(a.name);
    Serial.println(F("h)"));
    return false;
  }
  return true;
}

void startCmd(Act &a, Cmd c, float mm)
{
  if (a.heat > HEAT_LIMIT_MS - HEAT_RESERVE_MS)
  {
    tag(a);
    Serial.println(F("!! harus istirahat (duty cycle), coba lagi nanti"));
    return;
  }
  if (c == C_GOTO)
  {
    if (!readyToMove(a))
      return;
    a.targetMm = constrain(mm, 0.0, STROKE_MM);
    a.tries = 0;
    a.state = MOVING;
    tag(a);
    Serial.print(F("menuju "));
    Serial.print(a.targetMm, 1);
    Serial.print(F(" mm ("));
    Serial.print(mmToPct(a, a.targetMm), 1);
    Serial.println(F(" %)"));
  }
  else
  {
    a.cal = (c == C_CAL);
    a.state = HOMING;
    tag(a);
    Serial.println(a.cal ? F("kalibrasi: retract...") : F("homing..."));
  }
}

void update(Act &a, float dt)
{
  long c = countOf(a);
  if (c != a.lastCount)
  {
    a.lastCount = c;
    a.lastMoveMs = millis();
  }
  bool stalled = a.dir != 0 && millis() - a.lastMoveMs > STALL_MS;

  if (a.dir != 0)
    a.heat += dt;
  else
    a.heat = max(0.0, a.heat - dt * COOL_RATIO);
  if (a.heat >= HEAT_LIMIT_MS && a.state != IDLE)
  {
    stopAct(a);
    tag(a);
    Serial.println(F("!! batas 2 menit tercapai, berhenti untuk lindungi motor"));
    return;
  }

  switch (a.state)
  {
  case IDLE:
    applyDir(a, 0);
    break;

  case HOMING:
    applyDir(a, -1);
    if (stalled)
    {
      applyDir(a, 0);
      a.enc->write(0);
      a.lastCount = 0;
      a.homed = true;
      tag(a);
      Serial.println(F("home = 0 mm"));
      a.state = a.cal ? CAL_EXTEND : IDLE;
      if (a.cal)
      {
        tag(a);
        Serial.println(F("kalibrasi: extend penuh..."));
      }
    }
    break;

  case CAL_EXTEND:
    applyDir(a, +1);
    if (stalled)
    {
      applyDir(a, 0);
      a.state = IDLE;
      a.cal = false;
      long full = countOf(a);
      tag(a);
      if (full < 100)
      {
        Serial.print(F("!! cuma "));
        Serial.print(full);
        Serial.println(F(" count. Cek kabel hall, atau set invert=true kalau negatif"));
      }
      else
      {
        a.cpm = full / STROKE_MM;
        saveCal(a);
        Serial.print(F("kalibrasi OK: "));
        Serial.print(full);
        Serial.print(F(" count / 300 mm = "));
        Serial.print(a.cpm, 3);
        Serial.println(F(" count/mm (tersimpan)"));
      }
    }
    break;

  case MOVING:
  {
    float err = a.targetMm - c / a.cpm;
    if (a.dir == 0)
    {
      if (fabs(err) <= TOL_MM)
      {
        a.state = IDLE;
        tag(a);
        Serial.println(F("sudah di posisi"));
        break;
      }
      applyDir(a, err > 0 ? 1 : -1);
      break;
    }
    float lead = a.leadMm[a.dir > 0 ? 1 : 0];
    if (err * a.dir <= lead && millis() - a.startMs >= MIN_ON_MS)
    {
      applyDir(a, 0);
      a.state = SETTLING;
      a.settleStart = millis();
      break;
    }
    if (stalled)
    {
      stopAct(a);
      float p = posMm(a);
      tag(a);
      if (p < END_ZONE_MM || p > STROKE_MM - END_ZONE_MM)
        Serial.print(F("di ujung "));
      else
        Serial.print(F("!! MACET/OVERLOAD di "));
      Serial.print(p, 1);
      Serial.println(F(" mm"));
    }
    break;
  }

  case SETTLING:
    if (millis() - a.settleStart >= SETTLE_MS)
    {
      int k = a.lastDir > 0 ? 1 : 0;
      float coast = fabs((float)(c - a.stopCount)) / a.cpm;
      a.leadMm[k] = constrain(0.7 * a.leadMm[k] + 0.3 * coast, 0.0, 10.0);
      float err = a.targetMm - c / a.cpm;
      if (fabs(err) <= TOL_MM || ++a.tries >= MAX_TRIES)
      {
        a.state = IDLE;
        float p = posMm(a);
        tag(a);
        Serial.print(F("sampai "));
        Serial.print(mmToPct(a, p), 1);
        Serial.print(F(" % = "));
        Serial.print(p, 1);
        Serial.print(F(" mm (target "));
        Serial.print(mmToPct(a, a.targetMm), 1);
        Serial.println(F(" %)"));
      }
      else
      {
        a.state = MOVING;
      }
    }
    break;
  }
}

// ======================= request perintah =====================
void queueCmd(Act &a, Cmd c)
{
  if (a.state != IDLE)
  {
    tag(a);
    Serial.println(F("sedang jalan, kirim x dulu"));
    return;
  }
  a.queued = c;
  a.queuedMm = 0;
}

// Ke posisi mm. Kalau sedang bergerak, target langsung diganti.
void requestMm(Act &a, float mm)
{
  mm = constrain(mm, 0.0, STROKE_MM);
  if (a.state == HOMING || a.state == CAL_EXTEND)
  {
    tag(a);
    Serial.println(F("sedang homing/kalibrasi, tunggu atau kirim x"));
    return;
  }
  if (a.state == MOVING || a.state == SETTLING)
  {
    a.targetMm = mm;
    a.tries = 0;
    tag(a);
    Serial.print(F("target diganti -> "));
    Serial.print(mm, 1);
    Serial.println(F(" mm"));
    return;
  }
  if (a.queued == C_HOME || a.queued == C_CAL)
  {
    // jangan timpa homing/kalibrasi yang sedang antre
    tag(a);
    Serial.println(F("menunggu giliran homing/kalibrasi, kirim lagi setelah selesai"));
    return;
  }
  if (!readyToMove(a))
    return;
  a.queued = C_GOTO;
  a.queuedMm = mm;
}

void requestPct(Act &a, float pct)
{
  // tolak lebih dulu supaya tidak tercetak "% -> mm" untuk perintah yang tidak jalan
  if (a.state == IDLE && a.queued == C_NONE && !readyToMove(a))
    return;
  float mm = pctToMm(a, pct);
  float lim = constrain(mm, 0.0, STROKE_MM);
  tag(a);
  Serial.print(pct, 1);
  Serial.print(F(" % -> "));
  Serial.print(lim, 1);
  Serial.print(F(" mm"));
  if (lim != mm)
    Serial.print(F(" (dibatasi ujung stroke)"));
  Serial.println();
  requestMm(a, lim);
}

// Tandai titik 0 % (isFull=false) atau 100 % (isFull=true).
// useArg=false: pakai posisi sekarang. useArg=true: pakai angka mm.
void markPoint(Act &a, bool isFull, bool useArg, float mm)
{
  if (a.cpm <= 0)
  {
    tag(a);
    Serial.println(F("!! belum kalibrasi, kirim c"));
    return;
  }
  if (!useArg)
  {
    if (!a.homed)
    {
      tag(a);
      Serial.println(F("!! belum homing, kirim h"));
      return;
    }
    if (a.state != IDLE)
    {
      tag(a);
      Serial.println(F("!! sedang jalan, tunggu berhenti"));
      return;
    }
    mm = posMm(a);
  }
  mm = constrain(mm, 0.0, STROKE_MM);
  float other = isFull ? a.zeroMm : a.fullMm;
  if (fabs(mm - other) < MIN_SPAN_MM)
  {
    tag(a);
    Serial.println(F("!! terlalu dekat dengan titik satunya, kirim r untuk reset"));
    return;
  }
  if (isFull)
    a.fullMm = mm;
  else
    a.zeroMm = mm;
  saveZero(a);
  tag(a);
  Serial.print(isFull ? F("100 % = ") : F("0 % = "));
  Serial.print(mm, 1);
  Serial.println(F(" mm (tersimpan)"));
}

void resetPoints(Act &a)
{
  a.zeroMm = 0;
  a.fullMm = STROKE_MM;
  saveZero(a);
  tag(a);
  Serial.println(F("reset: 0 % = 0 mm, 100 % = 300 mm (tersimpan)"));
}

void stopAll()
{
  stopAct(acts[0]);
  stopAct(acts[1]);
  solWrite(false);
  Serial.println(F("SEMUA STOP (aktuator + solenoid)"));
}

void printHelp()
{
  Serial.println(F("20 50 = akt1 20%, akt2 50% | 1g20 2g50 | 1m12.5 (mm) | h homing"));
  Serial.println(F("z/f = posisi sekarang jadi 0%/100% (1z 2z 1f 2f, 1z12.5) | 1r reset | c kalibrasi (1c 2c)"));
  Serial.println(F("w tekan | s lepas | d tap | x STOP SEMUA | p status"));
}

// --------------------------------------------------------------
void initAct(Act &a, char name, uint8_t pe, uint8_t pr, Encoder *e, bool inv, int ee)
{
  a.name = name;
  a.pinExt = pe;
  a.pinRet = pr;
  a.enc = e;
  a.invert = inv;
  a.eeAddr = ee;
  relayWrite(pe, false);
  relayWrite(pr, false); // set level dulu, baru jadi output
  pinMode(pe, OUTPUT);
  pinMode(pr, OUTPUT);
  a.leadMm[0] = a.leadMm[1] = START_LEAD_MM;
  a.stopMs = millis();
  loadCal(a);
  loadZero(a);
}

char line[24];
uint8_t lineLen = 0;

void handleLine()
{
  line[lineLen] = 0;
  char *s = line;
  while (*s == ' ')
    s++;
  if (!*s)
    return;
  Serial.print(F("> ")); // tampilkan perintah yang diterima
  Serial.println(s);
  for (char *p = s; *p; p++)
    *p = tolower(*p);

  // ---- perintah satu huruf ----
  if (s[1] == 0 || s[1] == ' ')
  {
    switch (s[0])
    {
    case 'w':
      solPress();
      return;
    case 's':
      solRelease();
      return;
    case 'd':
      solTap();
      return;
    case 'x':
      stopAll();
      return;
    case 'p':
      printStatus(acts[0]);
      printStatus(acts[1]);
      Serial.print(F("[S] solenoid "));
      Serial.println(solMode == SOL_IDLE ? F("LEPAS") : F("TEKAN"));
      return;
    case 'h':
      queueCmd(acts[0], C_HOME);
      queueCmd(acts[1], C_HOME);
      return;
    case 'c':
      queueCmd(acts[0], C_CAL);
      queueCmd(acts[1], C_CAL);
      return;
    case 'z':
      markPoint(acts[0], false, false, 0);
      markPoint(acts[1], false, false, 0);
      return;
    case 'f':
      markPoint(acts[0], true, false, 0);
      markPoint(acts[1], true, false, 0);
      return;
    }
  }

  // ---- perintah per aktuator: 1g20, 2m75, 1h, 1z12.5 ... ----
  if ((s[0] == '1' || s[0] == '2') && isalpha(s[1]))
  {
    Act &a = acts[s[0] - '1'];
    char cmd = s[1];
    bool hasArg = s[2] != 0;
    float arg = atof(s + 2);
    switch (cmd)
    {
    case 's':
    case 'x':
      stopAct(a);
      tag(a);
      Serial.println(F("stop"));
      return;
    case 'g':
      requestPct(a, arg);
      return;
    case 'm':
      requestMm(a, arg);
      return;
    case 'h':
      queueCmd(a, C_HOME);
      return;
    case 'c':
      queueCmd(a, C_CAL);
      return;
    case 'z':
      markPoint(a, false, hasArg, arg);
      return;
    case 'f':
      markPoint(a, true, hasArg, arg);
      return;
    case 'r':
      resetPoints(a);
      return;
    }
    Serial.println(F("perintah tidak dikenal"));
    printHelp();
    return;
  }

  // ---- dua angka persen: "20 50" atau "20,50" ----
  if (isdigit(s[0]) || s[0] == '-' || s[0] == '+' || s[0] == '.')
  {
    char *e1;
    double p1 = strtod(s, &e1);
    while (*e1 == ' ' || *e1 == ',' || *e1 == '\t')
      e1++;
    char *e2;
    double p2 = strtod(e1, &e2);
    if (e1 == s || e2 == e1)
    {
      Serial.println(F("format: 20 50  (akt1 % spasi akt2 %)"));
      return;
    }
    requestPct(acts[0], p1);
    requestPct(acts[1], p2);
    return;
  }

  printHelp();
}

unsigned long lastTick = 0, lastPrint = 0;

void setup()
{
  digitalWrite(SOL_PIN, SOL_OFF_LVL); // level OFF dulu, baru jadi output
  pinMode(SOL_PIN, OUTPUT);
  digitalWrite(SOL_PIN, SOL_OFF_LVL);
  solOffSince = millis();

  initAct(acts[0], '1', A1_EXT, A1_RET, &enc1, false, 0);
  initAct(acts[1], '2', A2_EXT, A2_RET, &enc2, false, 16);

  Serial.begin(115200);
  Serial.println(F("Nano gimbal: 2x aktuator (relay + hall) + solenoid D10"));
  for (int i = 0; i < 2; i++)
  {
    tag(acts[i]);
    if (acts[i].cpm > 0)
    {
      Serial.print(F("kalibrasi dimuat: "));
      Serial.print(acts[i].cpm, 3);
    }
    else
      Serial.print(F("belum kalibrasi -> kirim c"));
    Serial.print(F(" | 0%="));
    Serial.print(acts[i].zeroMm, 1);
    Serial.print(F(" mm 100%="));
    Serial.print(acts[i].fullMm, 1);
    Serial.println(F(" mm"));
  }
  Serial.println(F("Posisi hilang tiap mati listrik -> kirim h"));
  printHelp();
  lastTick = millis();
}

void loop()
{
  while (Serial.available())
  {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r')
    {
      if (lineLen)
        handleLine();
      lineLen = 0;
    }
    else if (ch == '\b' || ch == 127) // backspace
    {
      if (lineLen)
        lineLen--;
    }
    else if (lineLen < sizeof(line) - 1)
      line[lineLen++] = ch;
  }

  for (int i = 0; i < 2; i++)
  {
    Act &a = acts[i];
    if (a.queued == C_NONE || a.state != IDLE)
      continue;
    if (!ALLOW_SIMULTANEOUS && acts[1 - i].state != IDLE)
      continue; // tunggu giliran
    if (SOL_EXCLUSIVE && solMode != SOL_IDLE)
      continue; // tunggu solenoid lepas
    Cmd c = a.queued;
    a.queued = C_NONE;
    startCmd(a, c, a.queuedMm);
  }

  unsigned long now = millis();
  if (now != lastTick)
  {
    float dt = now - lastTick;
    lastTick = now;
    update(acts[0], dt);
    update(acts[1], dt);
  }

  solUpdate();

  if (now - lastPrint >= 250)
  {
    lastPrint = now;
    for (int i = 0; i < 2; i++)
    {
      State s = acts[i].state;
      if (s == MOVING || s == HOMING || s == CAL_EXTEND)
      {
        float p = posMm(acts[i]);
        Serial.print(F("  ["));
        Serial.print(i + 1);
        Serial.print(F("] "));
        Serial.print(mmToPct(acts[i], p), 1);
        Serial.print(F(" % / "));
        Serial.print(p, 1);
        Serial.println(F(" mm"));
      }
    }
  }
}