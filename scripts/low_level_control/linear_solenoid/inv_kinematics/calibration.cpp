/*
  Arduino Nano -> gimbal antena: KALIBRASI. Sama seperti wasd.cpp, ditambah z dan f untuk menandai titik.
  Hasilnya tersimpan di EEPROM dan dipakai send_coordinate.cpp.

  TOMBOL (Serial 115200, langsung terkirim tanpa Enter)
    1 / 2    pilih aktuator
    w / s    dorong / tarik, terus sampai spasi
    spasi    STOP (x juga bisa)
    z        posisi ini = 0 %
    f        posisi ini = 100 %
    r        hapus kalibrasi aktuator terpilih
    p        status

  KALIBRASI PERTAMA     1  s (sampai mentok)  spasi  z   w (sampai mentok)  spasi  f   lalu sama untuk 2
  SUDAH PERNAH, tapi posisinya salah / hilang: cukup satu titik
                        1  s (sampai mentok)  spasi  z
    Kalau sudah terkalibrasi, z dan f hanya mencocokkan posisi; jarak 0-100 % yang lama tetap dipakai.
    Untuk mengganti kedua titik: r dulu.

  Gerakan dengan wasd.cpp tidak tersimpan: sesudahnya cocokkan lagi satu titik.
  Format EEPROM harus sama dengan send_coordinate.cpp. Pin sama dengan wasd.cpp, solenoid D10 selalu OFF.
*/

#include <Arduino.h>
#include <EEPROM.h>
#include <Encoder.h>
#include <stddef.h>

// ============================ pins ============================
const uint8_t A1_EXT = 6, A1_RET = 7;
const uint8_t A2_EXT = 8, A2_RET = 9;
const uint8_t SOL_PIN = 10;
const uint8_t SOL_OFF_LVL = HIGH;
Encoder enc1(2, 4);
Encoder enc2(3, 5);

// ========================== settings ==========================
const bool RELAY_ACTIVE_HIGH = true;
const unsigned long SETTLE_MS = 300;  // tunggu diam setelah relay OFF, juga jeda sebelum ganti arah
const unsigned long STALL_MS = 2000;  // relay ON tapi hall diam selama ini = mentok, relay dimatikan
const unsigned long END_MS = 300;     // hall sudah diam selama ini saat dihentikan = mentok
const long STALL_COUNT = 3;           // perubahan lebih kecil dari ini dianggap noise
const long MIN_SPAN = 200;            // jarak minimum 0 % - 100 %, dalam count
const long TOL_MIN_COUNT = 4;
const float END_MARGIN_PCT = 4.0;     // titik yang ditandai saat mentok digeser masuk sejauh ini
const int START_LEAD = 20;            // jarak meluncur, dipelajari oleh send_coordinate.cpp
const int MAX_LEAD = 400;
const unsigned long LEARN_MS = 300;

// catatan posisi selama bergerak
const unsigned long CK_MS = 30;       // jarak antar catatan
const uint8_t CK_SLOTS = 112;         // < 128, supaya nomor urut 8 bit tetap bisa dibandingkan
const int CK_BASE = 128;              // EEPROM 128-575 aktuator 1, 576-1023 aktuator 2

// Aktuator bergeser sendiri saat relay OFF (beban, getaran): simpan ulang kalau sudah diam lagi.
const long IDLE_SAVE_COUNT = 10;
const unsigned long IDLE_SAVE_MS = 1000;

// duty cycle label: maks 2 menit on / 18 menit off
const float HEAT_LIMIT_MS = 120000.0;
const float COOL_RATIO = 2.0 / 18.0;
const float HEAT_RESERVE_MS = 10000.0;

// ==============================================================
enum State : uint8_t
{
  IDLE,
  RUN,
  SETTLE // relay sudah OFF, tunggu diam
};

struct Saved
{
  uint32_t magic;
  uint8_t clean; // lihat CLEAN_*
  uint8_t has0, has100, end0, end100;
  int8_t sign, atEnd;
  int32_t m0, m100, pos;
  int16_t lead[2];
  uint8_t approx; // ditambahkan belakangan: EEPROM kosong (255) dibaca sebagai 0
};
const uint8_t CLEAN_MOVING = 0; // sedang / terputus saat bergerak, catatan posisi berlaku
const uint8_t CLEAN_OK = 1;     // pos cocok dengan posisi sebenarnya
const uint8_t CLEAN_LOST = 2;   // posisi tidak bisa dipercaya
const uint32_t MAGIC = 0xC00D5E02;

struct Act
{
  char name;
  uint8_t pinExt, pinRet;
  Encoder *enc;
  int eeAddr;

  // kalibrasi
  bool has0, has100;
  long m0, m100;     // count di titik yang ditandai
  bool end0, end100; // titik itu ditandai saat mentok
  long c0, c100;     // count di 0 % dan 100 %, dihitung dari m0 / m100
  int8_t sign;       // +1 count naik saat extend, -1 turun, 0 belum tahu
  bool posKnown;     // count masih cocok dengan c0 / c100
  int lead[2];
  bool cleanSaved, saveDue;
  long savedPos;
  uint8_t approx, lostWhy;

  // catatan posisi selama bergerak
  uint8_t ckIdx, ckSeq;
  uint8_t ckBuf[4], ckPut;
  long ckCount, ckVal;
  unsigned long ckMs;

  // gerakan
  State state;
  int8_t dir, want; // arah relay sekarang dan yang diminta: +1 dorong, -1 tarik, 0 stop
  int8_t lastDir;
  int8_t atEnd;     // gerakan terakhir mentok ke arah ini (0 = tidak)
  unsigned long onMs, offMs, lastMoveMs, pauseMs; // pauseMs: jeda hall terlama sebelum bergerak lagi
  long onCount, lastCount;
  float heat;
};

Act acts[2];
uint8_t sel = 0; // aktuator terpilih, 0 = belum

// ========================= pembantu ===========================
void addApprox(Act &a) { if (a.approx < 250) a.approx++; }
bool calibrated(const Act &a) { return a.has0 && a.has100 && a.sign != 0; }

void updateLimits(Act &a)
{
  long margin = a.has0 && a.has100 ? lround((a.m100 - a.m0) * (END_MARGIN_PCT / 100.0)) : 0;
  a.c0 = a.m0 + (a.end0 ? margin : 0);
  a.c100 = a.m100 - (a.end100 ? margin : 0);
}

void tag(const Act &a)
{
  Serial.print('[');
  Serial.print(a.name);
  Serial.print(F("] "));
}

void say(const Act &a, const __FlashStringHelper *msg)
{
  tag(a);
  Serial.println(msg);
}

void printPos(const Act &a)
{
  long c = a.enc->read();
  if (calibrated(a) && a.posKnown)
  {
    Serial.print((c - a.c0) * 100.0 / (a.c100 - a.c0), 1);
    Serial.print(F(" % "));
  }
  Serial.print(F("count="));
  Serial.println(c);
}

// =========================== EEPROM ===========================
void setClean(Act &a, uint8_t v) { EEPROM.update(a.eeAddr + offsetof(Saved, clean), v); }

// --- catatan posisi selama bergerak ---
// Satu catatan 4 byte: 16 bit bawah posisi (2), crc, nomor urut. Nomor urut ditulis terakhir, jadi catatan yang
// terputus di tengah penulisan masih bernomor lama dan tidak pernah dipilih.
int ckAddr(const Act &a, uint8_t idx) { return CK_BASE + (a.name == '2' ? CK_SLOTS * 4 : 0) + idx * 4; }

uint8_t ckCrc(const uint8_t *b)
{
  uint8_t crc = 0x5A;
  const uint8_t in[3] = {b[0], b[1], b[3]};
  for (uint8_t i = 0; i < 3; i++)
  {
    crc ^= in[i];
    for (uint8_t k = 0; k < 8; k++)
      crc = crc & 0x80 ? (crc << 1) ^ 0x07 : crc << 1;
  }
  return crc;
}

// Cari catatan terbaru. Selalu dipanggil saat menyala, supaya nomor urut diteruskan.
bool ckFind(Act &a, uint16_t &low)
{
  bool found = false;
  a.ckIdx = CK_SLOTS - 1;
  a.ckSeq = 0;
  a.ckPut = sizeof(a.ckBuf);
  for (uint8_t i = 0; i < CK_SLOTS; i++)
  {
    uint8_t b[4];
    EEPROM.get(ckAddr(a, i), b);
    if (b[2] != ckCrc(b) || (found && (int8_t)(b[3] - a.ckSeq) <= 0))
      continue;
    found = true;
    a.ckIdx = i;
    a.ckSeq = b[3];
    low = b[0] | (uint16_t)b[1] << 8;
  }
  return found;
}

// Juga dicatat sebelum kalibrasi lengkap, supaya titik yang sudah ditandai tidak hilang.
bool ckUsable(const Act &a) { return a.posKnown; }

void ckStart(Act &a, long c, long val)
{
  a.ckCount = c;
  a.ckVal = val;
  a.ckMs = millis();
  a.ckIdx = (a.ckIdx + 1) % CK_SLOTS;
  a.ckSeq++;
  a.ckBuf[0] = val & 0xFF;
  a.ckBuf[1] = (val >> 8) & 0xFF;
  a.ckBuf[3] = a.ckSeq;
  a.ckBuf[2] = ckCrc(a.ckBuf);
  a.ckPut = 0;
}

// Tulis satu byte (3,4 ms) hanya kalau EEPROM sedang bebas, jadi tidak menahan program.
void ckPump(Act &a)
{
  if (a.ckPut >= sizeof(a.ckBuf) || !eeprom_is_ready())
    return;
  EEPROM.update(ckAddr(a, a.ckIdx) + a.ckPut, a.ckBuf[a.ckPut]);
  a.ckPut++;
}

// Yang dicatat adalah perkiraan titik berhenti kalau listrik putus sekarang.
void ckUpdate(Act &a, long c)
{
  unsigned long now = millis();
  if (a.cleanSaved || !ckUsable(a) || a.ckPut < sizeof(a.ckBuf) || now - a.ckMs < CK_MS)
    return;
  if (a.dir == 0 && a.state == SETTLE)
    return; // masih meluncur, catatan terakhir sudah menghitung luncurannya
  long val = c;
  if (a.dir != 0)
  {
    long coast = (long)a.lead[a.dir > 0] * (long)min(now - a.onMs, LEARN_MS) / (long)LEARN_MS;
    val += a.dir * a.sign * coast + (c - a.ckCount) / 2;
  }
  if (labs(val - a.ckVal) >= (a.dir != 0 ? TOL_MIN_COUNT : 1)) // sudah diam: catat setepatnya
    ckStart(a, c, val);
}

void saveAct(Act &a)
{
  if (!a.posKnown)
    return; // EEPROM tetap ditandai tidak bersih
  Saved s = {MAGIC, CLEAN_MOVING, a.has0, a.has100, a.end0, a.end100, a.sign, a.atEnd,
             a.m0, a.m100, a.enc->read(), {(int16_t)a.lead[0], (int16_t)a.lead[1]}, a.approx};
  EEPROM.put(a.eeAddr, s);
  setClean(a, CLEAN_OK); // terakhir, setelah semua data tertulis
  a.cleanSaved = true;
  a.savedPos = s.pos;
}

// Menulis EEPROM menahan program sampai ~0,1 detik, jadi tunggu sampai tidak ada relay yang ON.
void savePending()
{
  if (acts[0].dir != 0 || acts[1].dir != 0)
    return;
  for (uint8_t i = 0; i < 2; i++)
    if (acts[i].saveDue)
    {
      acts[i].saveDue = false;
      saveAct(acts[i]);
    }
}

void loadAct(Act &a)
{
  a.has0 = a.has100 = false;
  a.sign = 0;
  a.atEnd = 0;
  a.lead[0] = a.lead[1] = START_LEAD;
  a.posKnown = true; // tanpa kalibrasi, titik hitung bebas: mulai dari 0
  a.cleanSaved = false;
  a.approx = 0;
  uint16_t ckLow = 0;
  bool ckFound = ckFind(a, ckLow);

  Saved s;
  EEPROM.get(a.eeAddr, s);
  if (s.magic != MAGIC)
    return;
  bool clean = s.clean == CLEAN_OK;
  a.sign = s.sign;
  a.lead[0] = constrain(s.lead[0], 0, MAX_LEAD);
  a.lead[1] = constrain(s.lead[1], 0, MAX_LEAD);
  bool recover = s.clean == CLEAN_MOVING && ckFound;
  if (!clean && !recover && !(s.has0 && s.has100))
    return; // kalibrasi baru setengah dan posisinya hilang: mulai lagi
  a.has0 = s.has0;
  a.has100 = s.has100;
  a.m0 = s.m0;
  a.m100 = s.m100;
  a.end0 = s.end0;
  a.end100 = s.end100;
  updateLimits(a);
  a.posKnown = clean;
  a.cleanSaved = clean;
  a.approx = s.approx == 255 ? 0 : s.approx;
  a.lostWhy = 0;
  if (clean)
  {
    a.atEnd = s.atEnd;
    a.enc->write(s.pos);
    a.savedPos = s.pos;
    return;
  }

  // Terputus saat bergerak: pakai catatan terakhir. 16 bit atasnya dari posisi sebelum bergerak.
  if (recover)
  {
    delay(SETTLE_MS); // mungkin masih meluncur
    a.enc->write(s.pos + (int16_t)(ckLow - (uint16_t)s.pos));
    a.posKnown = true;
    addApprox(a);
    saveAct(a);
    return;
  }
  a.lostWhy = s.clean == CLEAN_LOST ? 1 : 2;
  setClean(a, CLEAN_LOST); // gerakan berikutnya tidak dicatat, jadi catatan lama jangan pernah dipakai
}

// ============================ relay ===========================
void relayWrite(uint8_t pin, bool on)
{
  digitalWrite(pin, (on == RELAY_ACTIVE_HIGH) ? HIGH : LOW);
}

void relayOff(Act &a)
{
  relayWrite(a.pinExt, false);
  relayWrite(a.pinRet, false);
  if (a.dir == 0)
    return;
  a.offMs = millis();
  a.atEnd = a.offMs - a.lastMoveMs >= END_MS ? a.dir : 0;
  a.lastDir = a.dir;
  a.dir = 0;
  a.state = SETTLE;
}

// Hanya dipanggil setelah SETTLE selesai, jadi tidak pernah langsung balik arah.
void relayOn(Act &a, int8_t d)
{
  if (a.cleanSaved)
  {
    // sebelum bergerak: catatan pertama dulu, baru tanda "bergerak"
    bool ck = ckUsable(a);
    if (ck)
    {
      while (a.ckPut < sizeof(a.ckBuf))
        ckPump(a);
      long c = a.enc->read();
      ckStart(a, c, c);
      while (a.ckPut < sizeof(a.ckBuf))
        ckPump(a);
    }
    setClean(a, ck ? CLEAN_MOVING : CLEAN_LOST);
    a.cleanSaved = false;
  }
  a.onMs = a.lastMoveMs = millis();
  a.onCount = a.lastCount = a.enc->read();
  a.pauseMs = 0;
  a.saveDue = false;
  a.dir = d;
  a.state = RUN;
  relayWrite(d > 0 ? a.pinExt : a.pinRet, true);
  say(a, d > 0 ? F("DORONG (spasi = stop)") : F("TARIK (spasi = stop)"));
}

void actStop(Act &a)
{
  a.want = 0;
  relayOff(a);
}

void actStart(Act &a, int8_t d)
{
  if (a.want == d)
    return; // tombol ditahan
  if (acts[a.name == '1' ? 1 : 0].state != IDLE)
  {
    say(a, F("ditolak, aktuator lain masih jalan (spasi dulu)"));
    return;
  }
  if (a.heat > HEAT_LIMIT_MS - HEAT_RESERVE_MS)
  {
    say(a, F("!! harus istirahat (duty cycle), coba lagi nanti"));
    return;
  }
  relayOff(a); // ganti arah: berhenti dulu, update() yang menyalakan lagi
  a.want = d;
}

void update(Act &a, float dt)
{
  unsigned long now = millis();
  long c = a.enc->read();
  if (labs(c - a.lastCount) >= STALL_COUNT)
  {
    if (a.dir != 0)
      a.pauseMs = max(a.pauseMs, now - a.lastMoveMs);
    a.lastCount = c;
    a.lastMoveMs = now;
  }

  if (a.dir == 0)
    a.heat = max(0.0, a.heat - dt * COOL_RATIO);
  else
  {
    a.heat += dt;
    if (a.heat >= HEAT_LIMIT_MS)
    {
      actStop(a);
      say(a, F("!! batas 2 menit tercapai, berhenti untuk lindungi motor"));
    }
    else if (now - a.lastMoveMs > STALL_MS)
    {
      actStop(a);
      say(a, F("hall diam 2 detik: sudah mentok (kalau belum: cek motor / kabel hall)"));
    }
  }

  if (a.state == SETTLE && now - a.offMs >= SETTLE_MS)
  {
    long moved = c - a.onCount;
    if (!calibrated(a) && labs(moved) >= 5)
      a.sign = (moved > 0) == (a.lastDir > 0) ? 1 : -1;
    a.state = IDLE;
    if (a.want == 0)
    {
      a.saveDue = true;
      tag(a);
      Serial.print(a.atEnd ? F("berhenti (mentok) di ") : F("berhenti di "));
      printPos(a);
      tag(a);
      Serial.print(F("jeda hall terlama saat jalan: "));
      Serial.print(a.pauseMs);
      Serial.println(F(" ms"));
    }
  }
  if (a.state == IDLE && a.want != 0)
    relayOn(a, a.want);
}

// ========================== kalibrasi =========================
void markPoint(Act &a, bool is100)
{
  long c = a.enc->read();
  if (calibrated(a))
  {
    // Jarak 0-100 % sudah diketahui: cukup cocokkan hitungan dengan titik ini.
    bool wantEnd = is100 ? a.end100 : a.end0;
    if (wantEnd && a.atEnd == 0)
    {
      say(a, F("DITOLAK titik ini dulu ditandai saat mentok: jalankan sampai mentok dulu (atau r untuk ulang dari awal)"));
      return;
    }
    if (wantEnd && ((a.atEnd * a.sign > 0) == (a.m100 > a.m0)) != is100)
    {
      say(a, is100 ? F("DITOLAK ini ujung 0 %, pakai z") : F("DITOLAK ini ujung 100 %, pakai f"));
      return;
    }
    a.enc->write(is100 ? a.m100 : a.m0);
    a.lastCount = a.enc->read();
    a.posKnown = true;
    a.approx = 0;
    saveAct(a);
    tag(a);
    Serial.print(F("posisi dicocokkan dan tersimpan, sekarang "));
    printPos(a);
    return;
  }
  if ((is100 ? a.has0 : a.has100) && labs(c - (is100 ? a.m0 : a.m100)) < MIN_SPAN)
  {
    say(a, F("DITOLAK 0 % dan 100 % terlalu dekat, gerakkan dulu ke titik satunya"));
    return;
  }
  if (is100)
  {
    a.m100 = c;
    a.has100 = true;
    a.end100 = a.atEnd != 0;
  }
  else
  {
    a.m0 = c;
    a.has0 = true;
    a.end0 = a.atEnd != 0;
  }
  updateLimits(a);
  saveAct(a);
  say(a, is100 ? F("100 % tersimpan") : F("0 % tersimpan"));
  say(a, calibrated(a) ? F("KALIBRASI LENGKAP") : is100 ? F("lanjut ke titik 0 %, lalu z") : F("lanjut ke titik 100 %, lalu f"));
}

void resetCal(Act &a)
{
  a.has0 = a.has100 = false;
  a.sign = 0;
  a.posKnown = true;
  a.approx = 0;
  saveAct(a);
  say(a, F("kalibrasi dihapus"));
}

// =========================== serial ===========================
void printHelp()
{
  Serial.println(F("1 / 2 = pilih aktuator | w = dorong | s = tarik | spasi = STOP | p = status"));
  Serial.println(F("z = posisi ini 0 % | f = posisi ini 100 % | r = hapus kalibrasi"));
}

void printStatus()
{
  for (uint8_t i = 0; i < 2; i++)
  {
    const Act &a = acts[i];
    tag(a);
    if (!calibrated(a))
      Serial.print(F("belum kalibrasi, "));
    else if (!a.posKnown)
      Serial.print(F("terkalibrasi tapi POSISI HILANG (cocokkan: s sampai mentok, spasi, z), "));
    else if (a.approx > 0)
      Serial.print(F("terkalibrasi, posisi perkiraan (cocokkan: s sampai mentok, spasi, z), "));
    else
      Serial.print(F("terkalibrasi, "));
    printPos(a);
  }
}

void handleKey(char k)
{
  k = tolower(k);
  switch (k)
  {
  case '\r':
  case '\n':
    return;
  case ' ':
  case 'x':
    actStop(acts[0]);
    actStop(acts[1]);
    Serial.println(F("STOP SEMUA"));
    return;
  case '1':
  case '2':
    sel = k - '0';
    Serial.print(F("> aktuator "));
    Serial.print(sel);
    Serial.println(F(" dipilih"));
    return;
  case 'p':
    printStatus();
    return;
  case 'w':
  case 's':
  case 'z':
  case 'f':
  case 'r':
    break;
  default:
    printHelp();
    return;
  }
  if (sel == 0)
  {
    Serial.println(F("pilih dulu: 1 atau 2"));
    return;
  }
  Act &a = acts[sel - 1];
  if (k == 'w' || k == 's')
    actStart(a, k == 'w' ? +1 : -1);
  else if (acts[0].state != IDLE || acts[1].state != IDLE)
    say(a, F("ditolak, masih bergerak (spasi, tunggu berhenti)"));
  else if (k == 'r')
    resetCal(a);
  else
    markPoint(a, k == 'f');
}

// --------------------------------------------------------------
void initAct(Act &a, char name, uint8_t pe, uint8_t pr, Encoder *e, int ee)
{
  a.name = name;
  a.pinExt = pe;
  a.pinRet = pr;
  a.enc = e;
  a.eeAddr = ee;
  relayWrite(pe, false);
  relayWrite(pr, false); // set level dulu, baru jadi output
  pinMode(pe, OUTPUT);
  pinMode(pr, OUTPUT);
}

unsigned long lastTick = 0, lastPrint = 0;

void setup()
{
  digitalWrite(SOL_PIN, SOL_OFF_LVL); // level OFF dulu, baru jadi output
  pinMode(SOL_PIN, OUTPUT);

  // alamat 0-63 dipakai firmware lama (backup/main_positioning.cpp)
  initAct(acts[0], '1', A1_EXT, A1_RET, &enc1, 64);
  initAct(acts[1], '2', A2_EXT, A2_RET, &enc2, 96);
  for (uint8_t i = 0; i < 2; i++) // setelah semua relay pasti OFF
  {
    loadAct(acts[i]);
    acts[i].lastCount = acts[i].enc->read();
  }

  Serial.begin(115200);
  Serial.println(F("Nano gimbal: KALIBRASI"));
  printHelp();
  printStatus();
  lastTick = millis();
}

void loop()
{
  while (Serial.available())
    handleKey(Serial.read());
  ckPump(acts[0]);
  ckPump(acts[1]);

  unsigned long now = millis();
  if (now != lastTick)
  {
    float dt = now - lastTick;
    lastTick = now;
    update(acts[0], dt);
    update(acts[1], dt);
    ckUpdate(acts[0], acts[0].enc->read());
    ckUpdate(acts[1], acts[1].enc->read());
    savePending();
  }

  if (now - lastPrint >= 500)
  {
    lastPrint = now;
    for (uint8_t i = 0; i < 2; i++)
      if (acts[i].dir != 0)
      {
        Serial.print(F("  "));
        tag(acts[i]);
        printPos(acts[i]);
      }
  }
}
