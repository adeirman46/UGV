/*
  Arduino Nano -> gimbal antena: hanya terima posisi dalam persen (Serial 115200)

    20 30 + Enter   linear 1 ke 20 %, linear 2 ke 30 %  (PCT_MIN-PCT_MAX, desimal pakai titik)
                    Boleh dikirim lagi selagi bergerak: target langsung diganti.
    x               STOP darurat, tanpa Enter

  BALASAN
    SIAP                 Nano selesai menyala (membuka port serial me-reset Nano, tunggu baris ini)
    TARGET 20.0 30.0     perintah diterima
    SELESAI 20.1 29.9    selesai, dengan posisi sebenarnya
    DITOLAK ...          perintah tidak dijalankan
    BATAL                gerakan dihentikan sebelum selesai
    (baris yang diawali dua spasi hanya info)

  JALAN BARENGAN
    Tiap motor butuh waktu berbeda dari relay ON sampai benar-benar jalan. Waktu itu diukur dari hall di
    setiap gerakan dan disimpan, lalu motor yang lebih lama bereaksi dinyalakan lebih dulu, supaya keduanya
    mulai jalan di saat yang sama. Relay tidak bisa mengatur kecepatan: kalau jaraknya beda, yang lebih
    dekat selesai lebih dulu.

  Kalibrasi 0 % / 100 % dibaca dari EEPROM, hasil calibration.cpp. Firmware ini tidak bisa mengubah
  atau menghapusnya. Format EEPROM harus sama di kedua file: kalau struct Saved, MAGIC, atau
  CK_* diubah di satu file, ubah juga di file lainnya.

  Posisi disimpan setiap berhenti dan dicatat tiap CK_MS selama bergerak, jadi tetap ada walaupun
  Nano dicabut di tengah gerakan (lalu berstatus "perkiraan": bisa meleset sedikit).
  Jangan gerakkan aktuator dengan firmware wasd.cpp: gerakannya tidak tersimpan.

  Pin: aktuator 1 extend D6, retract D7, hall D2 D4 | aktuator 2 extend D8, retract D9, hall D3 D5
       solenoid D10, selalu OFF di firmware ini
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

// Perintah persen: true = dua aktuator jalan bersamaan, false = aktuator 1 dulu baru 2.
// Bersamaan hanya aman karena tiap aktuator punya DC-DC sendiri (~29 A per aktuator di beban penuh).
// Kalau nanti keduanya memakai satu DC-DC 30 A, ubah ke false.
const bool BOTH_TOGETHER = true;
const int MAX_LAG = 1000;             // batas waktu reaksi motor yang dipelajari, ms
const int LAG_SAVE_MS = 20;           // perubahan lebih kecil dari ini tidak disimpan ulang ke EEPROM

// Perintah persen hanya diterima di rentang ini (aktuator 1 dan 2).
const float PCT_MIN = 5.0;
const float PCT_MAX = 35.0;

const float TOL_PCT = 0.5;            // dianggap sampai kalau selisih <= ini
const long TOL_MIN_COUNT = 4;         // batas bawah toleransi, dalam count
const uint8_t MAX_TRIES = 5;          // koreksi maksimum per target
const float END_MARGIN_PCT = 4.0;     // jarak aman dari ujung, % dari jarak kedua titik
const unsigned long SETTLE_MS = 300;  // tunggu benar-benar diam (juga jeda sebelum ganti arah)
const unsigned long MIN_ON_MS = 40;   // relay minimal ON selama ini
// Motor bisa jeda sesaat di awal walaupun relay ON, jadi jangan cepat-cepat dimatikan (250 ms terbukti
// memotong start aktuator 1).
const unsigned long STALL_MS = 2000;  // relay ON tapi hall diam selama ini = tersendat
const uint8_t MAX_STALL = 2;          // tersendat berturut-turut sebanyak ini = menyerah
const long RUN_COUNT = 50;            // sudah bergerak sejauh ini = benar-benar jalan (lin 1: ~20 count lalu jeda dulu)
const long STALL_COUNT = 3;           // perubahan lebih kecil dari ini dianggap noise
const long WRONG_WAY_COUNT = 30;      // hall menjauh dari arah seharusnya

// Jarak meluncur setelah relay OFF, dalam count. Dipelajari otomatis per arah.
const int START_LEAD = 20;
const int MAX_LEAD = 400;
const unsigned long LEARN_MS = 300;   // hanya belajar dari gerakan yang sempat penuh kecepatannya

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
  MOVE,  // menuju targetPct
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
  bool end0, end100; // titik itu ditandai di ujung (aktuator berhenti sendiri)
  long c0, c100;     // count di 0 % dan 100 %, dihitung dari m0 / m100
  int8_t sign;     // +1 count naik saat extend, -1 turun, 0 belum tahu
  bool posKnown;   // count masih cocok dengan c0 / c100
  int lead[2];     // [0] retract, [1] extend
  int lag[2];      // ms dari relay ON sampai benar-benar jalan, per arah seperti lead, -1 = belum tahu
  bool cleanSaved; // EEPROM.clean == 1
  bool saveDue;    // sudah berhenti, tinggal disimpan (lihat savePending)
  long savedPos;   // count yang terakhir tersimpan
  uint8_t approx;  // berapa kali posisi jadi perkiraan sejak ditepatkan
  bool hallDead;   // 2x relay ON tanpa satu pun pulsa hall
  uint8_t stallTry; // berapa kali berturut-turut tersendat pada perintah ini
  bool stallStop;  // gerakan terakhir berhenti karena tersendat, bukan karena relay OFF
  bool retry;      // sedang menunggu untuk dicoba lagi setelah tersendat
  uint8_t lostWhy; // alasan posisi hilang, lihat printLostWhy

  // catatan posisi selama bergerak
  uint8_t ckIdx, ckSeq;    // tempat dan nomor urut terakhir
  uint8_t ckBuf[4], ckPut; // isi yang sedang ditulis, ckPut = byte yang sudah tertulis
  long ckCount, ckVal;     // count dan nilai pada catatan terakhir
  unsigned long ckMs;

  // gerakan
  State state;
  int8_t dir, lastDir; // arah relay: +1 extend, -1 retract, 0 off
  int8_t atEnd;        // gerakan terakhir berhenti sendiri ke arah ini (0 = tidak)
  bool hasTarget;
  bool started;        // relay sudah pernah ON pada perintah ini
  bool running;        // gerakan ini sudah lewat RUN_COUNT
  unsigned long runMs; // kapan mulai jalan pada perintah ini, 0 = belum
  int lagNow;          // waktu reaksi pada perintah ini
  float targetPct;
  uint8_t tries;
  unsigned long onMs, offMs, lastMoveMs;
  long onCount, offCount, lastCount;
  float heat;
};

Act acts[2];
void addApprox(Act &a) { if (a.approx < 250) a.approx++; }
Act &otherOf(const Act &a) { return acts[a.name == '1' ? 1 : 0]; }
bool moveCmd = false; // perintah persen sedang dikerjakan

// ========================= pembantu ===========================
bool calibrated(const Act &a) { return a.has0 && a.has100 && a.sign != 0; }
bool ready(const Act &a) { return calibrated(a) && a.posKnown; }
float pctOf(const Act &a, long c) { return (c - a.c0) * 100.0 / (a.c100 - a.c0); }
long countAt(const Act &a, float pct) { return a.c0 + lround((a.c100 - a.c0) * (pct / 100.0)); }

void updateLimits(Act &a)
{
  long margin = a.has0 && a.has100 ? lround((a.m100 - a.m0) * (END_MARGIN_PCT / 100.0)) : 0;
  a.c0 = a.m0 + (a.end0 ? margin : 0);
  a.c100 = a.m100 - (a.end100 ? margin : 0);
}

long tolCount(const Act &a)
{
  long t = lround(labs(a.c100 - a.c0) * (TOL_PCT / 100.0));
  return max(t, TOL_MIN_COUNT);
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

void printPos(const Act &a, long c)
{
  if (ready(a))
  {
    Serial.print(pctOf(a, c), 1);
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

// --- waktu reaksi motor ---
// Disimpan di 4 byte setelah Saved (nilai / 4 dan kebalikannya, per arah). Tidak dipakai calibration.cpp.
const int LAG_OFFSET = 28;
static_assert(sizeof(Saved) <= LAG_OFFSET, "Saved menimpa waktu reaksi motor");

int readLag(const Act &a, uint8_t d)
{
  uint8_t v = EEPROM.read(a.eeAddr + LAG_OFFSET + d * 2);
  uint8_t inv = EEPROM.read(a.eeAddr + LAG_OFFSET + d * 2 + 1);
  return v == (uint8_t)~inv ? v * 4 : -1;
}

void saveLag(const Act &a)
{
  for (uint8_t d = 0; d < 2; d++)
  {
    int old = readLag(a, d);
    if (a.lag[d] < 0 || (old >= 0 && abs(a.lag[d] - old) < LAG_SAVE_MS))
      continue;
    uint8_t v = a.lag[d] / 4;
    EEPROM.update(a.eeAddr + LAG_OFFSET + d * 2, v);
    EEPROM.update(a.eeAddr + LAG_OFFSET + d * 2 + 1, ~v);
  }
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
      saveLag(acts[i]);
    }
}

void loadAct(Act &a)
{
  a.has0 = a.has100 = false;
  a.sign = 0;
  a.atEnd = 0;
  a.lead[0] = a.lead[1] = START_LEAD;
  a.lag[0] = readLag(a, 0);
  a.lag[1] = readLag(a, 1);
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

void printLostWhy(const Act &a)
{
  if (a.lostWhy == 1)
    Serial.print(F("(sudah hilang sebelum mati) "));
  else if (a.lostWhy == 2)
    Serial.print(F("(Nano mati saat bergerak, catatan tidak ada) "));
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
  a.lastDir = a.dir;
  a.dir = 0;
  a.offMs = millis();
  a.offCount = a.enc->read();
  if (labs(a.offCount - a.onCount) >= STALL_COUNT)
    a.hallDead = false;
  a.state = SETTLE;
}

// Tandai "bergerak" di EEPROM sebelum relay ON (~17 ms). Dipisah dari relayOn supaya kedua aktuator bisa
// disiapkan dulu, lalu relaynya menyala di saat yang sama.
void prepareRun(Act &a)
{
  if (!a.cleanSaved)
    return;
  // catatan pertama dulu, baru tanda "bergerak"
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

// Hanya dipanggil saat relay OFF dan sudah diam (SETTLE selesai), jadi tidak pernah langsung balik arah.
void relayOn(Act &a, int8_t d)
{
  if (a.dir != 0)
    return;
  prepareRun(a);
  a.onMs = a.lastMoveMs = millis();
  a.onCount = a.lastCount = a.enc->read();
  a.dir = d;
  a.atEnd = 0;
  a.stallStop = a.retry = false;
  a.started = true;
  a.running = false;
  a.saveDue = false;
  relayWrite(d > 0 ? a.pinExt : a.pinRet, true);
}

void cancelAll()
{
  for (uint8_t i = 0; i < 2; i++)
  {
    Act &a = acts[i];
    a.hasTarget = false;
    a.retry = false;
    if (a.dir != 0)
      relayOff(a);
    else if (a.state == MOVE)
      a.state = a.cleanSaved ? IDLE : SETTLE; // di antara dua koreksi: posisi belum disimpan
  }
  if (moveCmd)
    Serial.println(F("BATAL"));
  moveCmd = false;
}

// ========================= gerak persen =======================
void gotoPct(float p1, float p2)
{
  bool ok = true;
  for (uint8_t i = 0; i < 2; i++)
  {
    const Act &a = acts[i];
    if (!calibrated(a))
    {
      say(a, F("belum kalibrasi (jalankan calibration.cpp dulu)"));
      ok = false;
    }
    else if (!a.posKnown)
    {
      say(a, F("posisi hilang, tepatkan lagi dengan calibration.cpp"));
      ok = false;
    }
    else if (a.hallDead)
    {
      say(a, F("hall tidak terbaca saat relay ON: cek supply motor / relay / kabel hall, lalu reset Nano"));
      ok = false;
    }
  }
  if (!ok)
  {
    Serial.println(F("DITOLAK tidak ada yang digerakkan"));
    return;
  }
  acts[0].targetPct = p1;
  acts[1].targetPct = p2;
  for (uint8_t i = 0; i < 2; i++)
  {
    acts[i].hasTarget = true;
    acts[i].tries = 0;
    acts[i].stallTry = 0;
    acts[i].started = false;
    acts[i].runMs = 0;
  }
  moveCmd = true;
  Serial.print(F("TARGET "));
  Serial.print(p1, 1);
  Serial.print(' ');
  Serial.println(p2, 1);
}

void startTargets()
{
  if (!moveCmd)
    return;
  for (uint8_t i = 0; i < 2; i++)
  {
    Act &a = acts[i];
    if (!a.hasTarget || a.state != IDLE || (!BOTH_TOGETHER && otherOf(a).state != IDLE))
      continue;
    if (a.heat > HEAT_LIMIT_MS - HEAT_RESERVE_MS)
    {
      say(a, F("harus istirahat (duty cycle), coba lagi nanti"));
      cancelAll();
      return;
    }
    a.state = MOVE;
  }
  if (acts[0].state != IDLE || acts[1].state != IDLE)
    return;
  moveCmd = false;
  if (acts[0].runMs != 0 && acts[1].runMs != 0)
  {
    Serial.print(F("  selisih mulai jalan "));
    Serial.print(labs((long)(acts[0].runMs - acts[1].runMs)));
    Serial.print(F(" ms (reaksi motor "));
    Serial.print(acts[0].lagNow);
    Serial.print(F(" dan "));
    Serial.print(acts[1].lagNow);
    Serial.println(F(" ms)"));
  }
  Serial.print(F("SELESAI "));
  Serial.print(pctOf(acts[0], acts[0].enc->read()), 1);
  Serial.print(' ');
  Serial.println(pctOf(acts[1], acts[1].enc->read()), 1);
}

void finishTarget(Act &a, long c, bool onTarget)
{
  a.hasTarget = false;
  a.state = IDLE;
  if (!a.cleanSaved)
    a.saveDue = true;
  tag(a);
  Serial.print(onTarget ? F("sampai ") : F("!! kurang tepat, berhenti di "));
  Serial.print(pctOf(a, c), 1);
  Serial.print(F(" % (target "));
  Serial.print(a.targetPct, 1);
  Serial.println(F(" %)"));
}

// ======================== mulai barengan ======================
// Waktu reaksi motor untuk arah d. Belum pernah diukur di arah itu: pakai arah satunya. -1 = belum tahu.
int lagOf(const Act &a, int8_t d)
{
  int v = a.lag[d > 0];
  return v >= 0 ? v : a.lag[d <= 0];
}

// Motor satunya bereaksi lebih lama dan baru saja dinyalakan: a menunggu selisihnya.
bool holdStart(const Act &a, int8_t d)
{
  const Act &o = otherOf(a);
  int mine = lagOf(a, d), theirs = lagOf(o, o.dir);
  return o.dir != 0 && !o.running && mine >= 0 && theirs > mine &&
         millis() - o.onMs < (unsigned long)(theirs - mine);
}

// Satu-satunya tempat relay dinyalakan.
void startMotors()
{
  int8_t need[2] = {0, 0};
  for (uint8_t i = 0; i < 2; i++)
  {
    Act &a = acts[i];
    if (a.state != MOVE || a.dir != 0)
      continue;
    long c = a.enc->read();
    long err = countAt(a, a.targetPct) - c;
    if (labs(err) <= tolCount(a))
      finishTarget(a, c, true);
    else
      need[i] = err > 0 ? a.sign : -a.sign;
  }
  if (need[0] == 0 && need[1] == 0)
    return;
  // Perintah baru datang saat yang satunya masih meluncur: tunggu sampai diam (maks SETTLE_MS), lalu bareng.
  for (uint8_t i = 0; i < 2; i++)
    if (acts[i].state == SETTLE && acts[i].hasTarget && !acts[i].started)
      return;

  for (uint8_t i = 0; i < 2; i++)
    if (need[i] != 0)
      prepareRun(acts[i]);
  uint8_t slow = lagOf(acts[1], need[1]) > lagOf(acts[0], need[0]) ? 1 : 0;
  for (uint8_t k = 0; k < 2; k++)
  {
    uint8_t i = k == 0 ? slow : 1 - slow;
    if (need[i] != 0 && !holdStart(acts[i], need[i]))
      relayOn(acts[i], need[i]);
  }
}

// ========================= state machine ======================
void learnFromRun(Act &a, long c)
{
  if (a.offMs - a.onMs >= LEARN_MS && !a.stallStop) // tersendat / di ujung: tidak ada luncuran
  {
    int &lead = a.lead[a.lastDir > 0];
    lead = constrain((lead + labs(c - a.offCount) + 1) / 2, 0L, (long)MAX_LEAD);
  }
}

void loseAct(Act &a)
{
  a.posKnown = false;
  a.lostWhy = 0;
  setClean(a, CLEAN_LOST);
}

// Relay ON tapi hall tidak berubah lagi: matikan, tunggu SETTLE_MS, lalu coba lagi ke arah yang sama.
// Hitungan hall tetap benar selama hall masih terbaca, jadi posisi tidak pernah dihapus di sini.
void stalled(Act &a)
{
  long moved = labs(a.lastCount - a.onCount);
  // Dua kali tanpa satu pun pulsa: supply motor mati, atau kabel hall putus (motor jalan tanpa
  // terhitung). Jangan diteruskan.
  bool dead = a.stallTry > 0 && moved == 0;
  a.stallTry++;
  tag(a);
  Serial.print(F("!! tersendat "));
  Serial.print(a.stallTry);
  Serial.print('/');
  Serial.print(MAX_STALL);
  Serial.print(F(": bergerak "));
  Serial.print(moved);
  Serial.print(F(" count dalam "));
  Serial.print(a.lastMoveMs - a.onMs);
  Serial.println(F(" ms, lalu diam padahal relay ON"));
  if (!dead && a.stallTry < MAX_STALL)
  {
    relayOff(a);
    a.stallStop = a.retry = true;
    return;
  }
  cancelAll();
  a.stallStop = true;
  a.hallDead = dead;
  addApprox(a);
  say(a, dead ? F("!! BERHENTI: hall tidak berubah sama sekali. Cek supply motor / relay / kabel hall. Posisi tetap disimpan")
              : F("!! BERHENTI: motor tersendat terus. Cek DC-DC / kabel motor / relay / mekanik. Posisi tetap disimpan"));
}

void update(Act &a, float dt)
{
  unsigned long now = millis();
  long c = a.enc->read();
  if (labs(c - a.lastCount) >= STALL_COUNT)
  {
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
      cancelAll();
      say(a, F("!! batas 2 menit tercapai, berhenti untuk lindungi motor"));
      return;
    }
    if (!a.running && labs(a.lastCount - a.onCount) >= RUN_COUNT)
    {
      a.running = true;
      a.stallTry = 0;
      int lag = min(now - a.onMs, (unsigned long)MAX_LAG);
      int &avg = a.lag[a.dir > 0];
      avg = avg < 0 ? lag : (avg + lag) / 2;
      if (a.runMs == 0)
      {
        a.runMs = now;
        a.lagNow = lag;
      }
    }
    if (now - a.lastMoveMs > STALL_MS)
    {
      stalled(a);
      return;
    }
    if (ready(a) && (c - a.onCount) * a.dir * a.sign < -WRONG_WAY_COUNT)
    {
      cancelAll();
      loseAct(a);
      say(a, F("!! arah hall terbalik dari saat kalibrasi (kabel berubah?). Posisi HILANG, cek kabel lalu jalankan calibration.cpp"));
      return;
    }
  }

  switch (a.state)
  {
  case IDLE:
    if (a.cleanSaved && labs(c - a.savedPos) >= IDLE_SAVE_COUNT && now - a.lastMoveMs >= IDLE_SAVE_MS)
      a.saveDue = true;
    break;

  case MOVE:
  {
    if (a.dir == 0)
      break; // dinyalakan oleh startMotors
    long err = countAt(a, a.targetPct) - c;
    int8_t need = err > 0 ? a.sign : -a.sign;
    if ((need != a.dir || labs(err) <= a.lead[a.dir > 0]) && now - a.onMs >= MIN_ON_MS)
      relayOff(a);
    break;
  }

  case SETTLE:
    if (now - a.offMs < SETTLE_MS)
      break;
    learnFromRun(a, c);
    if (a.hasTarget)
    {
      bool onTarget = labs(countAt(a, a.targetPct) - c) <= tolCount(a);
      if (onTarget || (a.tries >= MAX_TRIES && !a.retry))
        finishTarget(a, c, onTarget);
      else
      {
        if (!a.retry) // tersendat dihitung sendiri di stallTry
          a.tries++;
        a.state = MOVE;
      }
      break;
    }
    a.state = IDLE;
    a.saveDue = true;
    tag(a);
    Serial.print(F("berhenti di "));
    printPos(a, c);
    break;
  }
}

// =========================== serial ===========================
char line[24];
uint8_t lineLen = 0;
bool lineBad = false; // abaikan sisa baris sampai Enter

void printStatus()
{
  for (uint8_t i = 0; i < 2; i++)
  {
    const Act &a = acts[i];
    tag(a);
    if (!calibrated(a))
      Serial.print(F("belum kalibrasi (jalankan calibration.cpp dulu), "));
    else if (!a.posKnown)
    {
      Serial.print(F("POSISI HILANG "));
      printLostWhy(a);
      Serial.print(F("(tepatkan dengan calibration.cpp), "));
    }
    else if (a.approx > 0)
    {
      Serial.print(F("terkalibrasi, posisi perkiraan "));
      Serial.print(a.approx);
      Serial.print(F("x, "));
    }
    else
      Serial.print(F("terkalibrasi, "));
    printPos(a, a.enc->read());
  }
}

void handleLine()
{
  line[lineLen] = 0;
  char *e1, *e2;
  double p1 = strtod(line, &e1);
  double p2 = strtod(e1, &e2);
  bool ok = e1 != line && *e1 == ' ' && e2 != e1;
  while (*e2 == ' ')
    e2++;
  if (!ok || *e2 != 0)
    Serial.println(F("DITOLAK format: 20 30 (dua angka, dipisah spasi)"));
  else if (p1 < PCT_MIN || p1 > PCT_MAX || p2 < PCT_MIN || p2 > PCT_MAX)
  {
    Serial.print(F("DITOLAK persen harus "));
    Serial.print(PCT_MIN, 0);
    Serial.print(F(" sampai "));
    Serial.println(PCT_MAX, 0);
  }
  else
    gotoPct(p1, p2);
}

void onChar(char ch)
{
  if (ch == 'x' || ch == 'X') // STOP selalu diproses, juga di tengah baris
  {
    lineLen = 0;
    lineBad = false;
    cancelAll();
    Serial.println(F("STOP"));
  }
  else if (ch == '\r' || ch == '\n')
  {
    if (lineBad)
      Serial.println(F("DITOLAK format: 20 30 (dua angka, dipisah spasi)"));
    else if (lineLen)
      handleLine();
    lineLen = 0;
    lineBad = false;
  }
  else if (ch == '\b' || ch == 127)
  {
    if (lineLen)
      lineLen--;
  }
  else if ((isdigit(ch) || ch == '.' || ch == ' ') && lineLen < sizeof(line) - 1)
    line[lineLen++] = ch;
  else
    lineBad = true;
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
  Serial.println(F("Nano gimbal: kirim \"linear1 linear2\" dalam persen, misal 20 30 + Enter (x = stop)"));
  printStatus();
  Serial.println(F("SIAP"));
  lastTick = millis();
}

void loop()
{
  while (Serial.available())
    onChar(Serial.read());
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
    startMotors();
    savePending(); // sebelum SELESAI dikirim
    startTargets();
  }

  if (now - lastPrint >= 500)
  {
    lastPrint = now;
    for (uint8_t i = 0; i < 2; i++)
      if (acts[i].dir != 0)
      {
        Serial.print(F("  "));
        tag(acts[i]);
        printPos(acts[i], acts[i].enc->read());
      }
  }
}
