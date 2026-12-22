/*
  Arduino Nano -> gimbal antena: terima posisi dalam persen
    kirim "20 30" + Enter  ->  aktuator 1 ke 20 %, aktuator 2 ke 30 %

  Pin dan relay sama dengan src/main.cpp (kalau diubah di sana, ubah juga di sini).
    Aktuator 1: extend D6, retract D7, hall A D2, hall B D4
    Aktuator 2: extend D8, retract D9, hall A D3, hall B D5
    Solenoid  : D10, selalu OFF di firmware ini

  KALIBRASI (sekali saja, tersimpan di EEPROM)
    1. 1w / 1s   gerakkan aktuator 1 ke batas pertama
    2. 1z        posisi ini = 0 %
    3. 1w / 1s   gerakkan ke batas kedua
    4. 1f        posisi ini = 100 %
    5. ulangi untuk aktuator 2: 2w 2s 2z 2f
    Batas boleh dipilih dengan dua cara:
      - stop dengan spasi: titik itu dipakai apa adanya
      - dibiarkan sampai berhenti sendiri di ujung: 0 % / 100 % digeser masuk END_MARGIN_PCT,
        supaya perintah persen tidak pernah mentok

  PERINTAH (Serial 115200)
    20 30 + Enter   aktuator 1 ke 20 %, aktuator 2 ke 30 % (PCT_MIN-PCT_MAX, desimal pakai titik)
                    Boleh dikirim lagi selagi bergerak: target langsung diganti.
    1w 1s 2w 2s     gerak manual, terus sampai spasi. Setelah dikalibrasi berhenti di 0 % / 100 %.
    1z 1f 2z 2f     tandai 0 % / 100 %
    1r 2r           hapus kalibrasi
    spasi atau x    STOP SEMUA. (Di tengah mengetik angka, spasi = pemisah: tekan 2x atau pakai x.)
    p               status

  BALASAN untuk program pengirim
    SIAP                 Nano selesai menyala (membuka port serial me-reset Nano, tunggu baris ini)
    TARGET 20.0 30.0     perintah diterima
    SELESAI 20.1 29.9    selesai, dengan posisi sebenarnya
    DITOLAK ...          perintah tidak dijalankan
    BATAL                gerakan dihentikan sebelum selesai

  POSISI KALAU ADA GANGGUAN
    Hall hanya menghitung pulsa, jadi posisi disimpan ke EEPROM setiap aktuator berhenti,
    dan selama bergerak dicatat tiap CK_MS.
    - Nano mati / reset di tengah gerakan: posisi dipulihkan dari catatan itu.
    - Aktuator berhenti sendiri padahal relay ON (relay lepas sesaat, DC-DC, beban, kabel hall):
      posisi dari hall tetap dipakai.
    Dua kejadian ini membuat status "posisi perkiraan". Melesetnya kecil tapi bisa menumpuk, jadi
    setelah MAX_APPROX kali berturut-turut posisi dianggap HILANG.
    Selama "posisi perkiraan" gerak manual tidak dibatasi 0-100 %, supaya bisa ke ujung untuk
    menepatkan lagi: jalankan sampai berhenti sendiri di ujung lalu z (ujung 0 %) atau f (ujung 100 %).

    Posisi HILANG (perintah persen ditolak) kalau:
      - sudah MAX_APPROX kali perkiraan berturut-turut
      - dua kali berturut-turut relay ON tapi aktuator sama sekali tidak bergerak
      - Nano mati di tengah gerakan dan catatannya tidak ada / tidak masuk akal
    Alasannya ditampilkan di status (p). Memulihkannya (TIDAK perlu dilepas / kalibrasi ulang):
      gerakkan manual ke titik yang dulu ditandai 0 % lalu 1z, ATAU 100 % lalu 1f
      (kalau dulu ditandai di ujung: jalankan sampai berhenti sendiri di ujung itu).

    PENTING: wasd.cpp tidak menyimpan posisi. Kalau aktuator digerakkan dengan firmware itu,
    posisi yang tersimpan di sini jadi salah tanpa terdeteksi. Hapus (1r 2r) dan kalibrasi ulang.

  EEPROM tahan sekitar 50.000 gerakan per aktuator (2 tulis per gerakan). Catatan selama bergerak
  memakai CK_SLOTS tempat bergantian, jadi tahan lebih dari 100 jam gerakan.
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
const unsigned long STAGGER_MS = 300; // jeda start kedua motor, supaya gangguan listriknya tidak bertumpuk

// Perintah persen hanya diterima di rentang ini (aktuator 1 dan 2). Gerak manual tidak dibatasi ini.
const float PCT_MIN = 5.0;
const float PCT_MAX = 35.0;

const float TOL_PCT = 0.5;            // dianggap sampai kalau selisih <= ini
const long TOL_MIN_COUNT = 4;         // batas bawah toleransi, dalam count
const uint8_t MAX_TRIES = 5;          // koreksi maksimum per target
const long MIN_SPAN = 200;            // jarak minimum 0 % - 100 %, dalam count
const float END_MARGIN_PCT = 4.0;     // jarak aman dari ujung, % dari jarak kedua titik
const unsigned long SETTLE_MS = 300;  // tunggu benar-benar diam (juga jeda sebelum ganti arah)
const unsigned long MIN_ON_MS = 40;   // relay minimal ON selama ini
const unsigned long STALL_MS = 250;   // relay ON tapi hall diam selama ini = macet (baru mulai)
const unsigned long RUN_STALL_MS = 150; // sama, setelah sempat bergerak RUN_COUNT (pulsa ~1 ms sekali)
const long RUN_COUNT = 50;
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
const uint8_t MAX_APPROX = 3;         // posisi perkiraan berturut-turut yang masih dipercaya

// duty cycle label: maks 2 menit on / 18 menit off
const float HEAT_LIMIT_MS = 120000.0;
const float COOL_RATIO = 2.0 / 18.0;
const float HEAT_RESERVE_MS = 10000.0;

// ==============================================================
enum State : uint8_t
{
  IDLE,
  JOG,   // gerak manual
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
  bool cleanSaved; // EEPROM.clean == 1
  bool saveDue;    // sudah berhenti, tinggal disimpan (lihat savePending)
  uint8_t approx;  // berapa kali berturut-turut posisi jadi perkiraan
  bool stallPrev;  // gerakan sebelumnya berhenti sendiri padahal relay ON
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
  int8_t nextJog;      // arah manual berikutnya setelah berhenti
  bool hasTarget;
  float targetPct;
  uint8_t tries;
  unsigned long onMs, offMs, lastMoveMs;
  long onCount, offCount, lastCount;
  float heat;
};

Act acts[2];
Act &otherOf(const Act &a) { return acts[a.name == '1' ? 1 : 0]; }
bool moveCmd = false; // perintah persen sedang dikerjakan
uint8_t sel = 0;      // aktuator terpilih untuk tombol, 0 = belum

// ========================= pembantu ===========================
bool calibrated(const Act &a) { return a.has0 && a.has100 && a.sign != 0; }
bool ready(const Act &a) { return calibrated(a) && a.posKnown; }
// Batas 0 % / 100 % untuk gerak manual. Tidak dipakai saat posisi perkiraan, supaya bisa ke ujung.
bool jogLimited(const Act &a) { return ready(a) && a.approx == 0; }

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
// Satu catatan 4 byte: posisi (2), crc, nomor urut. Nomor urut ditulis terakhir, jadi catatan yang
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
bool ckFind(Act &a, long &pos)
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
    pos = (int16_t)(b[0] | (uint16_t)b[1] << 8);
  }
  return found;
}

// Posisi harus diketahui dan muat di 16 bit.
bool ckUsable(const Act &a) { return ready(a) && labs(a.m0) < 30000 && labs(a.m100) < 30000; }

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
  if (labs(val - a.ckVal) >= TOL_MIN_COUNT)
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
  long ckPos = 0;
  bool ckFound = ckFind(a, ckPos);

  Saved s;
  EEPROM.get(a.eeAddr, s);
  if (s.magic != MAGIC)
    return;
  bool clean = s.clean == CLEAN_OK;
  a.sign = s.sign;
  a.lead[0] = constrain(s.lead[0], 0, MAX_LEAD);
  a.lead[1] = constrain(s.lead[1], 0, MAX_LEAD);
  if (!clean && !(s.has0 && s.has100))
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
  a.approx = s.approx <= MAX_APPROX ? s.approx : 0;
  a.lostWhy = 0;
  if (clean)
  {
    a.atEnd = s.atEnd;
    a.enc->write(s.pos);
    return;
  }

  // Terputus saat bergerak: pakai catatan terakhir kalau masih bisa dipercaya.
  long slack = labs(a.m100 - a.m0) / 20;
  if (s.clean == CLEAN_MOVING && calibrated(a) && ckFound && a.approx < MAX_APPROX &&
      ckPos >= min(a.m0, a.m100) - slack && ckPos <= max(a.m0, a.m100) + slack)
  {
    delay(SETTLE_MS); // mungkin masih meluncur
    a.enc->write(ckPos);
    a.posKnown = true;
    a.approx++;
    saveAct(a);
  }
  else if (s.clean == CLEAN_LOST)
    a.lostWhy = 1;
  else if (a.approx >= MAX_APPROX)
    a.lostWhy = 2;
  else
    a.lostWhy = 3;
}

void printLostWhy(const Act &a)
{
  if (a.lostWhy == 1)
    Serial.print(F("(sudah hilang sebelum mati) "));
  else if (a.lostWhy == 2)
    Serial.print(F("(sudah terlalu sering perkiraan) "));
  else if (a.lostWhy == 3)
    Serial.print(F("(Nano mati saat bergerak, catatan tidak ada) "));
}

void clearCal(Act &a)
{
  a.has0 = a.has100 = false;
  a.sign = 0;
  a.posKnown = true;
  a.approx = 0;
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
  a.stallPrev = false; // stalled() memasangnya lagi kalau berhentinya karena macet
  a.offMs = millis();
  a.offCount = a.enc->read();
  a.state = SETTLE;
}

// Hanya dipanggil saat relay OFF dan sudah diam (SETTLE selesai), jadi tidak pernah langsung balik arah.
void relayOn(Act &a, int8_t d)
{
  if (a.dir != 0)
    return;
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
  a.dir = d;
  a.atEnd = 0;
  a.saveDue = false;
  relayWrite(d > 0 ? a.pinExt : a.pinRet, true);
}

void cancelAll()
{
  for (uint8_t i = 0; i < 2; i++)
  {
    Act &a = acts[i];
    a.hasTarget = false;
    a.nextJog = 0;
    if (a.dir != 0)
      relayOff(a);
    else if (a.state == MOVE)
      a.state = a.cleanSaved ? IDLE : SETTLE; // di antara dua koreksi: posisi belum disimpan
  }
  if (moveCmd)
    Serial.println(F("BATAL"));
  moveCmd = false;
}

bool anyActive()
{
  return moveCmd || acts[0].state != IDLE || acts[1].state != IDLE;
}

// ========================= gerak manual =======================
// Sisa count sampai batas 0 % / 100 % di arah relay d.
long roomToLimit(const Act &a, long c, int8_t d)
{
  bool up = d * a.sign > 0;
  return up ? max(a.c0, a.c100) - c : c - min(a.c0, a.c100);
}

void startJog(Act &a, int8_t d)
{
  if (a.heat > HEAT_LIMIT_MS - HEAT_RESERVE_MS)
  {
    say(a, F("DITOLAK harus istirahat (duty cycle), coba lagi nanti"));
    return;
  }
  if (jogLimited(a) && roomToLimit(a, a.enc->read(), d) <= a.lead[d > 0])
  {
    say(a, F("DITOLAK sudah di batas 0 % / 100 % (kirim r untuk hapus kalibrasi)"));
    return;
  }
  a.state = JOG;
  relayOn(a, d);
  say(a, d > 0 ? F("DORONG (spasi = stop)") : F("TARIK (spasi = stop)"));
}

void jog(Act &a, int8_t d)
{
  if (moveCmd || otherOf(a).state != IDLE)
  {
    say(a, F("DITOLAK masih ada yang bergerak (spasi dulu)"));
    return;
  }
  if (a.state == IDLE)
    startJog(a, d);
  else if (a.state == SETTLE)
    a.nextJog = d;
  else if (a.dir != d)
  {
    a.nextJog = d;
    relayOff(a);
  }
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
      say(a, F("belum kalibrasi (tandai z = 0 % dan f = 100 %)"));
      ok = false;
    }
    else if (!a.posKnown)
    {
      say(a, F("posisi hilang (kalibrasi masih ada): gerakkan manual ke titik 0 % lalu z, atau ke titik 100 % lalu f"));
      ok = false;
    }
    if (a.state == JOG)
    {
      say(a, F("sedang digerakkan manual (spasi dulu)"));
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
    acts[i].nextJog = 0;
    acts[i].tries = 0;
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

// ========================= state machine ======================
void learnFromRun(Act &a, long c)
{
  long moved = c - a.onCount;
  if (!calibrated(a) && labs(moved) >= 5)
    a.sign = (moved > 0) == (a.lastDir > 0) ? 1 : -1;
  if (a.offMs - a.onMs >= LEARN_MS && a.atEnd == 0) // di ujung tidak ada luncuran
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

// Relay ON tapi hall tidak berubah lagi.
void stalled(Act &a, bool movedAtAll)
{
  // Gerak manual tanpa batas (kalibrasi, posisi hilang / perkiraan): berarti sampai di ujung.
  bool atEndJog = a.state == JOG && !jogLimited(a);
  bool prevStalled = a.stallPrev; // dibaca dulu: cancelAll -> relayOff menghapusnya
  cancelAll();
  if (!ready(a) || atEndJog)
  {
    a.atEnd = a.lastDir; // hanya di sini: z / f boleh menepatkan posisi ke ujung
    say(a, F("berhenti sendiri = di ujung. z = 0 %, f = 100 %. (Kalau belum di ujung: cek kabel hall)"));
    return;
  }
  // Seharusnya tidak pernah: 0-100 % jauh dari ujung. Paling sering motornya yang berhenti
  // (relay lepas sesaat, DC-DC, beban), dan hitungan hall tetap benar.
  // Sesudah berhenti sendiri, gerakan berikutnya sama sekali tidak terbaca: kabel hall putus
  // (motornya jalan tanpa terhitung) atau motor / relay mati. Jangan diteruskan.
  bool deadAfterStall = !movedAtAll && prevStalled;
  a.stallPrev = true;
  if (deadAfterStall)
  {
    loseAct(a);
    say(a, F("!! relay ON tapi hall tidak berubah sama sekali, 2x berturut-turut (kabel hall / relay / DC-DC). Posisi HILANG"));
  }
  else if (a.approx >= MAX_APPROX)
  {
    loseAct(a);
    say(a, F("!! berhenti sendiri lagi, sudah terlalu sering perkiraan. Posisi HILANG"));
  }
  else
  {
    a.approx++;
    say(a, F("!! berhenti sendiri padahal relay ON (relay / DC-DC / macet / kabel hall). Posisi tetap dipakai (perkiraan)"));
  }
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
    bool moved = labs(a.lastCount - a.onCount) >= RUN_COUNT;
    if (now - a.lastMoveMs > (moved ? RUN_STALL_MS : STALL_MS))
    {
      stalled(a, a.lastCount != a.onCount);
      return;
    }
    if (ready(a) && (c - a.onCount) * a.dir * a.sign < -WRONG_WAY_COUNT)
    {
      cancelAll();
      loseAct(a);
      clearCal(a);
      say(a, F("!! arah hall terbalik dari saat kalibrasi (kabel berubah?), kalibrasi dihapus"));
      return;
    }
  }

  switch (a.state)
  {
  case IDLE:
    break;

  case JOG:
    if (jogLimited(a) && roomToLimit(a, c, a.dir) <= a.lead[a.dir > 0])
    {
      relayOff(a);
      say(a, F("berhenti di batas 0 % / 100 %"));
    }
    break;

  case MOVE:
  {
    long err = countAt(a, a.targetPct) - c;
    int8_t need = err > 0 ? a.sign : -a.sign;
    if (a.dir == 0)
    {
      if (labs(err) <= tolCount(a))
        finishTarget(a, c, true);
      else if (otherOf(a).dir == 0 || now - otherOf(a).onMs >= STAGGER_MS)
        relayOn(a, need);
    }
    else if ((need != a.dir || labs(err) <= a.lead[a.dir > 0]) && now - a.onMs >= MIN_ON_MS)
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
      if (onTarget || a.tries >= MAX_TRIES)
        finishTarget(a, c, onTarget);
      else
      {
        a.tries++;
        a.state = MOVE;
      }
      break;
    }
    a.state = IDLE;
    if (a.nextJog != 0)
    {
      int8_t d = a.nextJog;
      a.nextJog = 0;
      startJog(a, d);
    }
    if (a.state == IDLE)
    {
      a.saveDue = true;
      tag(a);
      Serial.print(F("berhenti di "));
      printPos(a, c);
    }
    break;
  }
}

// ========================== kalibrasi =========================
// Kalibrasi masih ada tapi posisi hilang: samakan lagi hitungan hall dengan satu titik.
void recoverPoint(Act &a, bool is100)
{
  bool wantEnd = is100 ? a.end100 : a.end0;
  if (wantEnd != (a.atEnd != 0))
  {
    say(a, wantEnd ? F("DITOLAK titik ini dulu ditandai di ujung: jalankan sampai berhenti sendiri, lalu ulangi")
                   : F("DITOLAK titik ini dulu ditandai sebelum ujung: gerakkan ke titik itu, atau r untuk ulang"));
    return;
  }
  bool towards100 = (a.atEnd * a.sign > 0) == (a.m100 > a.m0);
  if (wantEnd && towards100 != is100)
  {
    say(a, is100 ? F("DITOLAK ini ujung 0 %, pakai z") : F("DITOLAK ini ujung 100 %, pakai f"));
    return;
  }
  a.enc->write(is100 ? a.m100 : a.m0);
  a.posKnown = true;
  a.approx = 0;
  a.stallPrev = false;
  saveAct(a);
  say(a, F("posisi pulih, kalibrasi lama dipakai lagi"));
}

void markPoint(Act &a, bool is100)
{
  if (anyActive())
  {
    say(a, F("DITOLAK masih bergerak, tunggu berhenti"));
    return;
  }
  if (calibrated(a) && (!a.posKnown || a.approx > 0))
  {
    recoverPoint(a, is100);
    return;
  }
  long c = a.enc->read();
  bool hasOther = is100 ? a.has0 : a.has100;
  long gap = labs(c - (is100 ? a.m0 : a.m100));
  tag(a);
  if (hasOther && gap < MIN_SPAN)
  {
    Serial.print(F("DITOLAK 0 % dan 100 % hanya berjarak "));
    Serial.print(gap);
    Serial.println(F(" count. Kalau aktuator sudah bergerak jauh, cek kabel hall"));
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
  Serial.print(is100 ? F("100 % ditandai di count ") : F("0 % ditandai di count "));
  Serial.print(c);
  if (!calibrated(a))
  {
    Serial.println(is100 ? F(", lanjut gerakkan ke titik 0 % lalu z") : F(", lanjut gerakkan ke titik 100 % lalu f"));
    return;
  }
  Serial.println();
  tag(a);
  Serial.print(F("KALIBRASI LENGKAP (tersimpan). 0 % = "));
  Serial.print(a.c0);
  Serial.print(F(", 100 % = "));
  Serial.print(a.c100);
  Serial.println(a.end0 || a.end100 ? F(" (digeser dari ujung supaya tidak mentok)") : F(""));
}

void resetCal(Act &a)
{
  if (anyActive())
  {
    say(a, F("DITOLAK masih bergerak, tunggu berhenti"));
    return;
  }
  clearCal(a);
  saveAct(a);
  say(a, F("kalibrasi dihapus, tidak ada batas 0 % / 100 % lagi"));
}

// =========================== serial ===========================
char line[24];
uint8_t lineLen = 0;
bool lineBad = false; // abaikan sisa baris sampai Enter, atau sampai 1 detik tidak ada ketikan
unsigned long lastCharMs = 0;

void printHelp()
{
  Serial.print(F("20 30 + Enter = akt1 20 %, akt2 30 % (boleh "));
  Serial.print(PCT_MIN, 0);
  Serial.print(F("-"));
  Serial.print(PCT_MAX, 0);
  Serial.println(F(" %) | spasi / x = STOP | p = status"));
  Serial.println(F("kalibrasi: 1w 1s gerak manual | 1z = 0 % | 1f = 100 % | 1r = hapus (2w 2s 2z 2f 2r)"));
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
    {
      Serial.print(F("POSISI HILANG "));
      printLostWhy(a);
      Serial.print(F("(ke titik 0 % lalu z, atau 100 % lalu f), "));
    }
    else if (a.approx > 0)
    {
      Serial.print(F("terkalibrasi, posisi perkiraan "));
      Serial.print(a.approx);
      Serial.print('/');
      Serial.print(MAX_APPROX);
      Serial.print(F(" (tepatkan: ke ujung sampai berhenti sendiri lalu z / f), "));
    }
    else
      Serial.print(F("terkalibrasi, "));
    printPos(a, a.enc->read());
  }
}

void badLine(const __FlashStringHelper *msg)
{
  Serial.print(F("DITOLAK "));
  Serial.println(msg);
  lineBad = true;
}

void handleKey(char k)
{
  if (lineLen == 1 && (line[0] == '1' || line[0] == '2'))
    sel = line[0] - '0';
  else if (lineLen != 0)
  {
    badLine(F("pilih 1 atau 2, misal 1w. Tunggu 1 detik lalu ulangi"));
    return;
  }
  if (k == 'p')
  {
    printStatus();
    return;
  }
  if (sel == 0)
  {
    Serial.println(F("DITOLAK pilih aktuator dulu, misal 1w"));
    return;
  }
  Act &a = acts[sel - 1];
  switch (k)
  {
  case 'w':
    jog(a, +1);
    break;
  case 's':
    jog(a, -1);
    break;
  case 'z':
    markPoint(a, false);
    break;
  case 'f':
    markPoint(a, true);
    break;
  case 'r':
    resetCal(a);
    break;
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
  ch = tolower(ch);
  bool afterSpace = lineLen > 0 && line[lineLen - 1] == ' ';

  // STOP selalu diproses lebih dulu, juga saat baris salah.
  if (ch == 'x' || (ch == ' ' && (lineLen == 0 || (afterSpace && anyActive()))))
  {
    if (lineLen)
      Serial.println();
    lineLen = 0;
    cancelAll();
    Serial.println(F("STOP SEMUA"));
    return;
  }

  if (ch == '\r' || ch == '\n')
  {
    if (lineLen)
    {
      Serial.println();
      handleLine();
    }
    lineLen = 0;
    lineBad = false;
    return;
  }
  if (lineBad && millis() - lastCharMs > 1000)
    lineBad = false;
  lastCharMs = millis();
  if (lineBad)
    return;

  if (ch == '\b' || ch == 127)
  {
    if (lineLen)
    {
      lineLen--;
      Serial.print(F("\b \b"));
    }
    return;
  }

  bool isKey = ch == 'w' || ch == 's' || ch == 'z' || ch == 'f' || ch == 'r' || ch == 'p';
  bool isNum = isdigit(ch) || ch == '.' || ch == ' ';
  if (isNum && lineLen < sizeof(line) - 1)
  {
    if (ch == ' ' && afterSpace)
      return;
    line[lineLen++] = ch;
    Serial.print(ch); // monitor tidak menampilkan ketikan sendiri
    return;
  }

  if (lineLen)
    Serial.println();
  if (isKey)
    handleKey(ch);
  else
    badLine(F("format: 20 30 (desimal pakai titik). Tunggu 1 detik lalu ulangi"));
  lineLen = 0;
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
  Serial.println(F("Nano gimbal: posisi persen"));
  printHelp();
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
