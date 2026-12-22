/*
  Arduino Nano -> gimbal antena (kontrol manual, tanpa kalibrasi / homing)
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

  KONTROL (Serial Monitor 115200, tiap tombol langsung terkirim, tanpa Enter)
    1      pilih aktuator 1
    2      pilih aktuator 2
    3      pilih solenoid
    w      aktuator: DORONG (extend) terus sampai spasi
           solenoid: TEKAN (lepas otomatis setelah SOL_MAX_ON_MS)
    s      aktuator: TARIK (retract) terus sampai spasi
           solenoid: LEPAS
    spasi  STOP SEMUA (aktuator + solenoid). x juga bisa.
    p      status
    h      pengaman hall on/off (hanya untuk tes relay; ON lagi setelah reset)

  PENGAMAN
    - Aktuator berhenti sendiri kalau relay ON tapi tidak ada pulsa hall selama
      STALL_MS (sampai di ujung / macet / kabel hall lepas).
    - Ganti arah (w <-> s) selalu berhenti dulu DEADTIME_MS, tidak langsung balik.
    - Duty cycle: maks 2 menit jalan, lalu harus istirahat.
    - Hanya satu yang jalan sekaligus (DC-DC 30 A tidak kuat dua aktuator / aktuator + solenoid).

  Library: "Encoder" by Paul Stoffregen.
  Versi lama (posisi %, kalibrasi, homing): backup/main_positioning.cpp
*/

#include <Arduino.h>
#include <Encoder.h>

// ============================ pins ============================
const uint8_t A1_EXT = 6, A1_RET = 7;
const uint8_t A2_EXT = 8, A2_RET = 9;
const uint8_t SOL_PIN = 10;
Encoder enc1(2, 4);
Encoder enc2(3, 5);

// ===================== settings aktuator ======================
const bool RELAY_ACTIVE_HIGH = true;   // jumper relay board 2CH di H
const bool ALLOW_SIMULTANEOUS = false; // 2 aktuator full load ~58 A > DC-DC 30 A
const unsigned long DEADTIME_MS = 150; // jeda sebelum ganti arah
const unsigned long STALL_MS = 400;    // relay on tapi tidak ada pulsa = ujung / macet

// duty cycle label: maks 2 menit on / 18 menit off
const float HEAT_LIMIT_MS = 120000.0;
const float COOL_RATIO = 2.0 / 18.0;
const float HEAT_RESERVE_MS = 10000.0;

// ===================== settings solenoid ======================
const uint8_t SOL_ON_LVL = LOW; // relay module Tongling aktif LOW. Kalau terbalik, tukar dua ini.
const uint8_t SOL_OFF_LVL = HIGH;
const unsigned long SOL_MAX_ON_MS = 5000; // auto-lepas. 0 = tanpa batas
// 1 aktuator (~29 A) + solenoid (5 A) > DC-DC 30 A: tidak boleh bersamaan.
const bool SOL_EXCLUSIVE = true;

// ==============================================================
struct Act
{
  char name;
  uint8_t pinExt, pinRet;
  Encoder *enc;
  bool invert; // true kalau count turun saat extend
  int want;    // arah diminta: +1 dorong, -1 tarik, 0 stop
  int dir;     // arah relay sekarang
  unsigned long stopMs, lastMoveMs;
  long lastCount;
  float heat;
};

Act acts[2];

bool solOn = false;
unsigned long solOnSince = 0;

uint8_t sel = 0; // 0 = belum pilih, 1/2 = aktuator, 3 = solenoid

// Pengaman hall: stop kalau relay ON tapi tidak ada pulsa. Matikan (tombol h) hanya untuk tes
// relay / kabel; aktuator lalu jalan terus sampai spasi. Selalu ON lagi setelah reset.
bool hallCheck = true;

// --------------------------------------------------------------
long countOf(Act &a)
{
  long c = a.enc->read();
  return a.invert ? -c : c;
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

// Satu-satunya fungsi yang menyentuh relay aktuator. Tidak pernah langsung balik arah:
// berhenti dulu, tunggu DEADTIME_MS, baru jalan ke arah sebaliknya.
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
    a.stopMs = millis();
  else
  {
    a.lastMoveMs = millis();
    a.lastCount = countOf(a);
  }
  a.dir = d;
}

bool actRunning(Act &a) { return a.want != 0 || a.dir != 0; }

void actStop(Act &a)
{
  a.want = 0;
  applyDir(a, 0); // relay langsung off
}

// ========================== solenoid ==========================
void solSet(bool on)
{
  digitalWrite(SOL_PIN, on ? SOL_ON_LVL : SOL_OFF_LVL);
  solOn = on;
  if (on)
    solOnSince = millis();
}

void solPress()
{
  if (SOL_EXCLUSIVE && (actRunning(acts[0]) || actRunning(acts[1])))
  {
    Serial.println(F("[3] ditolak, aktuator masih jalan (tekan spasi dulu)"));
    return;
  }
  if (solOn)
    return; // sudah ditekan; timer auto-lepas tidak diulang
  solSet(true);
  Serial.println(F("[3] solenoid TEKAN (s = lepas)"));
}

void solRelease()
{
  if (!solOn)
    return;
  solSet(false);
  Serial.println(F("[3] solenoid LEPAS"));
}

void solUpdate()
{
  if (solOn && SOL_MAX_ON_MS > 0 && millis() - solOnSince >= SOL_MAX_ON_MS)
  {
    solSet(false);
    Serial.println(F("[3] solenoid lepas otomatis (SOL_MAX_ON_MS)"));
  }
}

// ========================== aktuator ==========================
void actStart(Act &a, int d)
{
  if (a.want == d)
    return; // sudah jalan ke arah itu (tombol ditahan / auto-repeat)
  Act &other = acts[a.name == '1' ? 1 : 0];
  if (!ALLOW_SIMULTANEOUS && actRunning(other))
  {
    tag(a);
    Serial.print(F("ditolak, aktuator "));
    Serial.print(other.name);
    Serial.println(F(" masih jalan (tekan spasi dulu)"));
    return;
  }
  if (SOL_EXCLUSIVE && solOn)
  {
    tag(a);
    Serial.println(F("ditolak, solenoid masih ditekan (3 lalu s, atau spasi)"));
    return;
  }
  if (a.heat > HEAT_LIMIT_MS - HEAT_RESERVE_MS)
  {
    tag(a);
    Serial.println(F("!! harus istirahat (duty cycle), coba lagi nanti"));
    return;
  }
  a.want = d;
  tag(a);
  Serial.println(d > 0 ? F("DORONG (spasi = stop)") : F("TARIK (spasi = stop)"));
}

void update(Act &a, float dt)
{
  long c = countOf(a);
  if (c != a.lastCount)
  {
    a.lastCount = c;
    a.lastMoveMs = millis();
  }

  if (a.dir != 0)
    a.heat += dt;
  else
    a.heat = max(0.0, a.heat - dt * COOL_RATIO);

  if (a.want != 0 && a.heat >= HEAT_LIMIT_MS)
  {
    actStop(a);
    tag(a);
    Serial.println(F("!! batas 2 menit tercapai, berhenti untuk lindungi motor"));
    return;
  }

  if (hallCheck && a.dir != 0 && millis() - a.lastMoveMs > STALL_MS)
  {
    actStop(a);
    tag(a);
    Serial.print(F("berhenti sendiri: tidak ada pulsa hall (ujung / macet / kabel hall), count="));
    Serial.println(c);
    return;
  }

  applyDir(a, a.want);
}

// ======================= perintah tombol ======================
void stopAll()
{
  actStop(acts[0]);
  actStop(acts[1]);
  solSet(false);
  Serial.println(F("STOP SEMUA"));
}

void printHelp()
{
  Serial.println(F("1 = aktuator 1 | 2 = aktuator 2 | 3 = solenoid"));
  Serial.println(F("w = dorong/tekan | s = tarik/lepas | spasi = STOP SEMUA | p = status"));
  Serial.println(F("h = pengaman hall on/off (untuk tes relay)"));
}

void printStatus()
{
  Serial.print(F("dipilih: "));
  if (sel == 0)
    Serial.println(F("belum"));
  else if (sel == 3)
    Serial.println(F("solenoid"));
  else
  {
    Serial.print(F("aktuator "));
    Serial.println(sel);
  }
  for (int i = 0; i < 2; i++)
  {
    Act &a = acts[i];
    tag(a);
    Serial.print(a.dir > 0 ? F("DORONG") : a.dir < 0 ? F("TARIK") : F("STOP"));
    Serial.print(F(" count="));
    Serial.print(countOf(a));
    Serial.print(F(" heat="));
    Serial.print((int)(100.0 * a.heat / HEAT_LIMIT_MS));
    Serial.println('%');
  }
  Serial.print(F("[3] solenoid "));
  Serial.println(solOn ? F("TEKAN") : F("LEPAS"));
  Serial.print(F("pengaman hall "));
  Serial.println(hallCheck ? F("ON") : F("OFF"));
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
    stopAll();
    return;
  case '1':
  case '2':
    sel = k - '0';
    Serial.print(F("> aktuator "));
    Serial.print(sel);
    Serial.println(F(" dipilih (w dorong, s tarik, spasi stop)"));
    return;
  case '3':
    sel = 3;
    Serial.println(F("> solenoid dipilih (w tekan, s lepas)"));
    return;
  case 'p':
    printStatus();
    return;
  case 'h':
    hallCheck = !hallCheck;
    Serial.println(hallCheck ? F("pengaman hall ON")
                             : F("!! pengaman hall OFF (tes): aktuator jalan terus sampai SPASI"));
    return;
  case 'w':
  case 's':
    if (sel == 0)
      Serial.println(F("pilih dulu: 1, 2, atau 3"));
    else if (sel == 3)
      k == 'w' ? solPress() : solRelease();
    else
      actStart(acts[sel - 1], k == 'w' ? +1 : -1);
    return;
  }
  printHelp();
}

// --------------------------------------------------------------
void initAct(Act &a, char name, uint8_t pe, uint8_t pr, Encoder *e, bool inv)
{
  a.name = name;
  a.pinExt = pe;
  a.pinRet = pr;
  a.enc = e;
  a.invert = inv;
  relayWrite(pe, false);
  relayWrite(pr, false); // set level dulu, baru jadi output
  pinMode(pe, OUTPUT);
  pinMode(pr, OUTPUT);
  a.stopMs = millis();
}

unsigned long lastTick = 0, lastPrint = 0;

void setup()
{
  digitalWrite(SOL_PIN, SOL_OFF_LVL); // level OFF dulu, baru jadi output
  pinMode(SOL_PIN, OUTPUT);

  initAct(acts[0], '1', A1_EXT, A1_RET, &enc1, false);
  initAct(acts[1], '2', A2_EXT, A2_RET, &enc2, false);

  Serial.begin(115200);
  Serial.println(F("Nano gimbal: kontrol manual 2x aktuator + solenoid"));
  printHelp();
  lastTick = millis();
}

void loop()
{
  while (Serial.available())
    handleKey(Serial.read());

  unsigned long now = millis();
  if (now != lastTick)
  {
    float dt = now - lastTick;
    lastTick = now;
    update(acts[0], dt);
    update(acts[1], dt);
  }

  solUpdate();

  // tampilkan count selama aktuator jalan
  if (now - lastPrint >= 500)
  {
    lastPrint = now;
    for (int i = 0; i < 2; i++)
    {
      if (acts[i].dir != 0)
      {
        Serial.print(F("  "));
        tag(acts[i]);
        Serial.print(F("count="));
        Serial.println(countOf(acts[i]));
      }
    }
  }
}
