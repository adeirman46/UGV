#include <Arduino.h>

#define SBUS_FRAME_LEN 25
#define SBUS_HEADER 0x0F
#define TIMEOUT_MS 60  // Failsafe jika sinyal hilang > 100 ms

// Kalibrasi CH1 - CH4 (Gimbal Sticks)
#define STICK_MIN_RAW 174
#define STICK_MID_RAW 992
#define STICK_MAX_RAW 1811

// Kalibrasi CH5 - CH16 (Aux Switches & Knobs)
#define AUX_MIN_RAW 191
#define AUX_MID_RAW 1004
#define AUX_MAX_RAW 1792

IntervalTimer sbusTimer;

// Struct penyimpan hasil decode
struct SbusDecoded
{
  uint16_t ch[16];
  bool failsafe;
  bool frame_lost;
  volatile bool updated;
};

volatile SbusDecoded sbus_data;

// Buffer state-machine
static uint8_t sbus_buffer[SBUS_FRAME_LEN];
static uint8_t buf_idx = 0;
static uint32_t last_byte_time = 0;

// Watchdog timer untuk mendeteksi receiver mati / drop pulse
static uint32_t last_frame_time = 0;
static uint32_t last_warning_time = 0;

// Fungsi mapping piecewise presisi sesuai jenis channel
uint16_t mapChannelToServo(uint16_t raw_val, uint8_t ch_index)
{
  uint16_t r_min, r_mid, r_max;

  // CH1-CH4 (index 0-3) vs AUX CH5-CH16 (index 4-15)
  if (ch_index < 4) {
    r_min = STICK_MIN_RAW;
    r_mid = STICK_MID_RAW;
    r_max = STICK_MAX_RAW;
  } else {
    r_min = AUX_MIN_RAW;
    r_mid = AUX_MID_RAW;
    r_max = AUX_MAX_RAW;
  }

  // Toleransi deadband di tengah (+/- 3 tick) agar stabil tepat di 1500 us
  if (abs((int)raw_val - (int)r_mid) <= 3) {
    return 1500;
  }

  if (raw_val <= r_min) return 1000;
  if (raw_val >= r_max) return 2000;

  // Sisi bawah: MIN -> MID dipetakan ke 1000 -> 1500 us
  if (raw_val < r_mid) {
    return map(raw_val, r_min, r_mid, 1000, 1500);
  }
  // Sisi atas: MID -> MAX dipetakan ke 1500 -> 2000 us
  else {
    return map(raw_val, r_mid, r_max, 1500, 2000);
  }
}

// Decode 11-bit S.BUS
void parseSbus(const uint8_t * buf)
{
  sbus_data.ch[0] = (uint16_t)((buf[1] | buf[2] << 8) & 0x07FF);
  sbus_data.ch[1] = (uint16_t)((buf[2] >> 3 | buf[3] << 5) & 0x07FF);
  sbus_data.ch[2] = (uint16_t)((buf[3] >> 6 | buf[4] << 2 | buf[5] << 10) & 0x07FF);
  sbus_data.ch[3] = (uint16_t)((buf[5] >> 1 | buf[6] << 7) & 0x07FF);
  sbus_data.ch[4] = (uint16_t)((buf[6] >> 4 | buf[7] << 4) & 0x07FF);
  sbus_data.ch[5] = (uint16_t)((buf[7] >> 7 | buf[8] << 1 | buf[9] << 9) & 0x07FF);
  sbus_data.ch[6] = (uint16_t)((buf[9] >> 2 | buf[10] << 6) & 0x07FF);
  sbus_data.ch[7] = (uint16_t)((buf[10] >> 5 | buf[11] << 3) & 0x07FF);
  sbus_data.ch[8] = (uint16_t)((buf[12] | buf[13] << 8) & 0x07FF);
  sbus_data.ch[9] = (uint16_t)((buf[13] >> 3 | buf[14] << 5) & 0x07FF);
  sbus_data.ch[10] = (uint16_t)((buf[14] >> 6 | buf[15] << 2 | buf[16] << 10) & 0x07FF);
  sbus_data.ch[11] = (uint16_t)((buf[16] >> 1 | buf[17] << 7) & 0x07FF);
  sbus_data.ch[12] = (uint16_t)((buf[17] >> 4 | buf[18] << 4) & 0x07FF);
  sbus_data.ch[13] = (uint16_t)((buf[18] >> 7 | buf[19] << 1 | buf[20] << 9) & 0x07FF);
  sbus_data.ch[14] = (uint16_t)((buf[20] >> 2 | buf[21] << 6) & 0x07FF);
  sbus_data.ch[15] = (uint16_t)((buf[21] >> 5 | buf[22] << 3) & 0x07FF);

  sbus_data.frame_lost = (buf[23] & 0x04) != 0;
  sbus_data.failsafe = (buf[23] & 0x08) != 0;
  sbus_data.updated = true;
}

// ISR Timer: Membaca UART FIFO + Watchdog timeout
void sbusRxISR()
{
  while (Serial1.available() > 0) {
    uint8_t c = Serial1.read();
    uint32_t now = micros();

    // Reset alignment jika inter-frame idle > 2.5 ms
    if ((now - last_byte_time) > 2500) {
      buf_idx = 0;
    }
    last_byte_time = now;

    // Filter byte header SBUS
    if (buf_idx == 0 && c != SBUS_HEADER) {
      continue;
    }

    sbus_buffer[buf_idx++] = c;

    // Frame lengkap 25-byte diterima
    if (buf_idx >= SBUS_FRAME_LEN) {
      buf_idx = 0;

      // 1. Unpack channel
      parseSbus(sbus_buffer);

      // Reset watchdog saat frame valid diterima
      last_frame_time = millis();

      // 2. Teruskan paket raw asli ke TX2 (Pin 8)
      Serial2.write(sbus_buffer, SBUS_FRAME_LEN);
    }
  }

  // Failsafe timeout jika remote mati / receiver berhenti mengirim pulsa
  uint32_t now = millis();
  if ((now - last_frame_time) > TIMEOUT_MS) {
    if (now - last_warning_time > 500) {
      last_warning_time = now;
      Serial.println(
          "[CRITICAL] FAILSAFE TIMEOUT: Sinyal SBUS Hilang Total (Remote Mati/Kabel Putus)!");
    }
  }
}

void setup()
{
  Serial.begin(115200);

  // Serial1 (Pin 0 RX): Input S.BUS Inverted
  Serial1.begin(100000, SERIAL_8E2_RXINV);

  // Serial2 (Pin 8 TX): Output S.BUS Inverted Forwarding
  Serial2.begin(100000, SERIAL_8E2_TXINV);

  last_frame_time = millis();

  // Jalankan ISR tiap 1 ms
  sbusTimer.priority(128);
  sbusTimer.begin(sbusRxISR, 1000);

  Serial.println("S.BUS Receiver + Multi-Profile Servo Calibrated Ready!");
}

void loop()
{
  if (sbus_data.updated) {
    sbus_data.updated = false;

    if (sbus_data.failsafe) {
      Serial.println("[STATUS] FAILSAFE AKTIF: Bit FS terbaca dari Receiver!");
    } else {
      // Re-map dengan profil kalibrasi masing-masing
      uint16_t s_ch1 = mapChannelToServo(sbus_data.ch[0], 0);
      uint16_t s_ch2 = mapChannelToServo(sbus_data.ch[1], 1);
      uint16_t s_ch3 = mapChannelToServo(sbus_data.ch[2], 2);
      uint16_t s_ch4 = mapChannelToServo(sbus_data.ch[3], 3);
      uint16_t s_ch5 = mapChannelToServo(sbus_data.ch[4], 4);  // Misal switch SC
      uint16_t s_ch6 = mapChannelToServo(sbus_data.ch[5], 5);
      uint16_t s_ch7 = mapChannelToServo(sbus_data.ch[6], 6);
      uint16_t s_ch8 = mapChannelToServo(sbus_data.ch[7], 7);
      uint16_t s_ch9 = mapChannelToServo(sbus_data.ch[8], 8);

      // Print output skala pulsa servo (1000 - 2000 us)
      Serial.printf(
          "CH1: %4d | CH2: %4d | CH3: %4d | CH4: %4d | CH5: %4d | CH6: %4d | CH7: %4d | CH8: %4d | "
          "CH9: %4d | FS: %d\n",
          s_ch1, s_ch2, s_ch3, s_ch4, s_ch5, s_ch6, s_ch7, s_ch8, s_ch9, sbus_data.failsafe);
    }
  }
}