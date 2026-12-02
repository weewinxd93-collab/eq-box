// EQ_Box.ino — กล่อง EQ: บลูทูธ A2DP -> DSP (core 1) -> PCM5102
//                 ปรับ EQ ผ่านบลูทูธ (Bluetooth Serial / SPP) หรือสาย USB — ไม่มี Wi-Fi
//
// ทำไมไม่มี Wi-Fi: ESP32-WROOM-32 (ไม่มี PSRAM) เปิด Wi-Fi + บลูทูธพร้อมกันแล้ว
// heap เหลือ ~6-9 KB เมื่อมีเครื่องเชื่อมทั้งสองทาง จน Wi-Fi ตรวจรหัสไม่ได้และบอร์ดรีสตาร์ท
//
// บอร์ด: ESP32 Dev Module, Partition Scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"
// core: esp32 by Espressif 3.3.x  (4.0 ใช้ RAM มากกว่า)
// ไลบรารี: ESP32-A2DP (pschatzmann), arduino-audio-tools (pschatzmann), ArduinoJson 7.x
//
// ต่อสาย PCM5102: GPIO26->BCK, GPIO25->LCK, GPIO22->DIN, 3V3->VIN, GND->GND และ SCK
// ห้ามใช้ GPIO6..11 (D0..D3, CMD, CLK ต่อกับแฟลช)
//
// คำสั่ง (บรรทัดละคำสั่ง ทั้งทาง Bluetooth Serial และ USB 115200) คำตอบขึ้นต้นด้วย '@'
//   !mix {json}   ตั้งค่า EQ ทั้งหมด            -> @ok mix   / @err ...
//   !get          ขอค่า EQ ปัจจุบัน              -> @mix {json}
//   !status       ขอสถานะ                        -> @status {json}
//   !ceil -30     ตั้งเพดานเสียง (-60..0 dB)       -> @ceil -30.0
//   !ceil?        ขอเพดานเสียง                    -> @ceil -30.0
//   !psave 1..3   บันทึกค่าปัจจุบันลงช่อง            -> @ok psave
//   !pload 1..3   เรียกค่าจากช่อง (Main/Mute คงเดิม)  -> @mix {json}  / @err empty
//   !pdel 1..3    ลบช่อง                             -> @ok pdel
//   !plist        ช่องไหนมีค่าแล้ว                  -> @plist 1,0,0
//   !spec on/off  เปิด/ปิดการส่งสเปกตรัม ~20 ครั้ง/วินาที -> @spec i0..i30|o0..o30|lim (dBFS 31 ย่านตาม GEQ, lim = ลิมิตเตอร์ลดกี่ dB)
//   (USB เท่านั้น) c -40 ตั้งเพดาน, r รีเซ็ต EQ, Enter = แสดงสถานะ

#include "AudioTools.h"
#include "BluetoothA2DPSink.h"
#include <Preferences.h>
#include <ArduinoJson.h>
#include <freertos/stream_buffer.h>
#include "esp_spp_api.h"
#include "eq_dsp.h"
#include "spectrum.h"
#include "bt_info.h"
#include "ble_uart.h"

// esp32 core คืนหน่วยความจำบลูทูธตอนบูต ถ้าไม่มีไลบรารีบอกว่าใช้อยู่
// ESP32-A2DP ไม่ได้บอก จึงต้องประกาศเอง ไม่งั้น "Failed to initialize controller"
// ใช้ทั้ง Classic (เพลง + Bluetooth Serial) และ BLE (มือถือ Android/iPhone ผ่าน Web Bluetooth)
extern "C" bool btClassicInUse(void) { return true; }
extern "C" bool bleInUse(void) { return true; }

// ---------------- ตั้งค่า ----------------
#define DEF_BT_NAME      "EQ-Box"
#define PIN_RESET_BTN    0               // ปุ่ม BOOT: กดค้างตอนเปิดเครื่อง 3 วินาที = คืนชื่อบลูทูธเป็นค่าเริ่มต้น
#define PIN_BCK          26
#define PIN_LCK          25
#define PIN_DIN          22
#define CEILING_DEFAULT_DB    0.0f       // เพดาน = Main ดังสุดได้ไม่เกินเท่านี้ (dB) ไม่ได้เป็นเกน: เพิ่มเพดานแล้วเสียงไม่ดังขึ้นเอง
#define CEILING_MIN_DB      -40.0f
#define CEILING_MAX_DB       10.0f       // = Main สูงสุด
#define MAX_LINE         4096            // ความยาวคำสั่งสูงสุด
#define SAVE_DELAY_MS    3000            // รอค่านิ่งก่อนเขียน NVS (ถนอมแฟลช)
#define DSP_CORE         1
#define SPP_CHUNK        512             // ส่งคำตอบทาง SPP ทีละไม่เกิน 512 ไบต์
#define USE_SPP          0               // 0 = ปิด Bluetooth Serial (ไม่ได้ใช้: มือถือ/คอมต่อ BLE, สาย USB ยังใช้ได้) คืนหน่วยความจำให้บลูทูธเสียง · 1 = เปิด

// ---------------- ออบเจ็กต์ ----------------
I2SStream i2s;
BluetoothA2DPSink a2dp(i2s);
Preferences prefs;

static eq::Processor dsp;
static eq::Mix mix;                 // ค่าปัจจุบัน (เธรด loop เท่านั้น)
static eq::Targets staging;         // ส่งให้เธรด DSP
static volatile bool stagingReady = false;
static volatile float outGain = 0;  // ระดับเสียงมือถือ
static volatile float limitLin = 1.0f;   // ลิมิตเตอร์กันแตกที่ full scale (คงที่)
static volatile uint32_t sampleRate = 44100;
static volatile bool rateChanged = false;
static volatile float cpuLoad = 0;  // % ของเวลาบล็อกที่ใช้ประมวลผล
static volatile int activeStages = 0;
static volatile uint32_t underruns = 0;
static volatile uint32_t gaps = 0;
static volatile bool dspPause = false, dspPaused = false;   // !selftest ยืมตัวประมวลผลหลัก: พักเสียงไว้ชั่วคราว
static volatile uint32_t dspMaxUs = 0, loopMaxUs = 0;
static volatile uint32_t tSetUs = 0, tRecvUs = 0, tWriteUs = 0, tPushUs = 0;   // ตัวจับเวลาแยกขั้น (นานสุด อ่านแล้วรีเซ็ต)   // เวลาประมวลผลบล็อกนานสุด / ช่วงห่างรอบนานสุด (บล็อก = 2902 us) อ่านแล้วรีเซ็ต      // เพลงมาไม่ทันกลางเพลง (เติมเงียบ = เสียงแครก/ขาด) นับเฉพาะตอนมีเพลงเล่นอยู่
static const char* bootReason = "?";    // สาเหตุที่เปิดเครื่องครั้งล่าสุด (brownout = ไฟตก)
static volatile float limHoldDb = 0;   // ลิมิตเตอร์ลดมากสุดกี่ dB ตั้งแต่ loop อ่านครั้งก่อน
static volatile float bassHoldDb = 0;  // คุมเบสลดมากสุดกี่ dB ตั้งแต่ loop อ่านครั้งก่อน
static float ceilingDb = CEILING_DEFAULT_DB;
static float lastHeadroom = 0, lastPeak = 0;
static uint32_t dirtySince = 0;
static bool dirty = false;
static StreamBufferHandle_t sbuf;
static String btName;

// ---- เสียงทดสอบในกล่อง (ไม่บันทึกลง NVS: เปิดเครื่องใหม่ = ปิดเสมอ) ----
// เล่นแทนเพลง ผ่าน EQ/ครอสโอเวอร์/Main/ลิมิตเตอร์ เหมือนเพลงปกติ · ปิดเองถ้าหน้าเว็บไม่ต่ออายุภายใน 30 วินาที
static const float TONE_MIN_DB = -40.0f, TONE_MAX_DB = -12.0f, TONE_DEF_DB = -30.0f;
static volatile uint8_t toneType = 0;        // 0 ปิด, 1 พิงก์นอยส์, 2 กวาดความถี่ 20 Hz–20 kHz
static volatile float toneDb = TONE_DEF_DB;
static volatile uint32_t toneUntil = 0;      // millis() ที่จะปิดเอง
static const char* toneName(uint8_t t) { return t == 1 ? "pink" : t == 2 ? "sweep" : "off"; }
static bool toneActive() { return toneType != 0 && (int32_t)(toneUntil - millis()) > 0; }

// ---- A/B: ฟังเสียงต้นฉบับ (ข้าม EQ/ครอสโอเวอร์) ระหว่างกดค้างบนหน้าเว็บ · ไม่บันทึก · กลับเองใน 15 วินาทีถ้าไม่ต่ออายุ ----
static volatile uint32_t abUntil = 0;
static float abMatchDb = 0;            // (ไม่ชดเชยความดังแล้ว: ต้นฉบับ = เสียงที่เข้ามาจริง) ส่ง 0 ให้หน้าเว็บเสมอ
static bool abActive() { return (int32_t)(abUntil - millis()) > 0; }

static const size_t BLOCK_BYTES = eq::kBlock * 4;  // 128 เฟรม * 2 ช่อง * 16 บิต

// ---- สเปกตรัม (แสดงสัญญาณเข้า/ออกบนหน้าเว็บ) ----
// DSP เขียนตัวอย่าง mono ลง specRe (เข้า) / specIm (ออก) จนครบ N แล้วตั้ง specFull
// งานวิเคราะห์บน core 0 ทำ FFT ในที่ แล้วตั้ง specResult ให้ loop ส่งออก
static float specRe[spec::N], specIm[spec::N];
static volatile int specFill = 0;
static volatile bool specWant = false;     // มีหน้าเว็บขอดูอยู่
static volatile bool specFull = false;     // บัฟเฟอร์เต็ม รอวิเคราะห์
static volatile bool specResult = false;   // ผลพร้อมส่ง
static volatile int specDest = 0;          // ส่งไปทาง USB(0) หรือ SPP(1)
static float bandIn[eq::kGeqBands], bandOut[eq::kGeqBands];
#define SPEC_INTERVAL_MS 40      // ~20 ครั้ง/วินาที (เก็บ 2048 ตัวอย่าง = 46 ms ต่อครั้ง)

// ---------------- เสียง ----------------
// เรียกจากงานบลูทูธ: แค่คัดลอกเข้าบัฟเฟอร์ (ถ้าเต็มจะรอ = ชะลอต้นทางเหมือน I2S)
void onAudio(const uint8_t* data, uint32_t len) {
  size_t off = 0;
  while (off < len) {
    size_t n = xStreamBufferSend(sbuf, data + off, len - off, pdMS_TO_TICKS(50));
    if (n == 0) break;   // DSP ค้าง: ทิ้งข้อมูลแทนการบล็อกบลูทูธ
    off += n;
  }
}

void onRate(uint16_t rate) {
  sampleRate = rate;
  rateChanged = true;
}

void dspTask(void*) {
  static int16_t inBuf[eq::kBlock * 2], outBuf[eq::kBlock * 2];
  static float L[eq::kBlock], R[eq::kBlock];
  uint32_t fs = sampleRate;
  dsp.reset(fs);
  float accUs = 0; int accN = 0;
  uint32_t quietBlocks = 1u << 20;   // นับบล็อกที่ไม่มีข้อมูลเข้า (เริ่ม = เงียบมานาน → เพลงแรกหลังเปิดเครื่องจะเฟดเข้า)
  uint8_t toneCur = 1; float toneAmp = 0, musGain = 1, sweepPh = 0, sweepW = 0, sweepK = 1, pk[7] = {0}; uint32_t tRnd = 22222;   // สถานะเสียงทดสอบ
  int32_t sweepN = 0; uint32_t sweepFs = 0;
  for (;;) {
    if (fs != sampleRate) {
      fs = sampleRate; dsp.reset(fs);
      AudioInfo info(fs, 2, 16);
      i2s.setAudioInfo(info);          // ให้ I2S ตรงกับความถี่ใหม่ (44.1k/48k)
    }
    if (dspPause) {   // ระหว่าง !selftest: ส่งเสียงเงียบ ทิ้งข้อมูลเพลง (บลูทูธไม่ค้าง) และไม่แตะตัวประมวลผล
      dspPaused = true;
      xStreamBufferReceive(sbuf, inBuf, BLOCK_BYTES, 0);
      memset(outBuf, 0, sizeof(outBuf));
      i2s.write((uint8_t*)outBuf, BLOCK_BYTES);
      continue;
    }
    dspPaused = false;
    if (stagingReady) { const uint32_t a = micros(); dsp.setTargets(staging); __sync_synchronize(); stagingReady = false; const uint32_t d = micros() - a; if (d > tSetUs) tSetUs = d; }
    dsp.setOutGain(outGain);
    dsp.setLimit(limitLin);

    // เสียงทดสอบ: เฟดสลับกับเพลง (~60 ms) ไม่มีคลิก · ระหว่างเปิด/กำลังเฟดไม่รอข้อมูลเพลง (จังหวะจาก I2S)
    const bool tOn = toneActive();
    if (tOn) toneCur = toneType; else if (toneType != 0) toneType = 0;   // หมดเวลา = ปิด
    const bool gen = tOn || toneAmp > 1e-5f || musGain < 1.0f;
    const uint32_t tr0 = micros();
    size_t got = xStreamBufferReceive(sbuf, inBuf, BLOCK_BYTES, gen ? 0 : pdMS_TO_TICKS(20));
    { const uint32_t d = micros() - tr0; if (gen && d > tRecvUs) tRecvUs = d; }
    if (got < BLOCK_BYTES) {
      // ข้อมูลไม่ครบ: เติมเงียบ (กัน DMA เล่นซ้ำบัฟเฟอร์เก่า)
      memset((uint8_t*)inBuf + got, 0, BLOCK_BYTES - got);
      if (got == 0 && !gen) underruns++;
      if (!gen && quietBlocks == 0) gaps++;   // บล็อกก่อนหน้ายังมีเพลง แต่บล็อกนี้ขาด = นับ 1 ครั้งต่อการสะดุด (หยุดเพลงเองก็นับ 1)
    }
    // เพลงเริ่มหลังเงียบ > 2 วินาที (เปิดเครื่อง / ต่อมือถือใหม่ / หยุดเพลงนาน): ค่อย ๆ เพิ่มเสียง
    if (got == 0 && !gen) { if (quietBlocks < (1u << 20)) quietBlocks++; }
    else if (got > 0) { if ((float)quietBlocks * eq::kBlock > 2.0f * fs) dsp.startFadeIn(); quietBlocks = 0; }
    dsp.setAgcHold(gen);   // ระหว่างเสียงทดสอบ AGC ไม่ปรับระดับ
    uint32_t t0 = micros();
    eq::Processor::fromInt16(inBuf, L, R);
    if (gen) {   // เพลง*musGain + เสียงทดสอบ*toneAmp (ทั้งสองค่อย ๆ เปลี่ยนทีละบล็อก ไม่มีรอยต่อ)
      const float tgt = tOn ? eq::dbToLin(eq::clampf(toneDb, TONE_MIN_DB, TONE_MAX_DB)) : 0.0f;
      // ขาขึ้นช้า (~2.5 วินาทีถึงระดับที่ตั้ง กันลำโพงกระชาก) · ขาลง/ปิด เร็ว (~60 ms)
      const float up = 1.0f - expf(-(float)eq::kBlock / ((float)fs * 0.6f));
      float a1 = toneAmp + (tgt - toneAmp) * (tgt > toneAmp ? up : 0.2f); if (!tOn && a1 < 1e-5f) a1 = 0;
      float m1 = musGain + ((tOn ? 0.0f : 1.0f) - musGain) * 0.2f;
      if (m1 < 1e-4f) m1 = 0; if (m1 > 0.9999f) m1 = 1.0f;
      const float a0 = toneAmp, m0 = musGain;
      const float fsf = (float)fs, sweepSec = 8.0f;
      for (int i = 0; i < eq::kBlock; i++) {
        const float t = (i + 1) * (1.0f / eq::kBlock);
        const float a = a0 + (a1 - a0) * t, mg = m0 + (m1 - m0) * t;
        float v;
        if (toneCur == 1) {    // พิงก์นอยส์ (ตัวกรองของ Paul Kellet) ปรับให้ RMS เท่าไซน์ระดับเดียวกัน
          tRnd = tRnd * 1664525u + 1013904223u;
          const float w = (float)(tRnd >> 8) * (1.0f / 8388608.0f) - 1.0f;
          pk[0] = 0.99886f * pk[0] + w * 0.0555179f; pk[1] = 0.99332f * pk[1] + w * 0.0750759f;
          pk[2] = 0.96900f * pk[2] + w * 0.1538520f; pk[3] = 0.86650f * pk[3] + w * 0.3104856f;
          pk[4] = 0.55000f * pk[4] + w * 0.5329522f; pk[5] = -0.7616f * pk[5] - w * 0.0168980f;
          v = (pk[0] + pk[1] + pk[2] + pk[3] + pk[4] + pk[5] + pk[6] + w * 0.5362f) * 0.4021f;
          pk[6] = w * 0.115926f;
        } else {               // กวาดความถี่แบบ log 20 Hz → 20 kHz ทุก 8 วินาที (เฟสต่อเนื่อง ไม่มีคลิก)
          // คูณขั้นเฟสด้วยค่าคงที่ทุกตัวอย่าง (แทน powf ทุกตัวอย่างที่กิน CPU มาก) แล้วตั้งใหม่ทุกรอบ 8 วินาที
          if (sweepN <= 0 || sweepFs != fs) {
            sweepFs = fs; sweepN = (int32_t)(sweepSec * fsf);
            sweepW = 6.2831853f * 20.0f / fsf; sweepK = powf(1000.0f, 1.0f / (float)sweepN);
          }
          sweepPh += sweepW; if (sweepPh > 6.2831853f) sweepPh -= 6.2831853f;
          sweepW *= sweepK; sweepN--;
          v = sinf(sweepPh);
        }
        const float tv = v * a;
        L[i] = L[i] * mg + tv; R[i] = R[i] * mg + tv;
      }
      toneAmp = a1; musGain = m1;
    }
    const bool cap = specWant && !specFull;
    const int base = specFill;
    if (cap) for (int i = 0; i < eq::kBlock; i++) specRe[base + i] = 0.5f * (L[i] + R[i]);
    dsp.processBlock(L, R);
    { float ld = dsp.takeLimiterDb(); if (ld < limHoldDb) limHoldDb = ld; }
    { float bd = dsp.takeBassDb(); if (bd < bassHoldDb) bassHoldDb = bd; }
    if (cap) {
      for (int i = 0; i < eq::kBlock; i++) specIm[base + i] = 0.5f * (L[i] + R[i]);
      if (base + eq::kBlock >= spec::N) { specFill = 0; __sync_synchronize(); specFull = true; }
      else specFill = base + eq::kBlock;
    }
    dsp.toInt16(L, R, outBuf);
    uint32_t dt = micros() - t0;
    if (dt > dspMaxUs) dspMaxUs = dt;
    { static uint32_t tPrev = 0; const uint32_t now = micros(); if (tPrev) { const uint32_t g = now - tPrev; if (g > loopMaxUs) loopMaxUs = g; } tPrev = now; }
    accUs += dt; accN++;
    if (accN >= 64) {
      float blockUs = 1e6f * eq::kBlock / fs;
      cpuLoad = 100.0f * (accUs / accN) / blockUs;
      activeStages = dsp.activeStages();
      accUs = 0; accN = 0;
    }
    { const uint32_t a = micros(); i2s.write((uint8_t*)outBuf, BLOCK_BYTES); const uint32_t d = micros() - a; if (d > tWriteUs) tWriteUs = d; }   // บล็อกจน DMA ว่าง = จังหวะเวลาจริง
  }
}

// วิเคราะห์สเปกตรัมบน core 0 ลำดับความสำคัญต่ำ (บลูทูธได้ CPU ก่อน)
void specTask(void*) {
  uint32_t last = 0;
  for (;;) {
    if (specFull && !specResult && millis() - last >= SPEC_INTERVAL_MS) {
      spec::analyze(specRe, specIm, (float)sampleRate, bandIn, bandOut);
      last = millis();
      __sync_synchronize();
      specResult = true;     // loop ส่งแล้วค่อยปล่อยให้ DSP เก็บชุดใหม่
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ---------------- ค่าและเพดาน ----------------
static void pushTargets() {
  const uint32_t tp0 = micros();
  struct PT { uint32_t t0; ~PT() { const uint32_t d = micros() - t0; if (d > tPushUs) tPushUs = d; } } pt{tp0};
  static eq::Targets t;
  eq::Mix m = mix;
  if (m.fader > ceilingDb) m.fader = ceilingDb;   // เพดาน = ขีดสูงสุดของ Main
  eq::buildTargets(m, (float)sampleRate, t);
  if (abActive()) {   // A/B: เสียงต้นฉบับจริงตามที่เข้ามา (ปิด EQ/ครอสโอเวอร์ทั้งหมด ไม่เพิ่ม/ลดความดัง) คงค่าของลำโพง Main/Mute/Mono/บาลานซ์
    eq::Mix f; f.fader = m.fader; f.mute = m.mute; f.mono = m.mono; f.bal = m.bal; f.bassOn = m.bassOn; f.bassThr = m.bassThr; f.subOn = m.subOn; f.agcOn = m.agcOn; f.outMax = m.outMax;   // คุมเบส/ตัดเบสลึก/AGC ยังทำงาน (กันลำโพง + ความดังเท่าเดิม)
    abMatchDb = 0;
    eq::buildTargets(f, (float)sampleRate, t);
  }
  lastHeadroom = t.headroomDb; lastPeak = t.peakDb;
  uint32_t w = millis();
  while (stagingReady && millis() - w < 100) delay(1);   // รอ DSP รับชุดก่อนหน้า
  staging = t;
  __sync_synchronize();
  stagingReady = true;
}

static float phoneVolumeLin() {
  int v = a2dp.get_volume();           // 0..127 (AVRCP)
  if (v < 0) v = 0; if (v > 127) v = 127;
  float x = v / 127.0f;
  return x * x;                        // โค้งแบบกำลังสอง
}

static void updateOutGain() {
  outGain = phoneVolumeLin();   // เพดานไม่คูณเกนแล้ว (จำกัดที่ Main แทน)
}

// อ่าน JSON -> Mix พร้อมตรวจชนิดและช่วงทุกฟิลด์ คืน false ถ้ารูปแบบผิด
static float numOr(JsonVariantConst v, float def) {
  if (v.is<float>() || v.is<int>()) { float f = v.as<float>(); if (isfinite(f)) return f; }
  return def;
}
static bool boolOr(JsonVariantConst v, bool def) { return v.is<bool>() ? v.as<bool>() : def; }

// base = ค่าที่ใช้เมื่อ JSON ไม่มีฟิลด์นั้น: !mix ใช้ค่าเริ่มต้น (ส่งมาครบชุด) · !mixp ใช้ค่าปัจจุบัน (ส่งมาเฉพาะที่เปลี่ยน)
// gl/gr รับได้ทั้งอาร์เรย์ครบ 31 ช่อง หรือออบเจกต์เฉพาะช่องที่เปลี่ยน เช่น {"5":3.5}
static void geqPatch(JsonVariantConst v, float* dst) {
  if (v.is<JsonArrayConst>()) { JsonArrayConst a = v; for (int i = 0; i < eq::kGeqBands; i++) dst[i] = numOr(a[i], dst[i]); }
  else if (v.is<JsonObjectConst>()) for (JsonPairConst kv : v.as<JsonObjectConst>()) {
    const int i = atoi(kv.key().c_str()); if (i >= 0 && i < eq::kGeqBands) dst[i] = numOr(kv.value(), dst[i]);
  }
}
static bool parseMix(const char* body, size_t len, eq::Mix& out, const eq::Mix& base = eq::Mix()) {
  if (len == 0 || len > MAX_LINE) return false;
  JsonDocument doc;
  if (deserializeJson(doc, body, len, DeserializationOption::NestingLimit(4))) return false;
  if (!doc.is<JsonObject>()) return false;
  eq::Mix m = base;
  JsonObjectConst o = doc.as<JsonObjectConst>();
  JsonObjectConst tone = o["tone"];
  m.tb = numOr(tone["b"], m.tb); m.tm = numOr(tone["m"], m.tm); m.tt = numOr(tone["t"], m.tt);
  m.tbf = numOr(tone["bf"], m.tbf); m.tmf = numOr(tone["mf"], m.tmf); m.ttf = numOr(tone["tf"], m.ttf);
  m.trim = numOr(o["trim"], m.trim);
  m.hpfOn = boolOr(o["hpfOn"], m.hpfOn); m.hpf = numOr(o["hpf"], m.hpf);
  m.peqOn = boolOr(o["peqOn"], m.peqOn);
  if (o["peq"].is<JsonArrayConst>()) {   // มี peq = แทนทั้งรายการ
    m.nPeq = 0;
    for (JsonVariantConst p : o["peq"].as<JsonArrayConst>()) {
      if (m.nPeq >= eq::kPeqMax) break;
      int t = eq::typeFromName(p["t"].as<const char*>());
      if (t < 0) continue;
      eq::PeqPoint& q = m.peq[m.nPeq++];
      q.t = t; q.f = numOr(p["f"], 1000); q.g = numOr(p["g"], 0); q.q = numOr(p["q"], 0.7f);
    }
  }
  m.geqOn = boolOr(o["geqOn"], m.geqOn);
  m.range = (int)numOr(o["range"], (float)m.range);
  geqPatch(o["gl"], m.gl); geqPatch(o["gr"], m.gr);
  m.fader = numOr(o["fader"], m.fader);
  m.mute = boolOr(o["mute"], m.mute);
  m.autoHr = boolOr(o["autoHr"], m.autoHr);
  m.xb = (uint8_t)((int)numOr(o["xb"], (float)m.xb) & 7);
  m.xlo = numOr(o["xlo"], m.xlo); m.xhi = numOr(o["xhi"], m.xhi);
  m.mlo = numOr(o["mlo"], m.mlo); m.mhi = numOr(o["mhi"], m.mhi);
  m.mono = boolOr(o["mono"], m.mono); m.bal = numOr(o["bal"], m.bal);
  m.bassOn = boolOr(o["bassOn"], m.bassOn); m.bassThr = numOr(o["bassThr"], m.bassThr);
  m.subOn = boolOr(o["subOn"], m.subOn); m.agcOn = boolOr(o["agcOn"], m.agcOn); m.outMax = numOr(o["outMax"], m.outMax); m.bassAuto = boolOr(o["bassAuto"], m.bassAuto);
  eq::sanitize(m);
  out = m;
  return true;
}

static String mixToJson(const eq::Mix& m) {
  JsonDocument doc;
  JsonObject tone = doc["tone"].to<JsonObject>();
  tone["b"] = m.tb; tone["m"] = m.tm; tone["t"] = m.tt;
  tone["bf"] = m.tbf; tone["mf"] = m.tmf; tone["tf"] = m.ttf;
  doc["trim"] = m.trim; doc["hpfOn"] = m.hpfOn; doc["hpf"] = m.hpf; doc["peqOn"] = m.peqOn;
  JsonArray peq = doc["peq"].to<JsonArray>();
  for (int i = 0; i < m.nPeq; i++) {
    JsonObject p = peq.add<JsonObject>();
    p["t"] = eq::kTypeName[m.peq[i].t]; p["f"] = m.peq[i].f; p["g"] = m.peq[i].g; p["q"] = m.peq[i].q;
  }
  doc["geqOn"] = m.geqOn;
  JsonArray gl = doc["gl"].to<JsonArray>(), gr = doc["gr"].to<JsonArray>();
  for (int i = 0; i < eq::kGeqBands; i++) { gl.add(m.gl[i]); gr.add(m.gr[i]); }
  doc["range"] = m.range; doc["fader"] = m.fader; doc["mute"] = m.mute; doc["autoHr"] = m.autoHr;
  doc["xb"] = m.xb; doc["xlo"] = m.xlo; doc["xhi"] = m.xhi;
  doc["mlo"] = m.mlo; doc["mhi"] = m.mhi;
  doc["mono"] = m.mono; doc["bal"] = m.bal;
  doc["bassOn"] = m.bassOn; doc["bassThr"] = m.bassThr;
  doc["subOn"] = m.subOn; doc["agcOn"] = m.agcOn; doc["outMax"] = m.outMax; doc["bassAuto"] = m.bassAuto;
  String s; serializeJson(doc, s);
  return s;
}

static String statusJson() {
  JsonDocument doc;
  doc["name"] = btName;
  JsonObject src = doc["source"].to<JsonObject>();
  const char* state = "disconnected";
  if (a2dp.is_connected()) state = a2dp.get_audio_state() == ESP_A2D_AUDIO_STATE_STARTED ? "playing" : "connected";
  src["state"] = state;
  if (a2dp.is_connected()) {
    String n = srcName(a2dp, 0);
    if (n.length() == 0) n = srcAddr(a2dp, 0);
    src["name"] = n;
  }
  doc["out"] = "aux";
  doc["rate"] = sampleRate;
  doc["cpu"] = cpuLoad;
  doc["stages"] = activeStages;
  doc["underruns"] = underruns;
  doc["gaps"] = gaps;
  doc["dspMaxUs"] = dspMaxUs; doc["loopMaxUs"] = loopMaxUs; dspMaxUs = 0; loopMaxUs = 0;
  doc["tSet"] = tSetUs; doc["tRecv"] = tRecvUs; doc["tWrite"] = tWriteUs; doc["tPush"] = tPushUs; tSetUs = tRecvUs = tWriteUs = tPushUs = 0;
  doc["boot"] = bootReason;
  doc["up"] = millis() / 1000;
  doc["mtu"] = bleu::connected() ? (int)bleu::mtu : 0;   // ขนาดชิ้นข้อมูล BLE (23 = เล็กสุด ส่งช้า)
  doc["headroom"] = lastHeadroom;
  doc["ceiling"] = ceilingDb;
  doc["tone"] = toneName(toneActive() ? toneType : 0); doc["toneDb"] = (float)toneDb;
  doc["ab"] = abActive();
  doc["volume"] = a2dp.get_volume();
  doc["heap"] = ESP.getFreeHeap();
  doc["heapMin"] = ESP.getMinFreeHeap();
  String s; serializeJson(doc, s);
  return s;
}

static void saveNow() {
  prefs.putString("mix", mixToJson(mix));
  prefs.putFloat("ceil", ceilingDb);
  dirty = false;
}

// ---------------- Bluetooth Serial (SPP) ----------------
static volatile uint32_t sppHandle = 0;
static StreamBufferHandle_t sppIn;      // ข้อมูลเข้าจาก SPP (callback -> loop)
static volatile bool sppEvt = false;
static volatile int sppLastEvt = -1;

static void sppCallback(esp_spp_cb_event_t ev, esp_spp_cb_param_t* p) {
  switch (ev) {
    case ESP_SPP_INIT_EVT:
      esp_spp_start_srv(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_SLAVE, 0, "EQ-Box Control");
      break;
    case ESP_SPP_SRV_OPEN_EVT:
      sppHandle = p->srv_open.handle; sppLastEvt = ev; sppEvt = true;
      break;
    case ESP_SPP_CLOSE_EVT:
      if (p->close.handle == sppHandle) sppHandle = 0;
      sppLastEvt = ev; sppEvt = true;
      break;
    case ESP_SPP_DATA_IND_EVT:
      xStreamBufferSend(sppIn, p->data_ind.data, p->data_ind.len, 0);
      break;
    default:
      break;
  }
}

static void sppBegin() {
#if !USE_SPP
  Serial.println("SPP disabled (USE_SPP 0): control via BLE / USB only");   // ประหยัดหน่วยความจำให้บลูทูธเสียง
  return;
#endif
  sppIn = xStreamBufferCreate(2048, 1);
  esp_err_t e1 = esp_spp_register_callback(sppCallback);
  esp_spp_cfg_t cfg = BT_SPP_DEFAULT_CONFIG();
  cfg.mode = ESP_SPP_MODE_CB;
  esp_err_t e2 = esp_spp_enhanced_init(&cfg);
  Serial.printf("SPP init: %s / %s\n", esp_err_to_name(e1), esp_err_to_name(e2));
}

static void sppSend(const String& s) {
  uint32_t h = sppHandle;
  if (!h) return;
  const uint8_t* d = (const uint8_t*)s.c_str();
  size_t len = s.length(), off = 0;
  while (off < len) {
    size_t n = len - off > SPP_CHUNK ? SPP_CHUNK : len - off;
    if (esp_spp_write(h, n, (uint8_t*)d + off) != ESP_OK) break;
    off += n;
    if (off < len) delay(10);
  }
}

// ---------------- คำสั่ง ----------------
// ใช้ int แทน enum: ตัวสร้าง prototype ของ Arduino วางหัวฟังก์ชันก่อนประกาศ enum
static const int FROM_USB = 0, FROM_SPP = 1, FROM_BLE = 2;

static void reply(int s, const String& line) {
  if (s == FROM_SPP) sppSend(line + "\n");
  else if (s == FROM_BLE) bleu::send(line + "\n");
  else Serial.println(line);
}

// !selftest: ทดสอบตัวประมวลเสียงบนบอร์ดจริงด้วยสัญญาณทดสอบ (ใช้ตัวประมวลผลแยก ไม่แตะเสียงที่กำลังเล่น)
// 1) เสียงไม่ถึงเพดาน = ผ่านตรงทุกบิต (หน่วง 63 ตัวอย่าง)  2) เสียงดังมากไม่เกินเพดาน
// 3) เวลาประมวลผลกรณีแย่สุดของลิมิตเตอร์  4) หลังเสียงดัง เกนกลับเป็น 1 และผ่านตรงอีกครั้ง
static void selfTest(int s) {
  const int K = 63;   // หน่วงของลิมิตเตอร์ (kLook - 1)
  // ใช้ตัวประมวลผลหลัก (พักเสียงไว้ระหว่างทดสอบ ~2 วิ) แทนการจองชุดที่สอง: ตัวประมวลผล SVF ใหญ่ขึ้น หน่วยความจำต่อเนื่องไม่พอ
  dspPause = true;
  { const uint32_t w = millis(); while (!dspPaused && millis() - w < 500) delay(1); }
  if (!dspPaused) { dspPause = false; reply(s, "@selftest err busy"); return; }
  eq::Processor* p = &dsp;
  eq::Targets* T = new (std::nothrow) eq::Targets();
  float* buf = (float*)malloc(sizeof(float) * eq::kBlock * 6);
  auto resume = [&]() { dsp.reset((float)sampleRate); dsp.setOutGain(outGain); dsp.setLimit(limitLin); stagingReady = false; pushTargets(); dsp.startFadeIn(); __sync_synchronize(); dspPause = false; };
  if (!T || !buf) { delete T; free(buf); resume(); reply(s, "@selftest err nomem heap=" + String(ESP.getFreeHeap())); return; }
  float *L = buf, *R = buf + eq::kBlock, *iL = buf + 2 * eq::kBlock, *iR = buf + 3 * eq::kBlock, *pL = buf + 4 * eq::kBlock, *pR = buf + 5 * eq::kBlock;
  uint32_t x = 12345;
  auto rnd = [&]() { x = x * 1664525u + 1013904223u; return (float)(x >> 8) * (1.0f / 8388608.0f) - 1.0f; };
  const float fs = 44100;
  p->reset(fs);
  eq::Mix base; base.bassOn = false;      // ข้อ 1-6 ทดสอบโดยปิดคุมเบส (ข้อ 7 ทดสอบคุมเบสโดยเฉพาะ)
  eq::buildTargets(base, fs, *T);
  p->setTargets(*T); p->setOutGain(1.0f); p->setLimit(1.0f);
  for (int b = 0; b < 400; b++) { memset(L, 0, sizeof(float) * eq::kBlock); memset(R, 0, sizeof(float) * eq::kBlock); p->processBlock(L, R); }
  memset(pL, 0, sizeof(float) * eq::kBlock); memset(pR, 0, sizeof(float) * eq::kBlock);
  // เทียบขาออกกับขาเข้าที่หน่วง K ตัวอย่าง (ข้ามบล็อกแรกหลังเปลี่ยนสัญญาณ)
  auto delayedDiff = [&]() {
    float d = 0;
    for (int i = 0; i < eq::kBlock; i++) {
      const int j = i - K;
      const float el = j >= 0 ? iL[j] : pL[eq::kBlock + j], er = j >= 0 ? iR[j] : pR[eq::kBlock + j];
      d = fmaxf(d, fmaxf(fabsf(L[i] - el), fabsf(R[i] - er)));
    }
    return d;
  };
  auto run = [&](int blocks, float (*gen)(float r, int n), float& outMax, float* diff, uint32_t* tMax, uint32_t* tSum) {
    static int n = 0;
    for (int b = 0; b < blocks; b++) {
      memcpy(pL, iL, sizeof(float) * eq::kBlock); memcpy(pR, iR, sizeof(float) * eq::kBlock);
      for (int i = 0; i < eq::kBlock; i++, n++) { iL[i] = L[i] = gen(rnd(), n); iR[i] = R[i] = gen(rnd(), n + 7) * 0.8f; }
      const uint32_t t0 = micros();
      p->processBlock(L, R);
      const uint32_t dt = micros() - t0;
      if (tMax && dt > *tMax) *tMax = dt;
      if (tSum) *tSum += dt;
      for (int i = 0; i < eq::kBlock; i++) outMax = fmaxf(outMax, fmaxf(fabsf(L[i]), fabsf(R[i])));
      if (diff && b > 0) *diff = fmaxf(*diff, delayedDiff());
    }
  };
  float m1 = 0, d1 = 0, m2 = 0, m3 = 0, m4 = 0, d4 = 0;
  uint32_t t3max = 0, t3sum = 0;
  run(300, [](float r, int) { return 0.5f * r; }, m1, &d1, nullptr, nullptr);                                   // 1) เบา: ผ่านตรง
  run(600, [](float r, int n) { return (n / 441) % 3 == 0 ? ((n / 220) % 2 ? 3.0f : -3.0f) : 4.0f * r; }, m2, nullptr, nullptr, nullptr);   // 2) ดังมาก
  run(600, [](float r, int n) { return 3.0f * (1.0f - n / 300000.0f) * sinf(n * 0.05f); }, m3, nullptr, &t3max, &t3sum);   // 3) ดังค่อย ๆ เบาลง
  run(500, [](float r, int n) { return 0.3f * sinf(n * 0.03f); }, m4, nullptr, nullptr, nullptr);                // 4) กลับมาเบา
  run(20, [](float r, int n) { return 0.3f * sinf(n * 0.03f); }, m4, &d4, nullptr, nullptr);
  const float thr = 0.97f, g4 = p->limiterGain();
  // 5) Mono: ซ้ายต้องเท่าขวาทุกตัวอย่าง · 6) บาลานซ์ +6: ซ้าย/ขวา = -6 dB (ลดอย่างเดียว)
  float d5 = 0, r6 = 0;
  {
    eq::Mix mm; mm.bassOn = false; mm.mono = true; eq::buildTargets(mm, fs, *T); p->setTargets(*T);
    run(300, [](float r, int n) { return 0.3f * sinf(n * 0.03f); }, m4, nullptr, nullptr, nullptr);
    for (int i = 0; i < eq::kBlock; i++) d5 = fmaxf(d5, fabsf(L[i] - R[i]));
    mm.bal = 6; eq::buildTargets(mm, fs, *T); p->setTargets(*T);
    run(300, [](float r, int n) { return 0.3f * sinf(n * 0.03f); }, m4, nullptr, nullptr, nullptr);
    float pl = 0, pr = 0; for (int i = 0; i < eq::kBlock; i++) { pl = fmaxf(pl, fabsf(L[i])); pr = fmaxf(pr, fabsf(R[i])); }
    r6 = pr > 0 ? 20.0f * log10f(pl / pr) : 0;
  }
  // 7) คุมเบส (ระดับ -10 dBFS): (ก) เบส 60 Hz ดังเกือบเต็ม → ต้องถูกกดลงใกล้ -10 · (ข) 2 kHz ดัง → ต้องไม่ถูกกด
  float b7 = 0, h7 = 0;
  {
    eq::Mix mb; mb.bassOn = true; mb.bassThr = -10; eq::buildTargets(mb, fs, *T); p->setTargets(*T);
    run(200, [](float r, int n) { return 0.89f * sinf(6.2831853f * 60.0f * n / 44100.0f); }, m4, nullptr, nullptr, nullptr);
    float pk = 0; for (int i = 0; i < eq::kBlock; i++) pk = fmaxf(pk, fabsf(L[i]));
    run(30, [](float r, int n) { return 0.89f * sinf(6.2831853f * 60.0f * n / 44100.0f); }, m4, nullptr, nullptr, nullptr);
    for (int i = 0; i < eq::kBlock; i++) pk = fmaxf(pk, fabsf(L[i]));
    b7 = 20.0f * log10f(pk > 1e-6f ? pk : 1e-6f);
    run(300, [](float r, int n) { return 0.7f * sinf(6.2831853f * 2000.0f * n / 44100.0f); }, m4, nullptr, nullptr, nullptr);
    float ph = 0; for (int i = 0; i < eq::kBlock; i++) ph = fmaxf(ph, fabsf(L[i]));
    h7 = 20.0f * log10f(ph / 0.7f);
  }
  const bool ok7 = b7 < -7.0f && b7 > -11.5f && fabsf(h7) < 0.3f;
  // 8) ตัดเบสลึก 35 Hz: 20 Hz ต้องลดมาก · 80 Hz แทบไม่เปลี่ยน  ·  AGC: เพลงเบา -30 dBFS → +6 (เพดาน) · เพลงดัง -6 dBFS → ราว -8
  float s20 = 0, s80 = 0, aq = 0, al = 0;
  {
    eq::Mix ms; ms.bassOn = false; ms.subOn = true; eq::buildTargets(ms, fs, *T); p->setTargets(*T);
    run(300, [](float r, int n) { return 0.5f * sinf(6.2831853f * 20.0f * n / 44100.0f); }, m4, nullptr, nullptr, nullptr);
    float pk = 0; for (int i = 0; i < eq::kBlock; i++) pk = fmaxf(pk, fabsf(L[i]));
    run(40, [](float r, int n) { return 0.5f * sinf(6.2831853f * 20.0f * n / 44100.0f); }, m4, nullptr, nullptr, nullptr);
    for (int i = 0; i < eq::kBlock; i++) pk = fmaxf(pk, fabsf(L[i]));
    s20 = 20.0f * log10f(pk / 0.5f > 1e-6f ? pk / 0.5f : 1e-6f);
    run(300, [](float r, int n) { return 0.5f * sinf(6.2831853f * 80.0f * n / 44100.0f); }, m4, nullptr, nullptr, nullptr);
    pk = 0; for (int i = 0; i < eq::kBlock; i++) pk = fmaxf(pk, fabsf(L[i]));
    run(20, [](float r, int n) { return 0.5f * sinf(6.2831853f * 80.0f * n / 44100.0f); }, m4, nullptr, nullptr, nullptr);
    for (int i = 0; i < eq::kBlock; i++) pk = fmaxf(pk, fabsf(L[i]));
    s80 = 20.0f * log10f(pk / 0.5f);
    eq::Mix ma; ma.bassOn = false; ma.agcOn = true; eq::buildTargets(ma, fs, *T); p->setTargets(*T);
    run(4000, [](float r, int n) { return 0.0447f * sinf(6.2831853f * 1000.0f * n / 44100.0f); }, m4, nullptr, nullptr, nullptr);
    aq = p->agcDb();
    run(1500, [](float r, int n) { return 0.7f * sinf(6.2831853f * 1000.0f * n / 44100.0f); }, m4, nullptr, nullptr, nullptr);
    al = p->agcDb();
  }
  const bool ok8 = s20 < -15.0f && s80 > -1.5f && aq > 5.5f && aq < 6.05f && al < -7.0f && al > -9.0f;
  const bool ok5 = d5 == 0, ok6 = fabsf(r6 + 6.0f) < 0.01f;
  const bool ok1 = d1 == 0, ok2 = m2 <= thr * 1.000001f && m3 <= thr * 1.000001f, ok4 = g4 == 1.0f && d4 == 0 && ok5 && ok6;
  const float blockUs = 1e6f * eq::kBlock / fs;
  String r = String("@selftest ") + (ok1 && ok2 && ok4 && ok7 && ok8 ? "PASS" : "FAIL") +
    " | 1)passthrough diff=" + String(d1, 9) + (ok1 ? " ok" : " BAD") +
    " | 2)loud max=" + String(20.0f * log10f(fmaxf(m2, m3)), 3) + "dBFS ceil=" + String(20.0f * log10f(thr), 3) + (ok2 ? " ok" : " BAD") +
    " | 3)cpu avg=" + String(t3sum / 600) + "us max=" + String(t3max) + "us of " + String(blockUs, 0) + "us" +
    " | 4)gain=" + String(g4, 7) + " diff=" + String(d4, 9) + (g4 == 1.0f && d4 == 0 ? " ok" : " BAD") +
    " | 5)mono L-R=" + String(d5, 9) + (ok5 ? " ok" : " BAD") +
    " | 6)bal+6 L/R=" + String(r6, 2) + "dB" + (ok6 ? " ok" : " BAD") +
    " | 7)bass60Hz=" + String(b7, 1) + "dBFS(thr-10) 2kHz=" + String(h7, 2) + "dB" + (ok7 ? " ok" : " BAD") +
    " | 8)sub20Hz=" + String(s20, 1) + "dB 80Hz=" + String(s80, 1) + "dB agcQuiet=+" + String(aq, 1) + " agcLoud=" + String(al, 1) + (ok8 ? " ok" : " BAD") +
    " | heap=" + String(ESP.getFreeHeap());
  delete T; free(buf);
  resume();   // คืนค่าที่ใช้อยู่ แล้วเพลงค่อย ๆ ดังกลับ
  reply(s, r);
}

static void handleLine(int s, String l) {
  l.trim();
  if (l == "!selftest") { selfTest(s); return; }
  if (l.startsWith("!mix ") || l.startsWith("!mixp ")) {
    // !mix = ค่าครบชุด · !mixp = เฉพาะที่เปลี่ยน (ข้อความสั้น บลูทูธไม่แย่งเวลารับเพลง = ลากแล้วเสียงไม่สะดุด)
    const bool patch = l[4] == 'p';
    eq::Mix m;
    String body = l.substring(patch ? 6 : 5);
    if (!(patch ? parseMix(body.c_str(), body.length(), m, mix) : parseMix(body.c_str(), body.length(), m))) { reply(s, "@err bad json"); return; }
    if (m.fader > ceilingDb) m.fader = ceilingDb;   // Main เกินเพดานไม่ได้ (กันเสียงกระโดดตอนเพิ่มเพดานทีหลัง)
    mix = m;
    pushTargets();
    dirty = true; dirtySince = millis();
    reply(s, "@ok mix");
  } else if (l == "!get") {
    reply(s, "@mix " + mixToJson(mix));
  } else if (l == "!status") {
    reply(s, "@status " + statusJson());
  } else if (l.startsWith("!psave ")) {
    // บันทึกค่าปัจจุบันลงช่อง 1-3 (เก็บใน NVS ใช้ได้ทุกเครื่องที่ต่อกล่อง)
    int n = l.substring(7).toInt();
    if (n < 1 || n > 3) { reply(s, "@err slot"); return; }
    prefs.putString((String("p") + n).c_str(), mixToJson(mix));
    reply(s, "@ok psave");
  } else if (l.startsWith("!pload ")) {
    // เรียกค่าจากช่อง: Main และ Mute คงเดิม (กันเสียงดังขึ้นทันที)
    int n = l.substring(7).toInt();
    if (n < 1 || n > 3) { reply(s, "@err slot"); return; }
    String saved = prefs.getString((String("p") + n).c_str(), "");
    eq::Mix m;
    if (!saved.length() || !parseMix(saved.c_str(), saved.length(), m)) { reply(s, "@err empty"); return; }
    m.fader = mix.fader; m.mute = mix.mute; m.mono = mix.mono; m.bal = mix.bal; m.bassOn = mix.bassOn; m.bassThr = mix.bassThr; m.subOn = mix.subOn; m.agcOn = mix.agcOn; m.outMax = mix.outMax; m.bassAuto = mix.bassAuto;   // ค่าของลำโพงคงเดิม
    mix = m;
    pushTargets();
    dirty = true; dirtySince = millis();
    reply(s, "@mix " + mixToJson(mix));
  } else if (l.startsWith("!pdel ")) {
    int n = l.substring(6).toInt();
    if (n < 1 || n > 3) { reply(s, "@err slot"); return; }
    prefs.remove((String("p") + n).c_str());
    prefs.remove((String("n") + n).c_str());   // ลบชื่อช่องด้วย
    reply(s, "@ok pdel");
  } else if (l == "!ab on" || l == "!ab off") {
    // A/B: on = ฟังต้นฉบับ (หน้าเว็บส่งซ้ำทุก 5 วินาทีระหว่างกดค้าง) · off = กลับเป็นเสียงที่ปรับ
    abUntil = l == "!ab on" ? millis() + 15000 : millis();
    pushTargets();
    reply(s, String("@ab ") + (abActive() ? "on " : "off ") + String(abMatchDb, 1));
  } else if (l.startsWith("!pname ")) {
    // ตั้งชื่อช่องบันทึก: !pname 2 ในรถ  (ว่าง = ลบชื่อ) · ไม่เกิน 48 ไบต์ ตัด | และอักขระควบคุมทิ้ง
    const int n = l.substring(7, 8).toInt();
    if (n < 1 || n > 3) { reply(s, "@err slot"); return; }
    String nm = l.length() > 9 ? l.substring(9) : String("");
    String clean; for (size_t i = 0; i < nm.length(); i++) { const char c = nm[i]; if (c == '|' || (uint8_t)c < 32) continue; clean += c; }
    clean.trim();
    while (clean.length() > 48) { size_t k = 48; while (k > 0 && ((uint8_t)clean[k] & 0xC0) == 0x80) k--; clean = clean.substring(0, k); }   // ไม่ตัดกลางตัวอักษรไทย (UTF-8)
    const String key = String("n") + n;
    if (clean.length()) prefs.putString(key.c_str(), clean); else prefs.remove(key.c_str());
    reply(s, "@ok pname");
  } else if (l == "!pnames") {
    String r = "@pnames ";
    for (int n = 1; n <= 3; n++) { if (n > 1) r += '|'; r += prefs.getString((String("n") + n).c_str(), ""); }
    reply(s, r);
  } else if (l == "!plist") {
    String r = "@plist ";
    for (int n = 1; n <= 3; n++) { if (n > 1) r += ','; r += prefs.isKey((String("p") + n).c_str()) ? '1' : '0'; }
    reply(s, r);
  } else if (l == "!spec on") {
    specDest = s; specFull = false; specResult = false; specFill = 0; __sync_synchronize(); specWant = true;
    reply(s, "@ok spec");
  } else if (l == "!spec off") {
    specWant = false;
    reply(s, "@ok spec");
  } else if (l.startsWith("!tone")) {
    // !tone off | !tone pink -30 | !tone sweep -30  (ระดับ -40..-12 dB) ต้องส่งซ้ำภายใน 30 วินาที ไม่งั้นปิดเอง
    String a = l.substring(5); a.trim();
    const int sp = a.indexOf(' ');
    const String kind = sp < 0 ? a : a.substring(0, sp);
    if (sp >= 0) { const float d = a.substring(sp + 1).toFloat(); if (isfinite(d)) toneDb = eq::clampf(d, TONE_MIN_DB, TONE_MAX_DB); }
    if (kind == "pink" || kind == "sweep") { toneType = kind == "pink" ? 1 : 2; toneUntil = millis() + 30000; }
    else if (kind == "off" || kind.length() == 0) toneType = 0;
    else { reply(s, "@err tone"); return; }
    reply(s, String("@tone ") + toneName(toneType) + " " + String((float)toneDb, 1));
  } else if (l == "!ceil?") {
    reply(s, String("@ceil ") + String(ceilingDb, 1));
  } else if (l.startsWith("!ceil ")) {
    float v = l.substring(6).toFloat();
    if (!isfinite(v)) { reply(s, "@err ceil"); return; }
    ceilingDb = eq::clampf(v, CEILING_MIN_DB, CEILING_MAX_DB);
    if (mix.fader > ceilingDb) mix.fader = ceilingDb;   // ลดเพดานต่ำกว่า Main: ดึง Main ลงตาม (เบาลงเท่านั้น)
    pushTargets();
    saveNow();
    reply(s, String("@ceil ") + String(ceilingDb, 1));
  } else if (s == FROM_USB) {
    // คำสั่งสำรองเดิมทาง USB
    if (l.startsWith("c ")) { ceilingDb = eq::clampf(l.substring(2).toFloat(), CEILING_MIN_DB, CEILING_MAX_DB); if (mix.fader > ceilingDb) mix.fader = ceilingDb; pushTargets(); saveNow(); }
    else if (l == "r") { mix = eq::Mix(); pushTargets(); saveNow(); }
    Serial.printf("ceiling=%.1f dB cpu=%.1f%% stages=%d heap=%u min=%u rate=%u underruns=%u headroom=%.1f\n",
                  ceilingDb, cpuLoad, activeStages, ESP.getFreeHeap(), ESP.getMinFreeHeap(), sampleRate, underruns, lastHeadroom);
  } else if (l.length()) {
    reply(s, "@err unknown");
  }
}

// อ่านทีละไบต์จนเจอขึ้นบรรทัดใหม่ (ไม่บล็อก)
static void pollInput() {
  static String usbLine, sppLine, bleLine;
  if (bleu::inBuf) {
    uint8_t bb[128]; size_t bn;
    while ((bn = xStreamBufferReceive(bleu::inBuf, bb, sizeof bb, 0)) > 0) {
      for (size_t i = 0; i < bn; i++) {
        char c = (char)bb[i];
        if (c == '\n') { handleLine(FROM_BLE, bleLine); bleLine = ""; }
        else if (c != '\r') { if (bleLine.length() < MAX_LINE) bleLine += c; }
      }
    }
  }
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') { handleLine(FROM_USB, usbLine); usbLine = ""; }
    else if (c != '\r') { if (usbLine.length() < MAX_LINE) usbLine += c; }
  }
  uint8_t buf[128];
  size_t n;
  while (sppIn && (n = xStreamBufferReceive(sppIn, buf, sizeof buf, 0)) > 0) {   // ปิด SPP = ไม่มีบัฟเฟอร์
    for (size_t i = 0; i < n; i++) {
      char c = (char)buf[i];
      if (c == '\n') { handleLine(FROM_SPP, sppLine); sppLine = ""; }
      else if (c != '\r') { if (sppLine.length() < MAX_LINE) sppLine += c; }
    }
  }
}

// ---- ชื่อบลูทูธ ----
static bool validName(const String& n) {
  if (n.length() < 1 || n.length() > 31) return false;
  for (size_t i = 0; i < n.length(); i++) if ((uint8_t)n[i] < 0x20 || n[i] == 0x7f) return false;
  return true;
}

static void loadConfig() {
  // กดปุ่ม BOOT ค้างตอนเปิดเครื่อง -> คืนค่าเริ่มต้น
  pinMode(PIN_RESET_BTN, INPUT_PULLUP);
  uint32_t t0 = millis();
  while (digitalRead(PIN_RESET_BTN) == LOW && millis() - t0 < 3000) delay(10);
  if (millis() - t0 >= 3000) {
    prefs.remove("btName");
    Serial.println("config reset to defaults");
  }
  btName = prefs.getString("btName", DEF_BT_NAME);
  if (!validName(btName)) btName = DEF_BT_NAME;
}

void setup() {
  Serial.begin(115200);
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: bootReason = "poweron"; break;   // เสียบไฟใหม่
    case ESP_RST_BROWNOUT: bootReason = "brownout"; break; // ไฟตก (แหล่งจ่ายไม่พอ/สายหลวม/ช็อต)
    case ESP_RST_PANIC: bootReason = "panic"; break;       // โปรแกรมพัง
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: bootReason = "watchdog"; break;
    case ESP_RST_SW: bootReason = "software"; break;
    case ESP_RST_EXT: bootReason = "button"; break;        // กดปุ่ม EN
    default: bootReason = "other"; break;
  }
  Serial.printf("\nEQ-Box start (%s), heap=%u\n", bootReason, ESP.getFreeHeap());

  // 1) โหลดค่าจาก NVS
  prefs.begin("eqbox", false);
  loadConfig();
  ceilingDb = eq::clampf(prefs.getFloat("ceil", CEILING_DEFAULT_DB), CEILING_MIN_DB, CEILING_MAX_DB);
  String saved = prefs.getString("mix", "");
  if (saved.length() && parseMix(saved.c_str(), saved.length(), mix)) Serial.println("loaded mix from NVS");
  else mix = eq::Mix();
  if (mix.fader > ceilingDb) mix.fader = ceilingDb;
  updateOutGain();

  // 2) I2S ไป PCM5102 (ไม่มี Wi-Fi แล้ว RAM พอ กลับไปใช้บัฟเฟอร์ขนาดเดิม)
  auto cfg = i2s.defaultConfig(TX_MODE);
  cfg.pin_bck = PIN_BCK; cfg.pin_ws = PIN_LCK; cfg.pin_data = PIN_DIN;
  cfg.sample_rate = 44100; cfg.channels = 2; cfg.bits_per_sample = 16;
  cfg.buffer_count = 10; cfg.buffer_size = 256;  // เฟรม: 10 KB (~58 ms) ทนการเขียนแฟลชครั้งเดียว (~25–30 ms ชิปหยุด) ได้โดยเสียงไม่ขาด
  i2s.begin(cfg);

  // 3) DSP บน core 1
  sbuf = xStreamBufferCreate(BLOCK_BYTES * 24, BLOCK_BYTES);   // 12 KB (~70 ms) + I2S 35 ms (วัดแล้วเพลงแทบไม่สะดุด: เหลือหน่วยความจำให้ตัวกรอง SVF)
  pushTargets();
  xTaskCreatePinnedToCore(dspTask, "dsp", 4096, nullptr, configMAX_PRIORITIES - 2, nullptr, DSP_CORE);
  xTaskCreatePinnedToCore(specTask, "spec", 3072, nullptr, 1, nullptr, 0);

  // 4) บลูทูธ: ดักข้อมูลเอง (false = ไลบรารีไม่เขียน I2S เอง) + SPP สำหรับรับคำสั่ง
  a2dp.set_stream_reader(onAudio, false);
  a2dp.set_sample_rate_callback(onRate);
  a2dp.set_auto_reconnect(true);
  a2dp.set_default_bt_mode(ESP_BT_MODE_BTDM);   // Classic + BLE พร้อมกัน
  a2dp.start(btName.c_str());
  sppBegin();
  bleu::begin(btName.c_str());
  Serial.printf("BT name \"%s\" (audio + serial control)  heap=%u maxBlock=%u\n",
                btName.c_str(), ESP.getFreeHeap(), ESP.getMaxAllocHeap());
}

void loop() {
  static uint32_t tVol = 0, tLog = 0;
  uint32_t now = millis();
  pollInput();
  if (specResult) {
    // "@spec i0,i1,...,i30|o0,...,o30" (dBFS ปัดเป็นจำนวนเต็ม)
    String sl; sl.reserve(320); sl = "@spec ";
    for (int b = 0; b < eq::kGeqBands; b++) { if (b) sl += ','; sl += (int)lroundf(eq::clampf(bandIn[b], -99, 12)); }
    sl += '|';
    for (int b = 0; b < eq::kGeqBands; b++) { if (b) sl += ','; sl += (int)lroundf(eq::clampf(bandOut[b], -99, 12)); }
    sl += '|'; sl += String(limHoldDb, 1); limHoldDb = 0;   // ลิมิตเตอร์ลดกี่ dB
    sl += '|'; sl += String(bassHoldDb, 1); bassHoldDb = 0;  // คุมเบสลดกี่ dB
    sl += '|'; sl += String(dsp.agcDb(), 1);                  // AGC ปรับความดังกี่ dB
    sl += '|'; sl += String(dsp.bassAutoDb(), 1);             // เบสอัตโนมัติดันกี่ dB
    if (specWant) reply(specDest, sl);
    specResult = false;
    __sync_synchronize();
    specFull = false;          // ให้ DSP เก็บชุดใหม่
  }
  if (bleu::connChanged) {
    bleu::connChanged = false;
    Serial.printf("ble: %s heap=%u\n", bleu::connected() ? "connected" : "disconnected", ESP.getFreeHeap());
    if (!bleu::connected() && specDest == FROM_BLE) specWant = false;
  }
  if (bleu::mtuChanged && bleu::ready()) {
    bleu::mtuChanged = false;
    reply(FROM_BLE, String("@mtu ") + bleu::mtu);   // หน้าเว็บแบ่งก้อนที่เขียนเข้ามาตามนี้
  }
  if (sppEvt) {
    sppEvt = false;
    if (sppLastEvt == ESP_SPP_CLOSE_EVT && specDest == FROM_SPP) specWant = false;
    Serial.printf("spp: %s heap=%u\n", sppLastEvt == ESP_SPP_SRV_OPEN_EVT ? "control connected" : "control closed", ESP.getFreeHeap());
  }
  if (now - tVol > 50) { tVol = now; updateOutGain(); }
  if (rateChanged) { rateChanged = false; pushTargets(); }   // ความถี่เปลี่ยน -> คำนวณสัมประสิทธิ์ใหม่
  { static bool abWas = false; const bool ab = abActive(); if (ab != abWas) { abWas = ab; pushTargets(); } }   // A/B เปิด/หมดเวลา
  // ใช้เวลาปัจจุบัน (ไม่ใช่ now ที่จดก่อน pollInput): เดิม dirtySince ใหม่กว่า now → ลบแล้วติดลบวนเป็นเลขมหาศาล
  // → บันทึกลงแฟลชทันทีทุกครั้งที่ได้ค่าใหม่ (ระหว่างลาก EQ เขียนแฟลชทุก 0.12 วิ ชิปหยุด ~25 ms ทุกครั้ง = เสียงแครก/ขาด)
  if (dirty && (int32_t)(millis() - dirtySince) > (int32_t)SAVE_DELAY_MS) saveNow();
  if (now - tLog > 5000) {
    tLog = now;
    Serial.printf("cpu=%.1f%% stages=%d heap=%u min=%u maxBlock=%u bt=%d spp=%d ble=%d rate=%u underruns=%u gaps=%u boot=%s up=%us mtu=%d\n",
                  cpuLoad, activeStages, ESP.getFreeHeap(), ESP.getMinFreeHeap(), ESP.getMaxAllocHeap(),
                  (int)a2dp.is_connected(), sppHandle ? 1 : 0, (int)bleu::connected(), sampleRate, underruns, gaps, bootReason, (unsigned)(millis() / 1000), bleu::connected() ? (int)bleu::mtu : 0);
  }
  delay(2);
}
