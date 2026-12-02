// eq_dsp.h — แกน DSP ของ EQ Box (ไม่พึ่ง Arduino คอมไพล์ทดสอบบนคอมได้)
// สูตรตรงกับ <script id="dsp-core"> ใน eq-mixer.html ทุกบรรทัด
//
// ลำดับสัญญาณ: Trim -> Low cut -> TONE(3) -> PEQ(8) -> headroom -> แยก L/R
//              -> GEQ 31 แถบต่อช่อง -> Main fader / Mute -> ระดับเสียงมือถือ -> เพดานเสียง
// ระบบเป็นเชิงเส้น จึงรวม headroom ไว้ในเกนขาออกได้โดยผลลัพธ์เท่าเดิม
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif

namespace eq {

static const int kBlock = 128;          // เฟรมต่อบล็อก (เท่ากับ render quantum ของ Web Audio)
static const int kPeqMax = 8;
static const int kGeqBands = 31;
static const int kXover = 12;                        // ครอสโอเวอร์ 4 ช่อง (12..15): LR4 = Butterworth 2 ตัวต่อกัน
static const int kShared = 1 + 3 + kPeqMax + 4;      // (ว่าง) + tone + PEQ + ครอสโอเวอร์ = 16
static const int kStages = kShared + 2 * kGeqBands;  // 78
enum XoMode : uint8_t { XO_ALL = 0, XO_LOW, XO_MID, XO_HIGH, XO_N };
static const char* const kXoName[XO_N] = {"all", "low", "mid", "high"};
static const float kGlideSec = 0.120f;              // ตัวกรอง EQ เลื่อนไปถึงค่าใหม่ใน 0.12 วิ ด้วยความเร็วคงที่ (เท่าจังหวะที่หน้าเว็บส่งค่า → ไหลต่อเนื่องตามนิ้ว)
static const float kSmoothSec = 0.020f;              // เทียบ setTargetAtTime 20 ms (ลอง 60 ms แล้วของจริงแครกมากขึ้น จึงคืนค่าเดิม)

static const float kGeqFreq[kGeqBands] = {
    20, 25, 31.5f, 40, 50, 63, 80, 100, 125, 160, 200, 250, 315, 400, 500, 630,
    800, 1000, 1250, 1600, 2000, 2500, 3150, 4000, 5000, 6300, 8000, 10000, 12500, 16000, 20000};

enum FType : uint8_t { PK = 0, LS, HS, HP, LP, NT, BP, NTYPES };
static const char* const kTypeName[NTYPES] = {"pk", "ls", "hs", "hp", "lp", "nt", "bp"};

inline int typeFromName(const char* s) {
  if (!s) return -1;
  for (int i = 0; i < NTYPES; i++)
    if (strcmp(s, kTypeName[i]) == 0) return i;
  return -1;
}
inline bool typeHasGain(int t) { return t == PK || t == LS || t == HS; }

struct Coef { float b0, b1, b2, a1, a2; };
static const Coef kIdentity = {1, 0, 0, 0, 0};

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float dbToLin(float db) { return powf(10.0f, db / 20.0f); }

// ---- RBJ Audio EQ Cookbook (เทียบ coef() ใน eq-mixer.html) ----
inline Coef coef(int t, float f, float g, float q, float fs) {
  if (typeHasGain(t) && g == 0.0f) return kIdentity;   // เกน 0 = ผ่านตรง (ข้ามได้)
  f = clampf(f, 1.0f, 0.49f * fs);
  q = q < 0.05f ? 0.05f : q;
  double A = pow(10.0, g / 40.0);
  double w = 2.0 * M_PI * f / fs, c = cos(w), s = sin(w), al = s / (2.0 * q);
  double b0, b1, b2, a0, a1, a2, sa = 2.0 * sqrt(A) * al;
  switch (t) {
    case PK: b0 = 1 + al * A; b1 = -2 * c; b2 = 1 - al * A; a0 = 1 + al / A; a1 = -2 * c; a2 = 1 - al / A; break;
    case LS: b0 = A * ((A + 1) - (A - 1) * c + sa); b1 = 2 * A * ((A - 1) - (A + 1) * c);
             b2 = A * ((A + 1) - (A - 1) * c - sa); a0 = (A + 1) + (A - 1) * c + sa;
             a1 = -2 * ((A - 1) + (A + 1) * c); a2 = (A + 1) + (A - 1) * c - sa; break;
    case HS: b0 = A * ((A + 1) + (A - 1) * c + sa); b1 = -2 * A * ((A - 1) + (A + 1) * c);
             b2 = A * ((A + 1) + (A - 1) * c - sa); a0 = (A + 1) - (A - 1) * c + sa;
             a1 = 2 * ((A - 1) - (A + 1) * c); a2 = (A + 1) - (A - 1) * c - sa; break;
    case HP: b0 = (1 + c) / 2; b1 = -(1 + c); b2 = (1 + c) / 2; a0 = 1 + al; a1 = -2 * c; a2 = 1 - al; break;
    case LP: b0 = (1 - c) / 2; b1 = 1 - c; b2 = (1 - c) / 2; a0 = 1 + al; a1 = -2 * c; a2 = 1 - al; break;
    case NT: b0 = 1; b1 = -2 * c; b2 = 1; a0 = 1 + al; a1 = -2 * c; a2 = 1 - al; break;
    case BP: b0 = al; b1 = 0; b2 = -al; a0 = 1 + al; a1 = -2 * c; a2 = 1 - al; break;
    default: return kIdentity;
  }
  Coef r = {(float)(b0 / a0), (float)(b1 / a0), (float)(b2 / a0), (float)(a1 / a0), (float)(a2 / a0)};
  return r;
}

// ---- SVF (state variable filter แบบ trapezoidal ของ Andrew Simper / Cytomic) ----
// ให้การตอบสนองเท่า RBJ ข้างบน (ต่างไม่เกิน ~0.06 dB) แต่ "ลากค่าระหว่างเล่น" ได้เนียน:
// สถานะภายในเป็นค่าจริงของตัวกรอง (ไม่ขึ้นกับสัมประสิทธิ์แบบ TDF2) และแม่นในทศนิยม 32 บิตแม้เบสต่ำ Q แคบ
// out = m0*v0 + m1*v1 + m2*v2 (v1 = band, v2 = low)
struct Svf { float a1, a2, a3, m0, m1, m2; };
static const Svf kSvfId = {1, 0, 0, 1, 0, 0};
// w = สัดส่วนผสม (0 = ผ่านตรง, 1 = ตัวกรองเต็มที่) ใช้ค่อย ๆ เปิด/ปิดตัวกรองที่ไม่มีเกน (HP/LP/notch/BP)
inline Svf svfCoef(int t, float f, float g, float q, float w, float fs) {
  f = clampf(f, 1.0f, 0.49f * fs);
  q = q < 0.05f ? 0.05f : q;
  // คิดแบบ float (ชิปมี FPU สำหรับ float แต่ double ต้องคำนวณด้วยซอฟต์แวร์ ช้ามาก · SVF แม่นพอใน float)
  const float A = powf(10.0f, g * 0.025f);
  float G = tanf((float)M_PI * f / fs), k = 1.0f / q, m0 = 1, m1 = 0, m2 = 0;
  switch (t) {
    case PK: k = 1.0f / (q * A); m1 = k * (A * A - 1); break;
    case LS: G /= sqrtf(A); m1 = k * (A - 1); m2 = A * A - 1; break;
    case HS: G *= sqrtf(A); m0 = A * A; m1 = k * (1 - A) * A; m2 = 1 - A * A; break;
    case HP: m1 = -k; m2 = -1; break;
    case LP: m0 = 0; m2 = 1; break;
    case NT: m1 = -k; break;
    case BP: m0 = 0; m1 = k; break;
    default: break;
  }
  m0 = 1 + w * (m0 - 1); m1 *= w; m2 *= w;   // ผสมกับเสียงตรงตาม w (w = 0 ผ่านตรงพอดีทุกบิต)
  const float a1 = 1.0f / (1.0f + G * (G + k)), a2 = G * a1, a3 = G * a2;
  Svf r = {a1, a2, a3, m0, m1, m2};
  return r;
}
// ค่าเป้าหมายของตัวกรองแต่ละช่อง (on = false → ไม่ใช้ ผ่านตรง)
struct StageP { uint8_t t, on; float f, g, q; };

// ขนาดการตอบสนอง (dB) ของ biquad ที่ความถี่ f
inline double magDb(const Coef& k, double f, double fs) {
  double w = 2.0 * M_PI * f / fs, c1 = cos(w), s1 = sin(w), c2 = cos(2 * w), s2 = sin(2 * w);
  double nr = k.b0 + k.b1 * c1 + k.b2 * c2, ni = -(k.b1 * s1 + k.b2 * s2);
  double dr = 1 + k.a1 * c1 + k.a2 * c2, di = -(k.a1 * s1 + k.a2 * s2);
  double n = nr * nr + ni * ni, d = dr * dr + di * di;
  if (d < 1e-30) d = 1e-30;
  if (n < 1e-30) n = 1e-30;
  return 10.0 * log10(n / d);
}

// ---- ค่าทั้งหมดของหน้าเว็บ (ตรงกับ JSON ที่ POST /mix) ----
struct PeqPoint { uint8_t t; float f, g, q; };
struct Mix {
  float tb = 0, tm = 0, tt = 0;
  float tbf = 100, tmf = 1000, ttf = 8000;   // ความถี่ของ TONE เบส/กลาง/แหลม (Hz)
  float trim = 0;
  bool hpfOn = false; float hpf = 80;
  bool peqOn = true; uint8_t nPeq = 0; PeqPoint peq[kPeqMax];
  bool geqOn = true; float gl[kGeqBands] = {0}, gr[kGeqBands] = {0};
  int range = 12; float fader = 0; bool mute = false;
  bool autoHr = false;  // true = ลดเกนรวมเท่าจุดสูงสุดของ EQ (แบบเดิม), false = ใช้ลิมิตเตอร์ปลายทาง (EQ ดันแล้วดังขึ้นจริง)
  uint8_t xb = 7;       // ครอสโอเวอร์ทดสอบลำโพง: ช่องที่เปิด bit0 เบส, bit1 กลาง, bit2 แหลม (7 = เปิดครบ = ผ่านตรง)
  float xlo = 250, xhi = 3000;   // ช่องเบส: ตัดบนที่ xlo · ช่องแหลม: ตัดล่างที่ xhi (Hz)
  float mlo = 250, mhi = 3000;   // ช่องกลาง: ตัดล่าง mlo ถึงตัดบน mhi (ตั้งอิสระจากช่องอื่น)
  bool mono = false;             // true = รวมซ้าย+ขวาเป็นเสียงเดียว (ค่าเฉลี่ย ไม่ดังขึ้น)
  float bal = 0;                 // บาลานซ์ dB -12..+12: บวก = ลดฝั่งซ้าย (ขวาเด่น) · ลบ = ลดฝั่งขวา · ไม่เพิ่มเสียงฝั่งใดเลย
  bool bassOn = true;            // คุมเบสอัตโนมัติ: เบส (<150 Hz) ดังเกิน bassThr → กดเฉพาะเบสลง (กันลำโพง/หูฟังเสียหายเมื่อเจอเพลงเบสหนัก)
  float bassThr = -10;           // ระดับเบสสูงสุด dBFS (-30..0) วัดที่ขาออกก่อนลิมิตเตอร์
  bool subOn = false;            // ตัดเบสลึก (subsonic) 35 Hz 24 dB/oct กันดอกซับขยับเกิน
  bool agcOn = false;            // ปรับความดังให้เท่ากันทุกเพลง (AGC)
  bool bassAuto = false;         // เบสอัตโนมัติ: เพลงเบสน้อย → ดันเบสขึ้นให้ใกล้เพลงทั่วไป (สูงสุด +9 dB)
  float outMax = 0;              // ระดับส่งออกสูงสุด dB (-30..0): ลดทั้งก้อนหลังลิมิตเตอร์ พีกไม่เกินค่านี้ (กันหูฟัง/มิกซ์แตก)
  // หมายเหตุ: trim และ hpf ยังอยู่เพื่อให้อ่าน JSON เก่าได้ แต่ไม่มีผลกับเสียงแล้ว (ถอดออกจากหน้าเว็บ)
};

// ตัดค่าทุกฟิลด์ให้อยู่ในช่วงที่อนุญาต (เรียกหลัง parse ทุกครั้ง)
inline void sanitize(Mix& m) {
  m.tb = clampf(m.tb, -10, 10); m.tm = clampf(m.tm, -10, 10); m.tt = clampf(m.tt, -10, 10);
  m.tbf = clampf(m.tbf, 30, 300); m.tmf = clampf(m.tmf, 300, 5000); m.ttf = clampf(m.ttf, 2000, 16000);
  m.trim = clampf(m.trim, -12, 12);
  m.hpf = clampf(m.hpf, 20, 400);
  m.xb &= 7;
  m.xlo = clampf(m.xlo, 30, 1000);
  m.xhi = clampf(m.xhi, 1000, 16000);
  m.mlo = clampf(m.mlo, 40, 2000);
  m.mhi = clampf(m.mhi, 500, 16000);
  if (m.mhi < m.mlo * 1.5f) m.mhi = m.mlo * 1.5f;
  if (m.nPeq > kPeqMax) m.nPeq = kPeqMax;
  for (int i = 0; i < m.nPeq; i++) {
    PeqPoint& p = m.peq[i];
    if (p.t >= NTYPES) p.t = PK;
    p.f = clampf(p.f, 20, 20000); p.g = clampf(p.g, -18, 18);   // PEQ ±18 dB p.q = clampf(p.q, 0.3f, 10);
    if (!typeHasGain(p.t)) p.g = 0;
  }
  if (m.range != 6) m.range = 12;
  for (int i = 0; i < kGeqBands; i++) {
    m.gl[i] = clampf(m.gl[i], -(float)m.range, (float)m.range);
    m.gr[i] = clampf(m.gr[i], -(float)m.range, (float)m.range);
  }
  m.fader = clampf(m.fader, -60, 10);
  m.bal = clampf(m.bal, -12, 12);
  m.bassThr = clampf(m.bassThr, -30, 0);
  m.outMax = clampf(m.outMax, -30, 0);
}

// ค่าเป้าหมายที่ส่งให้ DSP (คำนวณนอกเธรดเสียง)
struct Targets {
  Coef st[kStages];   // 0..15 ใช้ร่วม L/R (12..15 ครอสโอเวอร์), 16..46 GEQ L, 47..77 GEQ R  (ใช้คำนวณกราฟ/จุดสูงสุด)
  StageP sp[kStages]; // พารามิเตอร์ของช่องเดียวกัน (ตัวประมวลผลเสียงใช้ค่านี้ เลื่อนความถี่/เกน/Q จริงอย่างต่อเนื่อง)
  float pre;          // Trim
  float post;         // headroom * fader * mute (ยังไม่รวมเพดานเสียงและระดับเสียงมือถือ)
  float peakDb;       // จุดสูงสุดของการตอบสนองรวม
  float headroomDb;   // เกนที่ลด (<= 0)
  // ครอสโอเวอร์แบบขนาน: แยกเป็น 3 ทาง (LR4 = biquad ละ 2 ตัว) แล้วรวมเฉพาะช่องที่เปิด
  Coef xc[4];         // 0 LP เบส(xlo), 1 HP กลาง(mlo), 2 LP กลาง(mhi), 3 HP แหลม(xhi)
  float xf[4];        // ความถี่ตัดของ xc[0..3] (Hz) ตัวประมวลผลใช้ค่านี้กับ SVF
  float xg[3];        // เกนแต่ละช่อง 0/1
  bool xon;           // false = เปิดครบ ผ่านตรง
  float mono;         // 0 = สเตอริโอ, 1 = รวมเป็นโมโน
  float balL, balR;   // เกนบาลานซ์ (<= 1 เสมอ)
  bool bassOn;        // คุมเบสอัตโนมัติ
  bool agcOn;         // ปรับความดังเท่ากันทุกเพลง
  float outTrim;      // เกนส่งออก (เชิงเส้น) จาก outMax
  bool bassAuto;      // เบสอัตโนมัติ
  float bassThr;      // ระดับเบสสูงสุด dBFS
};

inline bool isIdentity(const Coef& c) {
  return c.b0 == 1.0f && c.b1 == c.a1 && c.b2 == c.a2;
}

// จุดสูงสุดของการตอบสนองรวม (เทียบ peakDb() ใน eq-mixer.html)
// ตรวจ 256 จุดแบบ log 20 Hz..20 kHz บวกความถี่กลางของตัวกรองทุกตัวที่ไม่ใช่ identity
// ใช้ float และข้ามตัวกรอง identity เพื่อให้เร็วพอบน ESP32
inline float stageDb(const Coef& k, float c1, float s1, float c2, float s2) {
  float nr = k.b0 + k.b1 * c1 + k.b2 * c2, ni = k.b1 * s1 + k.b2 * s2;
  float dr = 1 + k.a1 * c1 + k.a2 * c2, di = k.a1 * s1 + k.a2 * s2;
  float n = nr * nr + ni * ni, d = dr * dr + di * di;
  if (n < 1e-30f) n = 1e-30f;
  if (d < 1e-30f) d = 1e-30f;
  return 10.0f * log10f(n / d);
}
inline float peakDb(const Coef* st, const float* centers, float fs) {
  const int NG = 256;
  int idx[kStages], n = 0;
  for (int k = 0; k < kStages; k++) if (!isIdentity(st[k])) idx[n++] = k;
  if (n == 0) return 0;
  float best = -1e9f;
  auto evalAt = [&](float f) {
    float w = 2.0f * (float)M_PI * f / fs, c1 = cosf(w), s1 = sinf(w), c2 = cosf(2 * w), s2 = sinf(2 * w);
    float sh = 0, l = 0, r = 0;
    for (int j = 0; j < n; j++) {
      int k = idx[j];
      float v = stageDb(st[k], c1, s1, c2, s2);
      if (k < kShared) sh += v; else if (k < kShared + kGeqBands) l += v; else r += v;
    }
    float v = sh + (l > r ? l : r);
    if (v > best) best = v;
  };
  for (int i = 0; i < NG; i++) evalAt(20.0f * powf(1000.0f, i / (float)(NG - 1)));
  for (int j = 0; j < n; j++) {
    float f = centers[idx[j]];
    if (f > 0 && f < 0.5f * fs) evalAt(f);
  }
  return best;
}

// ความดังเฉลี่ยที่ EQ เพิ่ม/ลด (dB) เฉลี่ยแบบ log 40 Hz–12 kHz (น้ำหนักเท่ากันทุกอ็อกเทฟ) ใช้ชดเชยความดังตอน A/B
inline float avgEqDb(const Targets& T, float fs) {
  const int NG = 48;
  float acc = 0;
  for (int i = 0; i < NG; i++) {
    const float f = 40.0f * powf(300.0f, i / (float)(NG - 1));
    const float w = 2.0f * (float)M_PI * f / fs, c1 = cosf(w), s1 = sinf(w), c2 = cosf(2 * w), s2 = sinf(2 * w);
    float sh = 0, l = 0, r = 0;
    for (int k = 0; k < kStages; k++) {
      if (isIdentity(T.st[k])) continue;
      const float v = stageDb(T.st[k], c1, s1, c2, s2);
      if (k < kShared) sh += v; else if (k < kShared + kGeqBands) l += v; else r += v;
    }
    acc += powf(10.0f, (sh + 0.5f * (l + r)) * 0.1f);   // เฉลี่ยแบบพลังงาน (ตรงกับความดังที่หูได้ยินกว่าเฉลี่ย dB)
  }
  return 10.0f * log10f(acc / NG);
}

inline void buildTargets(const Mix& m, float fs, Targets& T) {
  float cen[kStages];
  for (int k = 0; k < kStages; k++) { T.st[k] = kIdentity; cen[k] = 0; T.sp[k] = {PK, 0, 1000, 0, 0.7f}; }
  auto P = [&](int k, int t, float f, float g, float q) {   // ตั้งทั้งสัมประสิทธิ์ (กราฟ) และพารามิเตอร์ (เสียง)
    T.st[k] = coef(t, f, g, q, fs); cen[k] = f;
    T.sp[k] = {(uint8_t)t, 1, f, typeHasGain(t) ? g : 0.0f, q};   // on = 1 แม้เกน 0 (เลื่อนเกนลง 0 อย่างต่อเนื่อง แล้วค่อยข้าม)
  };
  // ช่อง 0 (Low cut เดิม) ว่างไว้ ไม่มีผลกับเสียงแล้ว
  // ช่อง 12..15 (ครอสโอเวอร์แบบต่ออนุกรมรุ่นก่อน) ว่างไว้ · ครอสโอเวอร์ใช้แบบขนานด้านล่าง
  // ครอสโอเวอร์ LR4 (24 dB/oct): Butterworth Q 0.7071 สองตัวต่อกันในแต่ละทาง
  T.xc[0] = coef(LP, m.xlo, 0, 0.7071f, fs);
  T.xc[1] = coef(HP, m.mlo, 0, 0.7071f, fs);
  T.xc[2] = coef(LP, m.mhi, 0, 0.7071f, fs);
  T.xc[3] = coef(HP, m.xhi, 0, 0.7071f, fs);
  T.xf[0] = m.xlo; T.xf[1] = m.mlo; T.xf[2] = m.mhi; T.xf[3] = m.xhi;
  for (int i = 0; i < 3; i++) T.xg[i] = (m.xb >> i) & 1 ? 1.0f : 0.0f;
  T.xon = (m.xb & 7) != 7;
  if (m.subOn) {   // ตัดเบสลึก 35 Hz: Butterworth ลำดับ 4 (24 dB/oct) ใช้ช่อง 0 และ 12 ที่ว่างอยู่
    P(0, HP, 35.0f, 0, 0.5412f); P(12, HP, 35.0f, 0, 1.3066f);
  }
  P(1, LS, m.tbf, m.tb, 0.7f);
  P(2, PK, m.tmf, m.tm, 0.7f);
  P(3, HS, m.ttf, m.tt, 0.7f);
  if (m.peqOn)
    for (int i = 0; i < m.nPeq && i < kPeqMax; i++) {
      const PeqPoint& p = m.peq[i];
      P(4 + i, p.t, p.f, p.g, p.q);
    }
  if (m.geqOn)
    for (int i = 0; i < kGeqBands; i++) {
      P(kShared + i, PK, kGeqFreq[i], m.gl[i], 4.32f);
      P(kShared + kGeqBands + i, PK, kGeqFreq[i], m.gr[i], 4.32f);
    }
  T.peakDb = peakDb(T.st, cen, fs);
  T.headroomDb = (m.autoHr && T.peakDb > 0) ? -T.peakDb : 0;
  T.pre = 1.0f;   // Trim ถอดออกแล้ว (กันเกนซ่อนอยู่โดยไม่เห็นในหน้าเว็บ)
  T.post = m.mute ? 0.0f : dbToLin(T.headroomDb + m.fader);
  T.mono = m.mono ? 1.0f : 0.0f;
  T.balL = m.bal > 0 ? dbToLin(-m.bal) : 1.0f;   // ลดอย่างเดียว ไม่เคยเกิน 1
  T.balR = m.bal < 0 ? dbToLin(m.bal) : 1.0f;
  T.bassOn = m.bassOn; T.bassThr = m.bassThr; T.agcOn = m.agcOn; T.outTrim = dbToLin(m.outMax); T.bassAuto = m.bassAuto;
}

// ---- ตัวประมวลผลแบบบล็อก (รันในเธรดเสียง) ----
class Processor {
 public:
  void reset(float fs) {
    fs_ = fs;
    alpha_ = 1.0f - expf(-(float)kBlock / (fs * kSmoothSec));
    glideN_ = (int)(kGlideSec * fs / kBlock + 0.5f); if (glideN_ < 2) glideN_ = 2; fsS_ = fs;
    for (int k = 0; k < kStages; k++) st_[k] = StageS();
    preC_ = preT_ = 1; postC_ = postT_ = 0; outC_ = outT_ = 0;
    monoC_ = monoT_ = 0; blC_ = blT_ = brC_ = brT_ = 1;
    // คุมเบส: ตัววัดเบส (LP 150 Hz) + low-shelf 150 Hz ที่ปรับเกนตามความดังเบส
    bgLp_ = coef(LP, 150.0f, 0, 0.7071f, fs); bgLpS_[0] = bgLpS_[1] = 0;
    bgSvf_ = kSvfId; bgSvfOn_ = false; memset(bgS_, 0, sizeof(bgS_)); bgGr_ = 0; bgGrMin_ = 0; memset(bgPk_, 0, sizeof(bgPk_)); bgPkI_ = 0;
    bgAtk_ = 1.0f - expf(-(float)kBlock / (fs * 0.010f));   // กดลงเร็ว ~10 ms
    bgRel_ = 1.0f - expf(-(float)kBlock / (fs * 0.300f));   // ปล่อยกลับช้า ~300 ms
    bgFs_ = fs;
    // เบสอัตโนมัติ: เริ่มที่สัดส่วนเป้าหมาย (ไม่ดัน) · วัดเฉลี่ย ~2 วิ · ดันขึ้นช้า ~2 วิ / ลดลงเร็ว ~0.3 วิ
    baPt_ = 0.04f; baPb_ = baPt_ * powf(10.0f, kBaTarget * 0.1f); baGain_ = 0; baLpS_[0] = baLpS_[1] = 0;
    baSvf_ = kSvfId; baSvfOn_ = false; memset(baS_, 0, sizeof(baS_));
    baPa_ = 1.0f - expf(-(float)kBlock / (fs * 2.0f));
    baUp_ = 1.0f - expf(-(float)kBlock / (fs * 2.0f)); baDn_ = 1.0f - expf(-(float)kBlock / (fs * 0.3f));
    // AGC: วัดพลังงานเฉลี่ย (ขึ้นเร็ว 0.5 วิ / ลงช้า 4 วิ) · เกน: ลดเร็ว 0.3 วิ / เพิ่มช้า 3 วิ
    agcC_ = 1; agcPow_ = 0.0398f;   // เริ่มที่ระดับเป้าหมาย -14 dBFS (เกน 0 dB)
    agcPu_ = 1.0f - expf(-(float)kBlock / (fs * 0.5f)); agcPd_ = 1.0f - expf(-(float)kBlock / (fs * 4.0f));
    agcGu_ = 1.0f - expf(-(float)kBlock / (fs * 3.0f)); agcGd_ = 1.0f - expf(-(float)kBlock / (fs * 0.3f));
    lgain_ = 1; lgrMin_ = 1;
    for (int k = 0; k < kLook; k++) { lenv_[k] = 1.0f; ldl_[k] = ldr_[k] = 0; }
    dqh_ = 0; dqn_ = 0; lt_ = 0; li_ = 0;
    fadeT_ = 1; fadeInc_ = (float)kBlock / (fs * 2.5f);   // เฟดเข้า 2.5 วินาที (เริ่มเมื่อเรียก startFadeIn)
    lrel_ = 1.0f - expf(-1.0f / (fs * 0.080f));
    lrelK_ = expf(-1.0f / (fs * 0.080f)); ld_ = 0;      // ปล่อย ~80 ms
  }
  // เปลี่ยนเป้าหมาย (เรียกที่ต้นบล็อกเท่านั้น)
  void setTargets(const Targets& T) {
    for (int k = 0; k < kStages; k++) stageTarget(st_[k], T.sp[k]);
    preT_ = T.pre; postT_ = T.post;
    monoT_ = T.mono; blT_ = T.balL; brT_ = T.balR;
    bgOn_ = T.bassOn; bgThr_ = T.bassThr; agcOn_ = T.agcOn; trimT_ = T.outTrim; baOn_ = T.bassAuto;
    // ครอสโอเวอร์: เริ่มทำงานจากสถานะ "เปิดครบ" แล้วค่อย ๆ ไล่เกนไปหาเป้า (ไม่มีเสียงป๊อก)
    // ครอสโอเวอร์ (SVF): ความถี่ตัดเลื่อนต่อเนื่อง · เริ่มใช้ = ให้ตัวกรองทำงานเงียบ ๆ ก่อนแล้วค่อยเฟดเข้า · เลิกใช้ = เฟดกลับเป็นเสียงตรง
    for (int i = 0; i < 4; i++) xfT_[i] = log2f(T.xf[i]);
    for (int i = 0; i < 3; i++) xgT_[i] = T.xg[i];
    xon_ = T.xon;
    if (xon_ && !xact_) {
      xact_ = true; memset(xs_, 0, sizeof(xs_)); xmixC_ = 0; xwarm_ = 8;   // ~23 ms ให้ตัวกรองเข้าที่ก่อนเฟดเข้า
      for (int i = 0; i < 3; i++) xgC_[i] = 1.0f;
      for (int i = 0; i < 4; i++) { xfC_[i] = xfT_[i]; xsv_[i] = xsvCoef(i); }
    }
    if (!xon_) for (int i = 0; i < 3; i++) xgT_[i] = 1.0f;
  }
  // เกนขาออกเพิ่มเติม: ระดับเสียงมือถือ * เพดานเสียง (ค่อย ๆ เปลี่ยนเหมือนกัน)
  void setOutGain(float g) { outT_ = g; }
  // เสียงค่อย ๆ ดังขึ้นจากเงียบ (เรียกเมื่อเพลงเริ่มหลังเงียบนาน: เปิดเครื่อง/ต่อมือถือใหม่) กันลำโพงกระชาก
  void startFadeIn() { fadeT_ = 0; }
  // เพดานขาออก (สัดส่วนของ full scale) ใช้ตอน saturate เป็น int16
  void setLimit(float lin) { limit_ = clampf(lin, 0, 1); }

  int activeStages() const { return active_; }

  // L, R: บัฟเฟอร์ float ยาว kBlock ค่าในช่วง ±1
  void processBlock(float* L, float* R) {
    const float a = alpha_;
    // 1) การเลื่อนสัมประสิทธิ์เข้าหาเป้า ย้ายไปทำในขั้นที่ 3 (ไล่ค่าทีละตัวอย่าง ไม่มี zipper)
    // 1.5) Mono: ผสมซ้าย/ขวาเข้าหากันแบบค่อย ๆ เปลี่ยน (m=1: ทั้งสองข้าง = (L+R)/2) ปิดอยู่ = ไม่แตะเลย
    {
      const float mN = step(monoC_, monoT_);
      if (monoC_ == 1.0f && mN == 1.0f) {                 // โมโนเต็มที่: สองข้างเท่ากันพอดีทุกบิต
        for (int i = 0; i < kBlock; i++) { const float c = 0.5f * (L[i] + R[i]); L[i] = c; R[i] = c; }
      } else if (monoC_ != 0.0f || mN != 0.0f) {
        for (int i = 0; i < kBlock; i++) {
          const float h = 0.5f * (monoC_ + (mN - monoC_) * ((i + 1) * (1.0f / kBlock)));
          const float l = L[i], r = R[i];
          L[i] = l + h * (r - l); R[i] = r + h * (l - r);
        }
      }
      monoC_ = mN;
    }
    // 1.55) เบสอัตโนมัติ: วัดสัดส่วนพลังงานเบส (<150 Hz) เทียบทั้งเพลง จากเสียงที่เข้ามา (ก่อน EQ: ค่า EQ ไม่รบกวนการวัด)
    //       เบสน้อยกว่าเป้า (-6 dB) → ดัน low-shelf 100 Hz (SVF) สูงสุด +9 dB · เงียบไม่วัด · ปิดอยู่และเกน 0 → ไม่แตะเลย
    if (baOn_ || baGain_ > 0.0f) {
      float tgt = 0.0f;
      if (baOn_ && !agcHold_) {
        float pb = 0, pt = 0, s1 = baLpS_[0], s2 = baLpS_[1];
        const Coef& c = bgLp_;
        for (int i = 0; i < kBlock; i++) {
          const float x = 0.5f * (L[i] + R[i]), y = c.b0 * x + s1;
          s1 = c.b1 * x - c.a1 * y + s2; s2 = c.b2 * x - c.a2 * y;
          pb += y * y; pt += x * x;
        }
        if (fabsf(s1) < 1e-20f) s1 = 0; if (fabsf(s2) < 1e-20f) s2 = 0;
        baLpS_[0] = s1; baLpS_[1] = s2;
        pb *= 1.0f / kBlock; pt *= 1.0f / kBlock;
        if (pt > 1e-5f) { baPb_ += (pb - baPb_) * baPa_; baPt_ += (pt - baPt_) * baPa_; }
        const float ratio = 10.0f * log10f((baPb_ + 1e-12f) / (baPt_ + 1e-12f));
        tgt = clampf(kBaTarget - ratio, 0.0f, kBaMax);
      }
      baGain_ += (tgt - baGain_) * (tgt < baGain_ ? baDn_ : baUp_);
      if (tgt == 0.0f && baGain_ < 0.001f) baGain_ = 0.0f;
      const Svf c0 = baSvf_;
      baSvf_ = baGain_ > 0.0f ? svfCoef(LS, 100.0f, baGain_, 0.7071f, 1.0f, bgFs_) : kSvfId;
      const bool was = baSvfOn_; baSvfOn_ = baGain_ > 0.0f;
      if (was || baSvfOn_) { svfRun(c0, baSvf_, true, L, baS_[0]); svfRun(c0, baSvf_, true, R, baS_[1]); }
      if (!baSvfOn_) memset(baS_, 0, sizeof(baS_));
    }
    // 1.6) AGC ปรับความดังเท่ากันทุกเพลง: วัดพลังงานเฉลี่ยของเพลง แล้วปรับเกนเข้าหา -14 dBFS RMS
    //      เพิ่มได้ไม่เกิน +6 dB · ลดได้ไม่เกิน -12 dB · เงียบ (< -50 dBFS) ไม่วัด = ไม่ดันเสียงรบกวนขึ้น
    //      ระหว่างเสียงทดสอบ (agcHold_) กลับเป็น 0 dB · ปิดอยู่และเกน = 1 → ไม่แตะเลย (ผ่านตรงทุกบิต)
    if (agcOn_ || agcC_ != 1.0f) {
      float tg = 1.0f;
      if (agcOn_ && !agcHold_) {
        float ms = 0;
        for (int i = 0; i < kBlock; i++) ms += L[i] * L[i] + R[i] * R[i];
        ms *= 0.5f / kBlock;
        if (ms > 1e-5f) agcPow_ += (ms - agcPow_) * (ms > agcPow_ ? agcPu_ : agcPd_);
        float gdb = -14.0f - 10.0f * log10f(agcPow_ > 1e-9f ? agcPow_ : 1e-9f);
        gdb = gdb > 6.0f ? 6.0f : (gdb < -12.0f ? -12.0f : gdb);
        tg = dbToLin(gdb);
      }
      float nc = agcC_ + (tg - agcC_) * (tg < agcC_ ? agcGd_ : agcGu_);
      if (tg == 1.0f && fabsf(nc - 1.0f) < 1e-4f) nc = 1.0f;
      ramp(L, R, agcC_, nc); agcC_ = nc;
    }    // 2) Trim (ไล่เกนเชิงเส้นภายในบล็อก)
    float preN = step(preC_, preT_);
    ramp(L, R, preC_, preN); preC_ = preN;
    // 3) ตัวกรอง ข้ามตัวที่เป็น identity และนิ่งแล้ว (ผลเท่าเดิมทุกบิต)
    // ตัวกรอง EQ ทุกช่องเป็น SVF: กำลังเปลี่ยนค่า = เลื่อนความถี่/เกน/Q จริงด้วยความเร็วคงที่ (ถึงเป้าใน kGlideSec)
    // แล้วคำนวณตัวกรองใหม่ทุกบล็อก + ไล่ค่าทีละตัวอย่างในบล็อก → เสียงไหลตามนิ้ว ไม่มีรอยกระโดด/เสียงแครก
    (void)a;
    int act = 0;
    for (int k = 0; k < kStages; k++) {
      StageS& S = st_[k];
      if (!S.active) continue;
      act++;
      const Svf c0 = S.c;
      const bool moving = stageAdvance(S);
      if (k < kShared) { svfRun(c0, S.c, moving, L, S.s[0]); svfRun(c0, S.c, moving, R, S.s[1]); }
      else if (k < kShared + kGeqBands) svfRun(c0, S.c, moving, L, S.s[0]);
      else svfRun(c0, S.c, moving, R, S.s[0]);
      if (!moving && stageIsThru(S)) { S.active = false; memset(S.s, 0, sizeof(S.s)); }   // กลับมาผ่านตรงแล้ว: ข้ามได้ (ทุกบิตเหมือนเดิม)
    }
    active_ = act;
    // 3.5) ครอสโอเวอร์ทดสอบลำโพง (แยก 3 ทางขนาน แล้วรวมเฉพาะช่องที่เปิด)
    //      ตัวกรองเป็น SVF (LR4 = Butterworth 2 ตัวต่อกัน) เลื่อนความถี่ตัดต่อเนื่อง · ผลรวมผสมกับเสียงตรงด้วย xmix:
    //      เริ่มใช้ → ตัวกรองทำงานเงียบ ๆ 8 บล็อกแล้วค่อยเฟดเข้า · เลิกใช้ → เกนทุกช่องกลับ 1 แล้วเฟดกลับเป็นเสียงตรง (ไม่ตัดฉับ = ไม่มีคลิก)
    if (xact_) {
      float gN[3]; bool allOne = true;
      for (int i = 0; i < 3; i++) { gN[i] = step(xgC_[i], xgT_[i]); if (gN[i] != 1.0f) allOne = false; }
      float mixT = 1.0f;
      if (xwarm_ > 0) { xwarm_--; mixT = 0.0f; }
      else if (!xon_ && allOne) mixT = 0.0f;
      const float mixN = step(xmixC_, mixT);
      Svf c0[4]; bool mv[4];
      for (int i = 0; i < 4; i++) {
        c0[i] = xsv_[i]; mv[i] = false;
        if (xfC_[i] != xfT_[i]) {
          xfC_[i] += (xfT_[i] - xfC_[i]) * alpha_;
          if (fabsf(xfT_[i] - xfC_[i]) < 1e-4f) xfC_[i] = xfT_[i];
          xsv_[i] = xsvCoef(i); mv[i] = true;
        }
      }
      for (int ch = 0; ch < 2; ch++) {
        float* x = ch ? R : L;
        memcpy(xa_, x, sizeof(xa_)); memcpy(xb_, x, sizeof(xb_)); memcpy(xh_, x, sizeof(xh_));
        svfRun(c0[0], xsv_[0], mv[0], xa_, xs_[ch][0]); svfRun(c0[0], xsv_[0], mv[0], xa_, xs_[ch][1]);
        svfRun(c0[1], xsv_[1], mv[1], xb_, xs_[ch][2]); svfRun(c0[1], xsv_[1], mv[1], xb_, xs_[ch][3]);
        svfRun(c0[2], xsv_[2], mv[2], xb_, xs_[ch][4]); svfRun(c0[2], xsv_[2], mv[2], xb_, xs_[ch][5]);
        svfRun(c0[3], xsv_[3], mv[3], xh_, xs_[ch][6]); svfRun(c0[3], xsv_[3], mv[3], xh_, xs_[ch][7]);
        for (int i = 0; i < kBlock; i++) {
          const float t = (i + 1) * (1.0f / kBlock);
          const float g0 = xgC_[0] + (gN[0] - xgC_[0]) * t, g1 = xgC_[1] + (gN[1] - xgC_[1]) * t, g2 = xgC_[2] + (gN[2] - xgC_[2]) * t;
          const float xm = xmixC_ + (mixN - xmixC_) * t;
          const float y = g0 * xa_[i] + g1 * xb_[i] + g2 * xh_[i];
          x[i] = x[i] + xm * (y - x[i]);
        }
      }
      for (int i = 0; i < 3; i++) xgC_[i] = gN[i];
      xmixC_ = mixN;
      if (!xon_ && allOne && xmixC_ == 0.0f && mixT == 0.0f && xwarm_ == 0) xact_ = false;   // เฟดกลับเป็นเสียงตรงครบแล้ว
    }
    // 4) headroom*fader*mute และระดับเสียงมือถือ*เพดาน
    float postN = step(postC_, postT_), outN = step(outC_, outT_);
    const float fN = fadeT_ + fadeInc_ < 1.0f ? fadeT_ + fadeInc_ : 1.0f;   // เส้นโค้งกำลังสอง: ต้นเบามาก แล้วค่อยเร็วขึ้น
    const float blN = step(blC_, blT_), brN = step(brC_, brT_);   // บาลานซ์ (ค่อย ๆ เปลี่ยนเหมือนเกนอื่น)
    const float a0 = postC_ * outC_ * fadeT_ * fadeT_, a1 = postN * outN * fN * fN;
    if (blC_ == 1.0f && blN == 1.0f && brC_ == 1.0f && brN == 1.0f) ramp(L, R, a0, a1);   // ตรงกลาง: เหมือนเดิมทุกบิต
    else ramp2(L, R, a0 * blC_, a1 * blN, a0 * brC_, a1 * brN);
    postC_ = postN; outC_ = outN; fadeT_ = fN; blC_ = blN; brC_ = brN;
    // 4.5) คุมเบสอัตโนมัติ (dynamic low-shelf): วัดพีกของเบส (<150 Hz) ในบล็อกนี้ ถ้าเกิน bgThr_ → ลดเกน shelf 150 Hz
    //      อัตราส่วน 8:1 ลดได้สูงสุด 15 dB · ไม่ได้กด = ตัวกรอง identity ไม่แตะเสียงเลย (ผ่านตรงทุกบิต)
    if (bgOn_ || bgGr_ < -0.001f) {
      float pk = 0, s1 = bgLpS_[0], s2 = bgLpS_[1];
      const Coef& c = bgLp_;
      for (int i = 0; i < kBlock; i++) {
        const float x = 0.5f * (L[i] + R[i]), y = c.b0 * x + s1;
        s1 = c.b1 * x - c.a1 * y + s2; s2 = c.b2 * x - c.a2 * y;
        const float a = fabsf(y); if (a > pk) pk = a;
      }
      if (fabsf(s1) < 1e-20f) s1 = 0; if (fabsf(s2) < 1e-20f) s2 = 0;
      bgLpS_[0] = s1; bgLpS_[1] = s2;
      // จำพีกสูงสุด 16 บล็อก (~46 ms) ยาวกว่า 1 รอบคลื่นเบสต่ำสุด: ไม่ให้เกนกด/ปล่อยตามคลื่นแต่ละลูก (เสียงแครกที่เบส)
      bgPk_[bgPkI_] = pk; bgPkI_ = (bgPkI_ + 1) & 15;
      for (int k = 0; k < 16; k++) if (bgPk_[k] > pk) pk = bgPk_[k];
      const float lvl = 20.0f * log10f(pk > 1e-6f ? pk : 1e-6f);
      float tgt = bgOn_ && lvl > bgThr_ ? -(lvl - bgThr_) * (1.0f - 1.0f / 8.0f) : 0.0f;
      if (tgt < -15.0f) tgt = -15.0f;
      bgGr_ += (tgt - bgGr_) * (tgt < bgGr_ ? bgAtk_ : bgRel_);
      if (bgGr_ > -0.001f && tgt == 0.0f) bgGr_ = 0;
      // shelf แบบ SVF (เปลี่ยนเกนทุกบล็อกได้เนียน ไม่เกิดเสียงแครกแบบ TDF2)
      const Svf c0 = bgSvf_;
      bgSvf_ = bgGr_ < 0 ? svfCoef(LS, 150.0f, bgGr_, 0.7071f, 1.0f, bgFs_) : kSvfId;
      const bool was = bgSvfOn_; bgSvfOn_ = bgGr_ < 0;
      if (was || bgSvfOn_) { svfRun(c0, bgSvf_, true, L, bgS_[0]); svfRun(c0, bgSvf_, true, R, bgS_[1]); }
      if (!bgSvfOn_) memset(bgS_, 0, sizeof(bgS_));
      if (bgGr_ < bgGrMin_) bgGrMin_ = bgGr_;
    }
    // 5) ลิมิตเตอร์ปลายทางแบบมองล่วงหน้า (look-ahead ~1.4 ms):
    //    หน่วงเสียง kLook-1 ตัวอย่าง แล้วไล่เกนลงเป็นเส้นตรงให้ถึงระดับที่ต้องการพอดีตอนพีกออกมา
    //    (ไม่กระชากทันทีแบบเดิม ซึ่งตัดรูปคลื่นจนได้ยินเป็นเสียงแคร็ก) แล้วค่อย ๆ ปล่อย (~80 ms)
    //    need[n] = เกนที่ตัวอย่าง n ต้องการ · wMin = ค่าน้อยสุดในหน้าต่าง kHold ตัวอย่างล่าสุด (มองล่วงหน้า + ค้าง)
    //    เกน = ค่าเฉลี่ยของ wMin ในหน้าต่าง kLook ล่าสุด → ไม่เกิน need ของตัวอย่างที่กำลังออก (หน่วง kLook-1) เสมอ
    const float thr = limit_ * 0.97f;
    // เก็บสถานะเป็น d = 1 - เกน (ปล่อยแบบ d *= relK) ไม่ใช่ g += (1-g)*rel ซึ่งค้างที่ 0.9999 เพราะปัดเศษ float
    float d = ld_, gmin = 1.0f, sum = 0;
    for (int k = 0; k < kLook; k++) sum += lenv_[k];   // คำนวณผลรวมใหม่ทุกบล็อก กันเลขทศนิยมเพี้ยนสะสม
    const float invN = 1.0f / kLook;
    for (int i = 0; i < kBlock; i++) {
      const float pk = fmaxf(fabsf(L[i]), fabsf(R[i]));
      const float nd = pk > thr ? thr / pk : 1.0f;
      // ค่าน้อยสุดในหน้าต่าง kHold ตัวอย่าง ด้วยคิวเรียงค่า (monotonic deque) เวลาคงที่ต่อตัวอย่าง
      // (ไม่ไล่หาใหม่ทั้งหน้าต่าง ซึ่งกรณีแย่สุดกิน CPU จนเสียงสะดุดได้)
      while (dqn_ > 0) {                                   // ทิ้งท้ายคิวที่ >= ค่าใหม่ (ไม่มีวันเป็นค่าน้อยสุดอีก)
        int b = dqh_ + dqn_ - 1; if (b >= kHold) b -= kHold;
        if (dqv_[b] >= nd) dqn_--; else break;
      }
      { int b = dqh_ + dqn_; if (b >= kHold) b -= kHold; dqv_[b] = nd; dqt_[b] = lt_; dqn_++; }
      while ((uint16_t)(lt_ - dqt_[dqh_]) >= (uint16_t)kHold) { dqh_ = dqh_ + 1 < kHold ? dqh_ + 1 : 0; dqn_--; }   // หมดอายุ
      const float wmin = dqv_[dqh_];
      lt_++;
      sum += wmin - lenv_[li_]; lenv_[li_] = wmin;
      const float da = 1.0f - sum * invN, dr = d * lrelK_;   // ลดตามที่ต้องการ (attack) / ปล่อยช้า ๆ (release)
      d = da > dr ? da : dr;
      float g = 1.0f - d;
      const int ri = li_ + 1 < kLook ? li_ + 1 : 0;      // ตัวอย่างที่เข้ามาเมื่อ kLook-1 ตัวอย่างก่อน
      const float yl = ldl_[ri], yr = ldr_[ri];
      ldl_[li_] = L[i]; ldr_[li_] = R[i];
      // ด่านสุดท้าย: ตัวอย่างที่กำลังออกห้ามเกินเพดานแม้แต่เศษปัด (ปกติไม่ทำงาน ต่างแค่ระดับ 1e-6)
      const float po = fmaxf(fabsf(yl), fabsf(yr));
      if (po * g > thr) g = thr / po;
      L[i] = yl * g; R[i] = yr * g;
      li_ = ri;
      if (g < gmin) gmin = g;
    }
    if (d < 1e-5f) d = 0;                                 // กลับมาผ่านตรงพอดี (ต่างไม่ถึง 0.0001 dB)
    ld_ = d; lgain_ = 1.0f - d;
    if (gmin < lgrMin_) lgrMin_ = gmin;
    // 6) ระดับส่งออกสูงสุด: ลดทั้งก้อนหลังลิมิตเตอร์ (ลิมิตเตอร์คุมพีกที่ 0 dBFS แล้ว → หลังลดพีกไม่เกิน outMax) · ค่อย ๆ เปลี่ยน ~20 ms ไม่มีคลิก
    if (trimC_ != 1.0f || trimT_ != 1.0f) {
      float nc = trimC_ + (trimT_ - trimC_) * 0.15f; if (fabsf(nc - trimT_) < 1e-5f) nc = trimT_;
      const float a = trimC_, st = (nc - trimC_) * (1.0f / kBlock);
      for (int i = 0; i < kBlock; i++) { const float g = a + st * (i + 1); L[i] *= g; R[i] *= g; }
      trimC_ = nc;
    }
  }
  // ลิมิตเตอร์ลดเสียงมากสุดกี่ dB ตั้งแต่อ่านครั้งก่อน (0 = ไม่ได้ทำงาน) แล้วรีเซ็ต
  float limiterGain() const { return lgain_; }   // สำหรับ !selftest
  // คุมเบสลดเบสมากสุดกี่ dB ตั้งแต่อ่านครั้งก่อน (0 = ไม่ได้กด) แล้วรีเซ็ต
  void setAgcHold(bool h) { agcHold_ = h; }             // ระหว่างเสียงทดสอบ: AGC กลับเป็น 0 dB
  float agcDb() const { return 20.0f * log10f(agcC_ > 1e-6f ? agcC_ : 1e-6f); }
  float bassAutoDb() const { return baGain_; }   // เบสอัตโนมัติดันอยู่กี่ dB
  float takeBassDb() { float v = bgGrMin_; bgGrMin_ = bgGr_; return v; }
  float takeLimiterDb() { float v = 20.0f * log10f(lgrMin_ > 1e-6f ? lgrMin_ : 1e-6f); lgrMin_ = 1.0f; return v; }

  // แปลงกลับ int16 แบบ saturate ไม่ให้เกินเพดาน
  void toInt16(const float* L, const float* R, int16_t* out) const {
    const float lim = limit_ * 32767.0f;
    for (int i = 0; i < kBlock; i++) {
      float l = L[i] * 32768.0f, r = R[i] * 32768.0f;
      if (!(l == l)) l = 0;  // NaN
      if (!(r == r)) r = 0;
      l = l > lim ? lim : (l < -lim ? -lim : l);
      r = r > lim ? lim : (r < -lim ? -lim : r);
      out[2 * i] = (int16_t)lrintf(l); out[2 * i + 1] = (int16_t)lrintf(r);
    }
  }
  static void fromInt16(const int16_t* in, float* L, float* R) {
    for (int i = 0; i < kBlock; i++) { L[i] = in[2 * i] * (1.0f / 32768.0f); R[i] = in[2 * i + 1] * (1.0f / 32768.0f); }
  }

 private:
  float step(float cur, float tgt) const {
    float n = cur + alpha_ * (tgt - cur);
    return fabsf(tgt - n) < 1e-6f ? tgt : n;
  }
  static void ramp2(float* L, float* R, float l0, float l1, float r0, float r1) {   // เกนแยกซ้าย/ขวา
    const float dl = (l1 - l0) * (1.0f / kBlock), dr = (r1 - r0) * (1.0f / kBlock);
    for (int i = 0; i < kBlock; i++) { L[i] *= l0 + dl * (i + 1); R[i] *= r0 + dr * (i + 1); }
  }
  static void ramp(float* L, float* R, float g0, float g1) {
    if (g0 == g1) {
      if (g0 == 1.0f) return;
      for (int i = 0; i < kBlock; i++) { L[i] *= g0; R[i] *= g0; }
      return;
    }
    float d = (g1 - g0) / kBlock, g = g0;
    for (int i = 0; i < kBlock; i++) { g += d; L[i] *= g; R[i] *= g; }
  }
  // Transposed Direct Form II
  static void biquad(const Coef& c, float* x, float* s) {
    float s1 = s[0], s2 = s[1];
    const float b0 = c.b0, b1 = c.b1, b2 = c.b2, a1 = c.a1, a2 = c.a2;
    for (int i = 0; i < kBlock; i++) {
      float in = x[i];
      float y = b0 * in + s1;
      s1 = b1 * in - a1 * y + s2;
      s2 = b2 * in - a2 * y;
      x[i] = y;
    }
    // กัน denormal
    if (fabsf(s1) < 1e-20f) s1 = 0;
    if (fabsf(s2) < 1e-20f) s2 = 0;
    s[0] = s1; s[1] = s2;
  }
  // ตัวกรองที่ค่ากำลังเปลี่ยน: ไล่สัมประสิทธิ์จาก c0 ไป c1 ทีละตัวอย่าง (ไม่กระโดดทุกบล็อก = ไม่มีเสียงซ่า/zipper
  // ซึ่งได้ยินชัดกับตัวกรองย่านสูง เช่น shelf 6 kHz) ตรงกับ biquadRamp ใน eq-mixer.html
  static void biquadRamp(const Coef& c0, const Coef& c1, float* x, float* s) {
    float s1 = s[0], s2 = s[1];
    float b0 = c0.b0, b1 = c0.b1, b2 = c0.b2, a1 = c0.a1, a2 = c0.a2;
    const float k = 1.0f / kBlock;
    const float d0 = (c1.b0 - b0) * k, d1 = (c1.b1 - b1) * k, d2 = (c1.b2 - b2) * k, d3 = (c1.a1 - a1) * k, d4 = (c1.a2 - a2) * k;
    for (int i = 0; i < kBlock; i++) {
      b0 += d0; b1 += d1; b2 += d2; a1 += d3; a2 += d4;
      const float in = x[i], y = b0 * in + s1;
      s1 = b1 * in - a1 * y + s2;
      s2 = b2 * in - a2 * y;
      x[i] = y;
    }
    if (fabsf(s1) < 1e-20f) s1 = 0;
    if (fabsf(s2) < 1e-20f) s2 = 0;
    s[0] = s1; s[1] = s2;
  }

  float fs_ = 44100, alpha_ = 0.1f;
  // สถานะตัวกรอง EQ แต่ละช่อง (SVF)
  struct StageS {
    uint8_t t = PK, nt = PK;  // ชนิดปัจจุบัน / ชนิดที่จะเปลี่ยนไป
    bool active = false;      // false = ผ่านตรงและนิ่งแล้ว (ข้าม)
    bool swap = false;        // กำลังเฟดตัวเก่าออกก่อนเปลี่ยนชนิด
    int16_t left = 0;         // บล็อกที่เหลือในการเลื่อน
    float p[4] = {9.97f, 0, 0, 1};   // ปัจจุบัน: log2 ความถี่, เกน dB, log2 Q, w (สัดส่วนผสม)
    float pt[4] = {9.97f, 0, 0, 1};  // เป้าหมาย
    Svf c = kSvfId;
    float s[2][2] = {{0, 0}, {0, 0}};
  };
  StageS st_[kStages];
  int glideN_ = 41;
  float fsS_ = 44100;
  Svf calc(const StageS& S) const { return svfCoef(S.t, exp2f(S.p[0]), S.p[1], exp2f(S.p[2]), S.p[3], fsS_); }
  static bool stageIsThru(const StageS& S) { return !S.swap && (S.p[3] == 0.0f || (typeHasGain(S.t) && S.p[1] == 0.0f)); }
  // เป้าหมายใหม่ของช่อง (เรียกจาก setTargets) · ค่าเดิมไม่เปลี่ยน = ไม่เริ่มเลื่อนใหม่
  void stageTarget(StageS& S, const StageP& P) {
    if (!P.on) {                                   // ไม่ใช้ช่องนี้แล้ว: เฟดเป็นเสียงตรง
      if (!S.active) return;
      S.swap = false;
      const float z[4] = {S.p[0], S.p[1], S.p[2], 0.0f};
      if (memcmp(z, S.pt, sizeof z) != 0) { memcpy(S.pt, z, sizeof z); S.left = glideN_; }
      return;
    }
    const float d[4] = {log2f(P.f), P.g, log2f(P.q), 1.0f};
    if (!S.active) {
      if (typeHasGain(P.t) && P.g == 0.0f) return;   // ผ่านตรงอยู่แล้ว
      S.t = S.nt = P.t; S.swap = false;
      S.p[0] = d[0]; S.p[2] = d[2];
      if (typeHasGain(P.t)) { S.p[1] = 0; S.p[3] = 1; } else { S.p[1] = 0; S.p[3] = 0; }   // เริ่มจากผ่านตรง แล้วเลื่อนเข้าหาเป้า
      memcpy(S.pt, d, sizeof d); S.left = (int16_t)glideN_;
      S.c = calc(S); memset(S.s, 0, sizeof S.s); S.active = true;
      return;
    }
    if (!S.swap && P.t == S.t) {
      if (memcmp(d, S.pt, sizeof d) != 0) { memcpy(S.pt, d, sizeof d); S.left = (int16_t)glideN_; }
      return;
    }
    if (S.swap && P.t == S.nt) { memcpy(S.pt, d, sizeof d); return; }       // กำลังเปลี่ยนไปชนิดนี้อยู่แล้ว: แค่อัปเดตปลายทาง
    if (S.swap && P.t == S.t) { S.swap = false; memcpy(S.pt, d, sizeof d); S.left = (int16_t)glideN_; return; }   // เปลี่ยนใจกลับชนิดเดิม
    S.nt = P.t; S.swap = true; memcpy(S.pt, d, sizeof d);                    // เปลี่ยนชนิด: เฟดตัวเก่าออกครึ่งเวลา แล้วเฟดตัวใหม่เข้า
    S.left = (int16_t)(glideN_ / 2 > 0 ? glideN_ / 2 : 1);
  }
  // เลื่อนค่าหนึ่งบล็อก · คืน true ถ้าสัมประสิทธิ์เปลี่ยนในบล็อกนี้
  bool stageAdvance(StageS& S) {
    if (S.swap && S.left <= 0) {                   // ตัวเก่าเงียบแล้ว (w = 0): เปลี่ยนชนิด แล้วเฟดตัวใหม่เข้า
      S.t = S.nt; S.swap = false;
      S.p[0] = S.pt[0]; S.p[1] = S.pt[1]; S.p[2] = S.pt[2]; S.p[3] = 0;
      memset(S.s, 0, sizeof S.s);
      S.left = (int16_t)(glideN_ / 2 > 0 ? glideN_ / 2 : 1);
    }
    if (S.left <= 0) return false;
    if (S.swap) S.p[3] += (0.0f - S.p[3]) / S.left;
    else for (int j = 0; j < 4; j++) S.p[j] += (S.pt[j] - S.p[j]) / S.left;
    S.left--;
    if (S.left == 0) { if (S.swap) S.p[3] = 0; else memcpy(S.p, S.pt, sizeof S.p); }
    S.c = calc(S);
    return true;
  }
  // SVF หนึ่งบล็อก (moving = ไล่สัมประสิทธิ์จาก c0 ไป c1 ทีละตัวอย่าง)
  static void svfRun(const Svf& c0, const Svf& c1, bool moving, float* x, float* s) {
    float ic1 = s[0], ic2 = s[1];
    if (!moving) {
      const float a1 = c1.a1, a2 = c1.a2, a3 = c1.a3, m0 = c1.m0, m1 = c1.m1, m2 = c1.m2;
      for (int i = 0; i < kBlock; i++) {
        const float v0 = x[i], v3 = v0 - ic2, v1 = a1 * ic1 + a2 * v3, v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2.0f * v1 - ic1; ic2 = 2.0f * v2 - ic2;
        x[i] = m0 * v0 + m1 * v1 + m2 * v2;
      }
    } else {
      const float k = 1.0f / kBlock;
      float a1 = c0.a1, a2 = c0.a2, a3 = c0.a3, m0 = c0.m0, m1 = c0.m1, m2 = c0.m2;
      const float d1 = (c1.a1 - a1) * k, d2 = (c1.a2 - a2) * k, d3 = (c1.a3 - a3) * k, e0 = (c1.m0 - m0) * k, e1 = (c1.m1 - m1) * k, e2 = (c1.m2 - m2) * k;
      for (int i = 0; i < kBlock; i++) {
        a1 += d1; a2 += d2; a3 += d3; m0 += e0; m1 += e1; m2 += e2;
        const float v0 = x[i], v3 = v0 - ic2, v1 = a1 * ic1 + a2 * v3, v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2.0f * v1 - ic1; ic2 = 2.0f * v2 - ic2;
        x[i] = m0 * v0 + m1 * v1 + m2 * v2;
      }
    }
    if (fabsf(ic1) < 1e-20f) ic1 = 0;   // กัน denormal
    if (fabsf(ic2) < 1e-20f) ic2 = 0;
    s[0] = ic1; s[1] = ic2;
  }  float preC_ = 1, preT_ = 1, postC_ = 0, postT_ = 0, outC_ = 0, outT_ = 0, limit_ = 1, trimC_ = 1, trimT_ = 1;
  float fadeT_ = 1, fadeInc_ = 0;
  float monoC_ = 0, monoT_ = 0, blC_ = 1, blT_ = 1, brC_ = 1, brT_ = 1;   // Mono / บาลานซ์
  bool bgOn_ = true; float bgThr_ = -10, bgGr_ = 0, bgGrMin_ = 0, bgAtk_ = 0.2f, bgRel_ = 0.01f, bgFs_ = 44100;   // คุมเบส
  bool agcOn_ = false, agcHold_ = false; float agcC_ = 1, agcPow_ = 0.0398f, agcPu_ = 0.01f, agcPd_ = 0.001f, agcGu_ = 0.001f, agcGd_ = 0.01f;   // AGC
  Coef bgLp_ = kIdentity; float bgLpS_[2] = {0, 0}, bgS_[2][2] = {{0, 0}, {0, 0}};
  Svf bgSvf_ = kSvfId; bool bgSvfOn_ = false;   // shelf ของคุมเบส (SVF)
  static constexpr float kBaTarget = -6.0f, kBaMax = 9.0f;   // เบสอัตโนมัติ: สัดส่วนเบสเป้าหมาย (dB เทียบทั้งเพลง) / ดันได้สูงสุด
  bool baOn_ = false, baSvfOn_ = false;
  float baGain_ = 0, baPb_ = 0.01f, baPt_ = 0.04f, baPa_ = 0.001f, baUp_ = 0.001f, baDn_ = 0.01f, baLpS_[2] = {0, 0}, baS_[2][2] = {{0, 0}, {0, 0}};
  Svf baSvf_ = kSvfId;
  float bgPk_[16] = {0}; int bgPkI_ = 0;   // พีกเบสย้อนหลัง 16 บล็อก
  float lgain_ = 1, lgrMin_ = 1, lrel_ = 0.0003f;   // ลิมิตเตอร์
  float lrelK_ = 0.9997f, ld_ = 0;                   // ld_ = 1 - เกนปัจจุบัน
  static const int kLook = 64;                       // มองล่วงหน้า 64 ตัวอย่าง (หน่วง 63 = 1.4 ms ที่ 44.1 kHz)
  static const int kHold = 768;                      // ค้างเกนไว้ 17 ms (ยาวกว่าครึ่งคลื่นเบสต่ำสุด ~30 Hz) ไม่ให้เกนกระเพื่อมตามคลื่นเบสทีละลูก
  float dqv_[kHold], lenv_[kLook], ldl_[kLook], ldr_[kLook];   // คิวค่าเกนที่ต้องการ (ค่า) + บัฟเฟอร์หน่วง
  uint16_t dqt_[kHold], lt_ = 0;                                // เวลา (ลำดับตัวอย่าง วนรอบ 65536) ของแต่ละค่าในคิว
  int li_ = 0, dqh_ = 0, dqn_ = 0;
  // ครอสโอเวอร์แบบขนาน
  float xfC_[4] = {8, 8, 11.5f, 11.5f}, xfT_[4] = {8, 8, 11.5f, 11.5f};   // log2 ความถี่ตัด (ปัจจุบัน/เป้า)
  Svf xsv_[4] = {kSvfId, kSvfId, kSvfId, kSvfId};
  float xmixC_ = 0; int xwarm_ = 0;
  float xs_[2][8][2] = {};
  Svf xsvCoef(int i) const { return svfCoef(i == 0 || i == 2 ? LP : HP, exp2f(xfC_[i]), 0, 0.7071f, 1.0f, fsS_); }
  float xgC_[3] = {1, 1, 1}, xgT_[3] = {1, 1, 1};
  bool xon_ = false, xact_ = false;
  float xa_[kBlock], xb_[kBlock], xh_[kBlock];
  int active_ = 0;
};

}  // namespace eq
