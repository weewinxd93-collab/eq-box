// spectrum.h — วิเคราะห์ความถี่สัญญาณเข้า/ออก เป็น 31 ย่าน (ตรงกับแถบ GEQ) เพื่อแสดงบนหน้าเว็บ
// ใช้ FFT จำนวนเชิงซ้อนครั้งเดียววิเคราะห์สัญญาณจริง 2 ชุดพร้อมกัน (เข้า = ส่วนจริง, ออก = ส่วนจินตภาพ)
// ไม่พึ่ง Arduino คอมไพล์ทดสอบบนคอมได้
#pragma once
#include <math.h>
#include <stdint.h>
#include "eq_dsp.h"

namespace spec {

static const int N = 1024;          // 23 ms ที่ 44.1 kHz, ความละเอียด ~43 Hz ต่อ bin (ประหยัด RAM ให้ BLE)

// FFT แบบ radix-2 ในที่ (in-place)
inline void fft(float* re, float* im, int n) {
  for (int i = 1, j = 0; i < n; i++) {
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
  }
  for (int len = 2; len <= n; len <<= 1) {
    const float ang = -2.0f * (float)M_PI / len;
    const float wr = cosf(ang), wi = sinf(ang);
    const int half = len >> 1;
    for (int i = 0; i < n; i += len) {
      float cr = 1, ci = 0;
      for (int k = 0; k < half; k++) {
        const int a = i + k, b = a + half;
        const float xr = re[b] * cr - im[b] * ci, xi = re[b] * ci + im[b] * cr;
        re[b] = re[a] - xr; im[b] = im[a] - xi;
        re[a] += xr; im[a] += xi;
        const float t = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = t;
      }
    }
  }
}

// re: สัญญาณเข้า mono N ตัวอย่าง, im: สัญญาณออก mono N ตัวอย่าง (±1 = full scale)
// ทำงานในที่ (ใช้ RAM แค่ 2 บัฟเฟอร์) ผล: ระดับ dBFS ต่อย่าน (ไซน์เต็มสเกล = 0 dB) ใน bandIn/bandOut (31 ค่า)
inline void analyze(float* re, float* im, float fs, float* bandIn, float* bandOut) {
  for (int i = 0; i < N; i++) {
    const float w = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (N - 1));   // Hann
    re[i] *= w; im[i] *= w;
  }
  fft(re, im, N);
  // ไซน์เต็มสเกลกับหน้าต่าง Hann: กำลังรวมด้านบวก = N^2 * 3/32
  const float norm = 1.0f / ((float)N * (float)N * 3.0f / 32.0f);
  const float df = fs / N;
  for (int b = 0; b < eq::kGeqBands; b++) {
    const float fc = eq::kGeqFreq[b];
    const float fl = fc * 0.8909f, fh = fc * 1.1225f;          // ±1/6 octave
    int kl = (int)ceilf(fl / df), kh = (int)floorf(fh / df);
    if (kh < kl) { kl = kh = (int)lroundf(fc / df); }             // ย่านแคบกว่า 1 bin: ใช้ bin ใกล้สุด
    if (kl < 1) kl = 1;                                          // ข้าม bin 0 (DC)
    if (kh > N / 2 - 1) kh = N / 2 - 1;
    if (kh < kl) kh = kl;   // ย่านต่ำกว่า bin แรก (20/25/31.5 Hz ที่ N=1024): ใช้ bin 1 แทนที่จะว่างเปล่า
    float pi = 0, po = 0;
    for (int k = kl; k <= kh; k++) {
      const int m = N - k;
      const float ar = re[k] + re[m], ai = im[k] - im[m];      // 2 * X_in[k]
      const float br = im[k] + im[m], bi = re[m] - re[k];      // 2 * X_out[k]
      pi += (ar * ar + ai * ai) * 0.25f;
      po += (br * br + bi * bi) * 0.25f;
    }
    pi *= norm; po *= norm;
    bandIn[b] = 10.0f * log10f(pi > 1e-12f ? pi : 1e-12f);
    bandOut[b] = 10.0f * log10f(po > 1e-12f ? po : 1e-12f);
  }
}

}  // namespace spec
