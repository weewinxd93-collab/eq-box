# EQ Box — โค้ดเฟิร์มแวร์ (ESP32)

กล่อง EQ รับเพลงทางบลูทูธ (A2DP) แล้วปรับเสียงด้วย TONE / PEQ 8 จุด / GEQ 31 แถบ / ครอสโอเวอร์ 3 ทาง / ลิมิตเตอร์
ควบคุมจากหน้าเว็บ https://weewinxd93-collab.github.io/eq-box/ ผ่าน BLE (มือถือ) หรือสาย USB (คอม)

## ฮาร์ดแวร์
| ชิ้นส่วน | รุ่น |
|---|---|
| บอร์ด | ESP32-WROOM-32 DevKit (ชิป ESP32-D0WD-V3, ชิป USB CP2102) |
| ตัวแปลงเสียง (DAC) | PCM5102A |

| PCM5102A | ESP32 |
|---|---|
| BCK | GPIO26 |
| LCK (LRCK) | GPIO25 |
| DIN | GPIO22 |
| VIN | 3V3 |
| GND | GND |

## เครื่องมือ (เวอร์ชันที่ใช้ได้แน่นอน)
- arduino-cli 1.6.0
- ESP32 core **3.3.13** (รุ่น 4.x ใช้ RAM มากเกิน บลูทูธเริ่มไม่ได้)
- ไลบรารี: ESP32-A2DP 1.8.12, audio-tools 1.3.0, ArduinoJson 7.4.3

## คอมไพล์
```
arduino-cli compile --fqbn esp32:esp32:esp32:PartitionScheme=huge_app --output-dir build/EQ_Box EQ_Box
```

## อัปโหลด
```
arduino-cli upload -p COM17 --fqbn esp32:esp32:esp32:PartitionScheme=huge_app --input-dir build/EQ_Box EQ_Box
```
ถ้าขึ้น `Wrong boot mode` ให้เข้าโหมดโหลดด้วยมือ: กด BOOT ค้าง → กด EN แล้วปล่อย → ปล่อย BOOT แล้วอัปโหลดใหม่
(แก้ถาวร: ต่อตัวเก็บประจุ 10 µF ระหว่างขา EN กับ GND — ขั้วลบเข้า GND)

## ทดสอบบนบอร์ด (ผ่านสาย USB, 115200)
- `!selftest` ทดสอบตัวประมวลเสียง 6 ข้อ (ผ่านตรง, ไม่เกินเพดาน, CPU, เกนกลับ, Mono, บาลานซ์)
- `!status` สถานะ · `!get` ค่าที่ตั้งอยู่

## ไฟล์
| ไฟล์ | หน้าที่ |
|---|---|
| `EQ_Box/EQ_Box.ino` | โปรแกรมหลัก: บลูทูธ, คำสั่ง, เสียงทดสอบ, A/B, บันทึกค่า |
| `EQ_Box/eq_dsp.h` | ตัวประมวลเสียง (EQ, ครอสโอเวอร์, ลิมิตเตอร์มองล่วงหน้า) — สูตรตรงกับ `dsp-core` ใน index.html |
| `EQ_Box/ble_uart.h` | BLE (Nordic UART) สำหรับมือถือ |
| `EQ_Box/spectrum.h` | วิเคราะห์ความถี่ 31 ย่านสำหรับกราฟ |
| `EQ_Box/bt_info.h` | ชื่อ/ที่อยู่เครื่องที่ส่งเพลง |
| `tools/publish-page.ps1` | อัปเดตหน้าเว็บขึ้น GitHub Pages |
| `tools/eqbox-watcher.ps1`, `install-watcher.ps1` | เปิดหน้ามิกซ์อัตโนมัติบนคอมเมื่อต่อลำโพง EQ-Box |
