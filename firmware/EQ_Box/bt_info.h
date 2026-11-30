// bt_info.h — ชื่อ/ที่อยู่มือถือที่ต่ออยู่ (ย้ายออกจาก .ino เพราะตัวสร้าง prototype ของ Arduino
// สร้างหัวฟังก์ชัน template แบบ trailing return type ผิด ทำให้คอมไพล์ไม่ผ่าน)
#pragma once
#include <Arduino.h>
#include <stdio.h>

// ใช้ฟังก์ชันของไลบรารีถ้ามี (ต่างกันตามเวอร์ชัน) ไม่มีก็คืนค่าว่าง
template <class T> auto srcName(T& s, int) -> decltype(s.get_connected_source_name(), String()) {
  const char* n = s.get_connected_source_name(); return n ? String(n) : String();
}
template <class T> String srcName(T&, long) { return String(); }
template <class T> auto srcAddr(T& s, int) -> decltype(s.get_current_peer_address(), String()) {
  auto* a = s.get_current_peer_address();
  if (!a) return String();
  char b[18]; snprintf(b, sizeof b, "%02X:%02X:%02X:%02X:%02X:%02X", (*a)[0], (*a)[1], (*a)[2], (*a)[3], (*a)[4], (*a)[5]);
  return String(b);
}
template <class T> String srcAddr(T&, long) { return String(); }
