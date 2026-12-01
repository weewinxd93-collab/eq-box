// ble_uart.h — ช่องรับคำสั่งทาง BLE (Nordic UART Service) สำหรับมือถือ Android / iPhone / คอม (Web Bluetooth)
// ทำงานคู่กับบลูทูธ Classic (A2DP + SPP) บน controller โหมด BTDM ใช้ Bluedroid GATTS โดยตรง
//   Service 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
//   RX (มือถือเขียนคำสั่ง)  6E400002-...   write / write without response
//   TX (กล่องแจ้งคำตอบ)    6E400003-...   notify
// ข้อความเป็นบรรทัด ('\n') ชุดเดียวกับ Bluetooth Serial / USB
#pragma once
#include <Arduino.h>
#include <string.h>
#include <freertos/stream_buffer.h>
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gatt_common_api.h"

namespace bleu {

enum { IDX_SVC, IDX_RX_DECL, IDX_RX_VAL, IDX_TX_DECL, IDX_TX_VAL, IDX_TX_CCC, IDX_NB };

// UUID แบบ little-endian
static const uint8_t SVC_UUID[16] = {0x9E,0xCA,0xDC,0x24,0x0E,0xE5,0xA9,0xE0,0x93,0xF3,0xA3,0xB5,0x01,0x00,0x40,0x6E};
static const uint8_t RX_UUID[16]  = {0x9E,0xCA,0xDC,0x24,0x0E,0xE5,0xA9,0xE0,0x93,0xF3,0xA3,0xB5,0x02,0x00,0x40,0x6E};
static const uint8_t TX_UUID[16]  = {0x9E,0xCA,0xDC,0x24,0x0E,0xE5,0xA9,0xE0,0x93,0xF3,0xA3,0xB5,0x03,0x00,0x40,0x6E};

static const uint16_t kPrimSvc  = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t kCharDecl = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t kCcc      = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint8_t  kPropRx   = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
static const uint8_t  kPropTx   = ESP_GATT_CHAR_PROP_BIT_NOTIFY;
static uint8_t rxVal[1] = {0}, txVal[1] = {0}, cccVal[2] = {0, 0};

static const esp_gatts_attr_db_t kDb[IDX_NB] = {
  {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t*)&kPrimSvc, ESP_GATT_PERM_READ, 16, 16, (uint8_t*)SVC_UUID}},
  {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t*)&kCharDecl, ESP_GATT_PERM_READ, 1, 1, (uint8_t*)&kPropRx}},
  {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_128, (uint8_t*)RX_UUID, ESP_GATT_PERM_WRITE, 512, 1, rxVal}},
  {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t*)&kCharDecl, ESP_GATT_PERM_READ, 1, 1, (uint8_t*)&kPropTx}},
  {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_128, (uint8_t*)TX_UUID, ESP_GATT_PERM_READ, 512, 1, txVal}},
  {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t*)&kCcc, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE, 2, 2, cccVal}},
};

static StreamBufferHandle_t inBuf = nullptr;     // ข้อมูลที่มือถือเขียนเข้ามา (callback -> loop)
static esp_gatt_if_t gattsIf = ESP_GATT_IF_NONE;
static uint16_t handles[IDX_NB];
static volatile uint16_t connId = 0xFFFF;
static volatile uint16_t mtu = 23;
static volatile bool notifyOn = false;
static volatile bool mtuChanged = false;         // loop แจ้ง "@mtu N" ให้หน้าเว็บรู้ขนาดก้อนที่ส่งได้
static volatile bool connChanged = false;
static volatile bool congested = false;   // คิวส่งของ BLE เต็ม (รอให้ว่างก่อนส่งต่อ)
static uint8_t advPending = 0;
static char devName[32] = "EQ-Box";

static esp_ble_adv_params_t advParams;

static void startAdv() { esp_ble_gap_start_advertising(&advParams); }

static void gapCb(esp_gap_ble_cb_event_t e, esp_ble_gap_cb_param_t*) {
  if (e == ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT || e == ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT) {
    if (advPending && --advPending == 0) startAdv();
  }
}

static void gattsCb(esp_gatts_cb_event_t e, esp_gatt_if_t ifc, esp_ble_gatts_cb_param_t* p) {
  switch (e) {
    case ESP_GATTS_REG_EVT: {
      gattsIf = ifc;
      esp_ble_gap_set_device_name(devName);
      esp_ble_adv_data_t adv;  memset(&adv, 0, sizeof adv);
      adv.flag = ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT;
      adv.service_uuid_len = 16; adv.p_service_uuid = (uint8_t*)SVC_UUID;
      esp_ble_adv_data_t rsp;  memset(&rsp, 0, sizeof rsp);
      rsp.set_scan_rsp = true; rsp.include_name = true;
      advPending = 2;
      esp_ble_gap_config_adv_data(&adv);
      esp_ble_gap_config_adv_data(&rsp);
      esp_ble_gatts_create_attr_tab(kDb, ifc, IDX_NB, 0);
      break;
    }
    case ESP_GATTS_CREAT_ATTR_TAB_EVT:
      if (p->add_attr_tab.status == ESP_GATT_OK && p->add_attr_tab.num_handle == IDX_NB) {
        memcpy(handles, p->add_attr_tab.handles, sizeof(handles));
        esp_ble_gatts_start_service(handles[IDX_SVC]);
      }
      break;
    case ESP_GATTS_CONNECT_EVT:
      connId = p->connect.conn_id; mtu = 23; notifyOn = false; connChanged = true;
      {  // ขอช่วงคุย 15–30 ms และรอ 6 วินาทีก่อนตัดว่าหลุด (วิทยุตัวเดียวต้องแบ่งเวลาให้เพลง A2DP ด้วย)
         // เคยตั้ง 30–50 ms: ข้อความยาว (โหลดช่องบันทึก ~550 ไบต์) ส่งไม่ทัน → หน้าเว็บได้แค่เสียง จุด EQ ไม่มา
        esp_ble_conn_update_params_t cp = {};
        memcpy(cp.bda, p->connect.remote_bda, sizeof(esp_bd_addr_t));
        cp.min_int = 0x0C; cp.max_int = 0x18; cp.latency = 0; cp.timeout = 600;   // หน่วย 1.25 ms / 10 ms
        esp_ble_gap_update_conn_params(&cp);
      }
      break;
    case ESP_GATTS_DISCONNECT_EVT:
      connId = 0xFFFF; notifyOn = false; connChanged = true; congested = false;
      startAdv();                                   // ให้เครื่องอื่นต่อได้อีก
      break;
    case ESP_GATTS_CONGEST_EVT:
      congested = p->congest.congested;
      break;
    case ESP_GATTS_MTU_EVT:
      mtu = p->mtu.mtu; mtuChanged = true;
      break;
    case ESP_GATTS_WRITE_EVT:
      if (p->write.is_prep) break;                  // ไม่รองรับ long write: หน้าเว็บแบ่งก้อนตาม MTU เอง
      if (p->write.handle == handles[IDX_RX_VAL]) {
        if (inBuf) xStreamBufferSend(inBuf, p->write.value, p->write.len, 0);
      } else if (p->write.handle == handles[IDX_TX_CCC] && p->write.len >= 2) {
        notifyOn = (p->write.value[0] & 0x01) != 0;
        if (notifyOn) mtuChanged = true;            // แจ้ง MTU อีกครั้งเมื่อหน้าเว็บพร้อมรับ
      }
      break;
    default:
      break;
  }
}

// เรียกหลัง a2dp.start() (Bluedroid ต้องเปิดแล้ว และ controller ต้องเป็นโหมด BTDM)
inline bool begin(const char* name) {
  strncpy(devName, name, sizeof(devName) - 1);
  inBuf = xStreamBufferCreate(2048, 1);
  memset(&advParams, 0, sizeof advParams);
  advParams.adv_int_min = 0x40; advParams.adv_int_max = 0x80;      // 40-80 ms
  advParams.adv_type = ADV_TYPE_IND;
  advParams.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
  advParams.channel_map = ADV_CHNL_ALL;
  advParams.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;
  esp_err_t e1 = esp_ble_gap_register_callback(gapCb);
  esp_err_t e2 = esp_ble_gatts_register_callback(gattsCb);
  esp_ble_gatt_set_local_mtu(517);
  esp_err_t e3 = esp_ble_gatts_app_register(0x55);
  Serial.printf("BLE init: %s / %s / %s\n", esp_err_to_name(e1), esp_err_to_name(e2), esp_err_to_name(e3));
  return e1 == ESP_OK && e2 == ESP_OK && e3 == ESP_OK;
}

inline bool connected() { return connId != 0xFFFF; }
inline bool ready() { return connected() && notifyOn && gattsIf != ESP_GATT_IF_NONE; }

// ส่งข้อความเป็นก้อนตาม MTU ผ่าน notify
inline void send(const String& s) {
  if (!ready()) return;
  const uint8_t* d = (const uint8_t*)s.c_str();
  size_t len = s.length(), off = 0;
  const size_t chunk = mtu > 3 ? mtu - 3 : 20;
  // วิทยุยุ่ง (congested) หรือคิวเต็ม: รอแล้วส่งก้อนเดิมซ้ำ (เดิมเลิกส่งกลางคัน → คำตอบยาว เช่นโหลดช่องบันทึก หายไปทั้งบรรทัด)
  uint32_t t0 = millis();
  while (off < len && ready()) {
    if (millis() - t0 > 5000) break;   // รอนานสุด 5 วินาทีต่อข้อความ (ไม่ให้ค้าง) · ข้อความยาวที่ MTU 23 ต้องส่ง ~30 ชิ้น
    if (congested) { delay(5); continue; }
    size_t n = len - off > chunk ? chunk : len - off;
    if (esp_ble_gatts_send_indicate(gattsIf, connId, handles[IDX_TX_VAL], n, (uint8_t*)d + off, false) != ESP_OK) { delay(5); continue; }
    off += n;
  }
}

}  // namespace bleu
