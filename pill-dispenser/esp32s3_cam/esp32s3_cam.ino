/*
  เครื่องจ่ายยา — ESP32-S3 CAM (สะพานระหว่างเว็บแอปกับบอร์ดหลัก + กล้อง)

  - ต่อ Wi-Fi แล้วเปิด WebSocket ที่พอร์ต 81  (เว็บแอปเชื่อมที่ ws://<IP>:81 หรือ ws://pill.local:81)
  - คำสั่งจากเว็บ -> ส่งต่อให้บอร์ดหลักทาง UART (JSON ทีละบรรทัด)
  - ข้อความจากบอร์ดหลัก -> ส่งต่อให้เว็บทุกหน้าที่เชื่อมอยู่
  - {"type":"snap",...} จากบอร์ดหลัก และ {"cmd":"capture","floor":3,"slot":4,"phase":"test"} จากเว็บ -> ถ่ายภาพแล้วส่งเป็น
      {"type":"photo","floor":3,"slot":4,"phase":"dispensed","at":12345,"img":"data:image/jpeg;base64,..."}
      ถ้าถ่ายไม่สำเร็จ ส่ง {"type":"photo_error","floor":3,"slot":4,"phase":"test","msg":"..."}
  - พิมพ์คำสั่งใน Serial Monitor ของกล้อง (สาย USB) ได้ เช่น test 3 4, goto 3 4, ir, photo, help
      กล้องจะส่งต่อให้บอร์ดหลักทาง UART และแสดงผลตอบกลับจากบอร์ดหลัก
  - ส่งสถานะเครือข่ายให้บอร์ดหลักทุก 3 วินาที (แสดง IP บนจอ OLED)
  - ดึงเวลาประเทศไทยจากอินเทอร์เน็ต (NTP) ส่งให้บอร์ดหลักตอนเปิดเครื่องและทุก 10 นาที
      {"cmd":"time","y":2026,"mo":11,"d":13,"h":8,"mi":0,"s":0,"src":"ntp"}
  - เปิดหน้าเว็บเองที่พอร์ต 80 (ไม่ต้องเปิด cmd ในคอม): มือถือ/คอมเปิด http://<IP กล้อง> หรือ http://pill.local
      บัญชีผู้ใช้ ตารางเวลา และ Wi-Fi ที่ตั้งจากเว็บ เก็บในกล้อง (ไม่หายตอนปิดเครื่อง/อัปโค้ดใหม่)
      Wi-Fi ของกล้องเอง "PillDispenser" (รหัส 12345678) เปิดตลอด -> http://192.168.4.1
      หน้าเว็บอยู่ในไฟล์ web_files.h (สร้างจาก webapp/ ด้วย tools/make_web_files.py) ต้องอยู่โฟลเดอร์เดียวกับไฟล์นี้

  บอร์ดที่ใช้: ESP32-S3 N16R8 CAM + OV2640 (แฟลช 16MB, PSRAM 8MB) ผังขาเหมือน Freenove ESP32-S3 CAM
  Arduino IDE > Tools
    Board: "ESP32S3 Dev Module"
    Flash Size: "16MB (128Mb)"
    PSRAM: "Disabled"  ← บอร์ดนี้เปิด PSRAM แล้วเกิด CORRUPT HEAP / รีเซ็ตเอง ปิดแล้วนิ่ง (ภาพจะเป็น 320x240)
    Partition Scheme: "16M Flash (3MB APP/9.9MB FATFS)"
    USB CDC On Boot: "Enabled"  เมื่อเสียบสายช่อง USB (native) ← บอร์ดนี้ใช้แบบนี้แล้วเห็นข้อความใน Serial Monitor
      (ถ้าเสียบช่องที่เขียนว่า COM/UART ให้ตั้งเป็น "Disabled")
  ไลบรารี: WebSockets (Markus Sattler), ArduinoJson (Benoit Blanchon) v7
*/

#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include "esp_camera.h"
#include "mbedtls/base64.h"
#include <time.h>
#include <WebServer.h>
#include <Preferences.h>
#include "mbedtls/sha256.h"
#include "web_files.h"

// ==========================================
// ตัวช่วยหาปัญหา
// ==========================================
#define USE_CAMERA 1   // ตั้งเป็น 0 เพื่อปิดกล้องชั่วคราว (ใช้ทดสอบว่าบอร์ดค้างเพราะกล้องหรือไม่)

// ==========================================
// ตั้งค่า Wi-Fi
// ==========================================
const char *WIFI_SSID = "YOUR_WIFI";
const char *WIFI_PASS = "YOUR_PASSWORD";
const char *HOSTNAME  = "pill";            // ws://pill.local:81
// ตั้ง Wi-Fi จากหน้าเว็บได้ (แท็บ SETTING > Wi-Fi ของเครื่อง) ค่าที่ตั้งจากเว็บจะใช้แทนสองบรรทัดบน
// Wi-Fi ของกล้องเอง เปิดตลอด: ชื่อ PillDispenser รหัส 12345678 -> http://192.168.4.1
// เลขที่อยู่คงที่เมื่อต่อฮอตสปอต iPhone (วง 172.20.10.x): เปิดเว็บ http://172.20.10.14 ได้ตลอด ไม่ว่าเครื่องไหนต่อก่อน
// iPhone แจกเลขเรียงจาก .2 ขึ้นไป .14 เป็นเลขท้ายสุดของวง จึงไม่ชนกับเครื่องอื่น · Wi-Fi อื่นใช้เลขที่ได้รับตามปกติ
const IPAddress FIXED_IP(172, 20, 10, 14);
const IPAddress FIXED_GW(172, 20, 10, 1);
const IPAddress FIXED_MASK(255, 255, 255, 240);
bool fixedChecked = false;
const char *AP_SSID = "PillDispenser";
const char *AP_PASS = "12345678";

// ==========================================
// เวลาจากอินเทอร์เน็ต (NTP) ส่งให้บอร์ดหลัก
// ==========================================
const char *TZ_INFO = "ICT-7";            // เวลาประเทศไทย UTC+7
const char *NTP1 = "pool.ntp.org";
const char *NTP2 = "time.google.com";
const uint32_t TIME_SYNC_MS = 10UL * 60 * 1000;   // ส่งเวลาให้บอร์ดหลักทุก 10 นาที
bool ntpStarted = false;
uint32_t lastTimeSentMs = 0, lastTimeTryMs = 0;
bool timeSentOnce = false;

// ==========================================
// UART ไปบอร์ดหลัก (ไขว้ TX<->RX และต่อ GND ร่วม)
// ==========================================
#define BOARD_RX_PIN 14   // ต่อกับ GPIO17 (TX2) ของบอร์ดหลัก
#define BOARD_TX_PIN 21   // ต่อกับ GPIO16 (RX2) ของบอร์ดหลัก
HardwareSerial Board(1);

// ==========================================
// ขากล้อง: ESP32-S3 N16R8 CAM (OV2640) / Freenove ESP32-S3-WROOM CAM / ESP32-S3-EYE
// ตรงกับ CAMERA_MODEL_ESP32S3_EYE ใน camera_pins.h ของตัวอย่าง CameraWebServer
// ห้ามใช้ GPIO 35-37 (PSRAM แบบ OPI) และ 43-44 (USB-UART) ต่ออย่างอื่น
// ==========================================
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM    8
#define Y3_GPIO_NUM    9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

WebSocketsServer ws(81);
WebServer http(80);
Preferences prefs;
// หน้าเว็บทำงานใน task แยก (core 0) ไม่ให้ Chrome ที่เปิดการเชื่อมต่อค้างไว้ บล็อกการส่งข้อความเครื่อง <-> เว็บ
SemaphoreHandle_t prefsLock;              // กันอ่าน/เขียนตารางเวลาพร้อมกันสอง task
SemaphoreHandle_t pendLock;
volatile bool pendSchedBroadcast = false;
volatile bool wifiChanging = false;
volatile uint32_t lastReconnectMs = 0;       // กำลังลอง Wi-Fi ใหม่จากหน้าเว็บ: loop() อย่าเพิ่งต่อ Wi-Fi เดิม // งานที่ task หน้าเว็บฝากให้ loop() ทำ (WebSocket/UART)
String pendBoardSchedule;
String staSsid, staPass;   // Wi-Fi ที่ใช้อยู่ (จากเว็บ หรือค่าในโค้ด)
bool camOk = false;
String rxBoard;
uint32_t lastNetMs = 0;

void sendLog(const String &msg, int client = -1);
void sendPhotoError(int floor, int slot, const char *phase, const String &msg);
void handleBoardLine(String &line);
void handleCommandJson(String line, int client);
bool sendTimeToBoard();
void markTakenStored(int floor, int slot, const char *at);
void startHttp();

// ==========================================
// กล้อง
// ==========================================
bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;
  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;
  c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM;
  c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_VGA;     // 640x480 ภาพละ ~20-40 KB
  c.jpeg_quality = 14;              // 10-63 ตัวเลขมาก = ไฟล์เล็ก
  c.fb_count = 1;
  c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;   // ถ่ายเฉพาะตอนขอภาพ ไม่ให้กล้องเขียนหน่วยความจำตลอดเวลา (กัน CORRUPT HEAP ตอนต่อ Wi-Fi)
  if (psramFound()) {
    c.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    c.fb_location = CAMERA_FB_IN_DRAM;
    c.frame_size = FRAMESIZE_QVGA;  // ไม่มี PSRAM ใช้ภาพเล็ก
  }
  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed 0x%x\n", err);
    return false;
  }
  return true;
}

// ถ่ายภาพแล้วส่งให้เว็บทุกหน้า
void snapAndSend(int floor, int slot, const char *phase) {
  if (!camOk) { sendPhotoError(floor, slot, phase, "กล้องไม่พร้อม (เริ่มต้นกล้องไม่สำเร็จ ตรวจสายแพกล้อง)"); return; }

  // ทิ้งเฟรมเก่าที่ค้างในบัฟเฟอร์ เพื่อให้ได้ภาพ ณ ตอนนี้จริง ๆ
  camera_fb_t *fb = esp_camera_fb_get();
  if (fb) esp_camera_fb_return(fb);
  fb = esp_camera_fb_get();
  if (!fb) { sendPhotoError(floor, slot, phase, "ถ่ายภาพไม่สำเร็จ"); return; }

  size_t b64Len = 0;
  mbedtls_base64_encode(nullptr, 0, &b64Len, fb->buf, fb->len);   // หาขนาด
  String head = "{\"type\":\"photo\",\"floor\":" + String(floor) + ",\"slot\":" + String(slot) +
                ",\"phase\":\"" + String(phase) + "\",\"at\":" + String(millis()) +
                ",\"img\":\"data:image/jpeg;base64,";
  const char *tail = "\"}";
  size_t total = head.length() + b64Len + strlen(tail) + 1;

  char *msg = (char *)(psramFound() ? ps_malloc(total) : malloc(total));
  if (!msg) { esp_camera_fb_return(fb); sendPhotoError(floor, slot, phase, "หน่วยความจำไม่พอสำหรับภาพ"); return; }

  memcpy(msg, head.c_str(), head.length());
  size_t written = 0;
  mbedtls_base64_encode((unsigned char *)msg + head.length(), b64Len, &written, fb->buf, fb->len);
  size_t pos = head.length() + written;
  memcpy(msg + pos, tail, strlen(tail));
  pos += strlen(tail);
  msg[pos] = 0;
  size_t jpgLen = fb->len;
  esp_camera_fb_return(fb);

  ws.broadcastTXT((uint8_t *)msg, pos);
  free(msg);
  Serial.printf("ส่งภาพ ชั้น %d ช่อง %d (%s) %u bytes\n", floor, slot, phase, (unsigned)jpgLen);
}

// ==========================================
// ส่งข้อความ
// ==========================================
void sendLog(const String &msg, int client) {
  JsonDocument d;
  d["type"] = "log";
  d["msg"] = "กล้อง: " + msg;
  String s;
  serializeJson(d, s);
  if (client >= 0) ws.sendTXT(client, s);
  else ws.broadcastTXT(s);
  Serial.println(s);
}

void sendPhotoError(int floor, int slot, const char *phase, const String &msg) {
  JsonDocument d;
  d["type"] = "photo_error";
  d["floor"] = floor;
  d["slot"] = slot;
  d["phase"] = phase;
  d["msg"] = msg;
  String s;
  serializeJson(d, s);
  ws.broadcastTXT(s);
  Serial.println(s);
}

// ส่งเวลาปัจจุบันให้บอร์ดหลัก (รูปแบบเดียวกับคำสั่ง time ของเว็บ)
bool sendTimeToBoard() {
  struct tm t;
  if (!getLocalTime(&t, 0) || t.tm_year + 1900 < 2024) return false;   // ยังไม่ได้เวลาจาก NTP
  JsonDocument d;
  d["cmd"] = "time";
  d["y"] = t.tm_year + 1900;
  d["mo"] = t.tm_mon + 1;
  d["d"] = t.tm_mday;
  d["h"] = t.tm_hour;
  d["mi"] = t.tm_min;
  d["s"] = t.tm_sec;
  d["src"] = "ntp";
  String s;
  serializeJson(d, s);
  Board.println(s);
  return true;
}

void sendNetToBoard() {
  JsonDocument d;
  d["type"] = "net";
  bool sta = WiFi.status() == WL_CONNECTED;
  d["wifi"] = true;
  d["ip"] = sta ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  d["clients"] = ws.connectedClients();
  String s;
  serializeJson(d, s);
  Board.println(s);
}

// ==========================================
// WebSocket จากเว็บแอป
// ==========================================
void onWs(uint8_t num, WStype_t type, uint8_t *payload, size_t len) {
  switch (type) {
    case WStype_CONNECTED:
      Serial.printf("[%u] เว็บเชื่อมต่อ\n", num);
      sendLog("เชื่อมต่อเครื่องจ่ายยาแล้ว", num);
      sendNetToBoard();
      break;

    case WStype_DISCONNECTED:
      Serial.printf("[%u] เว็บตัดการเชื่อมต่อ\n", num);
      sendNetToBoard();
      break;

    case WStype_TEXT: {
      String line((const char *)payload, len);
      handleCommandJson(line, num);
      break;
    }
    default:
      break;
  }
}

// คำสั่ง JSON จากเว็บ (client >= 0) หรือจาก Serial Monitor ของกล้อง (client = -1)
void handleCommandJson(String line, int client) {
  line.replace("\n", " ");   // UART ใช้ขึ้นบรรทัดใหม่เป็นตัวแบ่งข้อความ
  line.replace("\r", " ");
  JsonDocument doc;
  if (deserializeJson(doc, line)) {
    if (client >= 0) sendLog("ได้ข้อความที่ไม่ใช่ JSON", client);
    else Serial.println("JSON ไม่ถูกต้อง พิมพ์ help เพื่อดูคำสั่ง");
    return;
  }
  const char *cmd = doc["cmd"] | "";
  if (!strcmp(cmd, "capture")) {             // กล้องจัดการเอง
    snapAndSend(doc["floor"] | 0, doc["slot"] | 0, doc["phase"] | "manual");
  } else {
    Board.println(line);                     // ส่งต่อให้บอร์ดหลักทาง UART
    if (client < 0) Serial.println("→ บอร์ดหลัก " + line);
  }
}

// ==========================================
// Serial Monitor ของกล้อง (สาย USB): พิมพ์คำสั่งแล้วส่งต่อให้บอร์ดหลัก
//   test 3 4 · goto 3 4 · dispense 3 4 · photo · ir · stop · cancel · time · wifi · status on/off · help
//   หรือพิมพ์ JSON ตรง ๆ เช่น {"cmd":"goto","floor":3,"slot":4}
// ==========================================
bool showStatus = false;     // แสดงข้อความ status ของบอร์ดหลักทุก 2 วินาทีหรือไม่

void printHelp() {
  Serial.println("คำสั่ง (พิมพ์แล้วกด Enter):");
  Serial.println("  test ชั้น ช่อง      ทดสอบครบวงจร เช่น test 3 4");
  Serial.println("  goto ชั้น ช่อง      หมุนไปช่อง");
  Serial.println("  dispense ชั้น ช่อง  หมุนและดันยา");
  Serial.println("  photo              ถ่ายภาพทดสอบ (ดูภาพได้ในเว็บ)");
  Serial.println("  ir                 ค่าเซนเซอร์ตรวจยา");
  Serial.println("  stop / cancel      หยุดเพลง / ยกเลิกการทดสอบ");
  Serial.println("  time               ส่งเวลาจากอินเทอร์เน็ตให้บอร์ดหลักทันที");
  Serial.println("  wifi               สถานะ Wi-Fi และ IP");
  Serial.println("  status on / off    แสดง / ซ่อนสถานะของบอร์ดหลักทุก 2 วินาที");
  Serial.println("  resetusers         ลบบัญชีผู้ใช้ทั้งหมดที่เก็บในกล้อง (ลืมรหัส)");
  Serial.println("  resetwifi          ล้าง Wi-Fi ที่ตั้งจากเว็บ");
  Serial.println("  {...}              ส่งคำสั่ง JSON ตรง ๆ");
}

void handleConsoleLine(String line) {
  line.trim();
  if (!line.length()) return;
  if (line[0] == '{') { handleCommandJson(line, -1); return; }

  char w[16] = "";
  int f = 0, s = 0;
  sscanf(line.c_str(), "%15s %d %d", w, &f, &s);
  String c = String(w);
  c.toLowerCase();
  bool pos = f >= 1 && f <= 7 && s >= 1 && s <= 6;

  if (c == "test" || c == "goto" || c == "dispense") {
    if (!pos) { Serial.println("ต้องระบุชั้น 1-7 และช่อง 1-6 เช่น " + c + " 3 4"); return; }
    handleCommandJson("{\"cmd\":\"" + c + "\",\"floor\":" + String(f) + ",\"slot\":" + String(s) + "}", -1);
  } else if (c == "ir" || c == "stop" || c == "cancel") {
    handleCommandJson("{\"cmd\":\"" + c + "\"}", -1);
  } else if (c == "photo" || c == "capture") {
    snapAndSend(0, 0, "test");
  } else if (c == "time") {
    if (sendTimeToBoard()) Serial.println("ส่งเวลาให้บอร์ดหลักแล้ว");
    else Serial.println("ยังไม่ได้เวลาจากอินเทอร์เน็ต (ตรวจว่าต่อ Wi-Fi บ้านที่มีเน็ต)");
  } else if (c == "wifi") {
    if (WiFi.status() == WL_CONNECTED) Serial.println("ต่อ " + staSsid + " แล้ว  มือถือ/คอมที่ต่อ " + staSsid + " เปิดเว็บ http://" + WiFi.localIP().toString() + "  (ws://" + WiFi.localIP().toString() + ":81)");
    else Serial.println("ยังต่อ " + staSsid + " ไม่ได้");
    Serial.println("Wi-Fi ของกล้อง " + String(AP_SSID) + " รหัส " + AP_PASS + "  เปิดเว็บ http://" + WiFi.softAPIP().toString());
    Serial.println("เว็บที่เชื่อมอยู่: " + String(ws.connectedClients()));
  } else if (c == "resetusers") {
    prefs.remove("users"); prefs.remove("tokens");
    Serial.println("ลบบัญชีผู้ใช้ทั้งหมดในกล้องแล้ว");
  } else if (c == "resetwifi") {
    prefs.remove("ssid"); prefs.remove("pass");
    Serial.println("ล้าง Wi-Fi ที่ตั้งจากเว็บแล้ว กลับไปใช้ค่าในโค้ด (กด RST)");
  } else if (c == "status") {
    showStatus = (f == 0 && line.indexOf("off") < 0);
    Serial.println(showStatus ? "แสดงสถานะทุก 2 วินาที" : "ซ่อนสถานะ");
  } else if (c == "help" || c == "?") {
    printHelp();
  } else {
    Serial.println("ไม่รู้จักคำสั่ง \"" + c + "\" พิมพ์ help เพื่อดูคำสั่งทั้งหมด");
  }
}

String rxConsole;
void pollConsole() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') { handleConsoleLine(rxConsole); rxConsole = ""; }
    else if (ch != '\r' && rxConsole.length() < 2000) rxConsole += ch;
  }
}

// ==========================================
// UART จากบอร์ดหลัก
// ==========================================
void handleBoardLine(String &line) {
  if (line[0] != '{') return;
  JsonDocument doc;
  if (deserializeJson(doc, line)) return;
  const char *type = doc["type"] | "";
  if (!strcmp(type, "snap")) {
    snapAndSend(doc["floor"] | 0, doc["slot"] | 0, doc["phase"] | "dispensed");
    return;
  }
  if (!strcmp(type, "taken")) markTakenStored(doc["floor"] | 0, doc["slot"] | 0, doc["at"] | "");
  ws.broadcastTXT(line);   // status / taken / log / moving / ready / dispensing
  // แสดงใน Serial Monitor ของกล้องด้วย (status ทุก 2 วินาทีจะซ่อนไว้ ยกเว้นพิมพ์ status on)
  if (strcmp(type, "status") || showStatus) Serial.println("← บอร์ดหลัก " + line);
}

void pollBoard() {
  while (Board.available()) {
    char c = Board.read();
    if (c == '\n') {
      rxBoard.trim();
      if (rxBoard.length()) handleBoardLine(rxBoard);
      rxBoard = "";
    } else if (c != '\r' && rxBoard.length() < 4000) {
      rxBoard += c;
    }
  }
}

// ==========================================
// หน้าเว็บ + API (บัญชีผู้ใช้ / ตารางเวลา / Wi-Fi) เก็บใน Preferences ของกล้อง
// ==========================================
String hashPass(const String &pass) {
  String in = "pill7:" + pass;
  uint8_t out[32];
  mbedtls_sha256((const unsigned char *)in.c_str(), in.length(), out, 0);
  char hex[65];
  for (int i = 0; i < 32; i++) sprintf(hex + i * 2, "%02x", out[i]);
  return String(hex);
}

String loadBlob(const char *key) {          // ข้อความยาว (เกิน 4000 ตัวอักษรได้)
  size_t n = prefs.getBytesLength(key);
  if (!n) return "";
  char *buf = (char *)malloc(n + 1);
  if (!buf) return "";
  prefs.getBytes(key, buf, n);
  buf[n] = 0;
  String s(buf);
  free(buf);
  return s;
}
void saveBlob(const char *key, const String &s) { prefs.putBytes(key, s.c_str(), s.length()); }

void apiReply(int code, JsonDocument &d) {
  String out;
  serializeJson(d, out);
  http.sendHeader("Cache-Control", "no-store");
  http.send(code, "application/json", out);
}
void apiError(int code, const char *err, const char *msg) {
  JsonDocument d;
  d["error"] = err;
  d["message"] = msg;
  apiReply(code, d);
}
bool apiBody(JsonDocument &body) {
  if (deserializeJson(body, http.arg("plain"))) { apiError(400, "badjson", "ข้อมูลไม่ถูกต้อง"); return false; }
  return true;
}

String newToken(const String &name) {
  char t[33];
  for (int i = 0; i < 4; i++) sprintf(t + i * 8, "%08x", (unsigned)esp_random());
  JsonDocument toks;
  deserializeJson(toks, loadBlob("tokens"));
  JsonArray a = toks.is<JsonArray>() ? toks.as<JsonArray>() : toks.to<JsonArray>();
  while (a.size() >= 12) a.remove(0);       // จำการเข้าสู่ระบบล่าสุด 12 เครื่อง
  JsonObject o = a.add<JsonObject>();
  o["t"] = t;
  o["n"] = name;
  String s;
  serializeJson(toks, s);
  saveBlob("tokens", s);
  return String(t);
}
String tokenUser(const char *tok) {          // "" = ไม่ได้เข้าสู่ระบบ
  if (!tok || !*tok) return "";
  JsonDocument toks;
  if (deserializeJson(toks, loadBlob("tokens"))) return "";
  for (JsonObject o : toks.as<JsonArray>()) if (!strcmp(o["t"] | "", tok)) return String(o["n"] | "");
  return "";
}
void dropToken(const char *tok) {
  JsonDocument toks;
  if (deserializeJson(toks, loadBlob("tokens"))) return;
  JsonArray a = toks.as<JsonArray>();
  for (size_t i = 0; i < a.size(); i++) if (!strcmp(a[i]["t"] | "", tok)) { a.remove(i); break; }
  String s;
  serializeJson(toks, s);
  saveBlob("tokens", s);
}

void apiInfo() {
  JsonDocument d;
  d["device"] = "meddispenser";
  bool sta = WiFi.status() == WL_CONNECTED;
  d["sta_ok"] = sta;
  d["sta_ssid"] = staSsid;
  d["sta_ip"] = sta ? WiFi.localIP().toString() : "";
  d["ap_ssid"] = AP_SSID;
  d["ap_ip"] = WiFi.softAPIP().toString();
  d["host"] = String(HOSTNAME) + ".local";
  apiReply(200, d);
}

void apiRegisterOrLogin(bool reg) {
  JsonDocument b;
  if (!apiBody(b)) return;
  String name = b["name"] | "", pass = b["pass"] | "";
  name.trim();
  if (!name.length() || pass.length() < 4) { apiError(400, "bad", "ชื่อหรือรหัสผ่านไม่ถูกต้อง"); return; }
  String key = name;
  key.toLowerCase();
  JsonDocument users;
  deserializeJson(users, loadBlob("users"));
  if (!users.is<JsonObject>()) users.to<JsonObject>();
  if (reg) {
    if (users[key].is<JsonObject>()) { apiError(409, "exists", "ชื่อนี้มีคนใช้แล้ว"); return; }
    if (users.as<JsonObject>().size() >= 30) { apiError(400, "full", "บัญชีเต็มแล้ว (30 บัญชี)"); return; }
    JsonObject u = users[key].to<JsonObject>();
    u["n"] = name;
    u["h"] = hashPass(pass);
    String s;
    serializeJson(users, s);
    saveBlob("users", s);
  } else {
    if (!users[key].is<JsonObject>()) { apiError(404, "nouser", "ไม่พบชื่อผู้ใช้นี้"); return; }
    if (hashPass(pass) != String(users[key]["h"] | "")) { apiError(401, "badpass", "รหัสผ่านไม่ถูกต้อง"); return; }
    name = String(users[key]["n"] | name.c_str());
  }
  JsonDocument d;
  d["token"] = newToken(name);
  d["name"] = name;
  apiReply(200, d);
}

String requireUser(JsonDocument &b) {
  String u = tokenUser(b["token"] | "");
  if (!u.length()) apiError(401, "auth", "กรุณาเข้าสู่ระบบใหม่");
  return u;
}

void apiMe() {
  JsonDocument b;
  if (!apiBody(b)) return;
  String u = requireUser(b);
  if (!u.length()) return;
  JsonDocument d;
  d["name"] = u;
  apiReply(200, d);
}

void apiLogout() {
  JsonDocument b;
  if (!apiBody(b)) return;
  dropToken(b["token"] | "");
  JsonDocument d;
  d["ok"] = true;
  apiReply(200, d);
}

void sendScheduleToBoard(const String &data) {
  if (data.length()) Board.println("{\"cmd\":\"schedule\",\"data\":" + data + "}");
}

void apiSchedule() {
  JsonDocument b;
  if (!apiBody(b)) return;
  if (!requireUser(b).length()) return;
  xSemaphoreTake(prefsLock, portMAX_DELAY);
  String data = loadBlob("sched");
  xSemaphoreGive(prefsLock);
  String out = "{\"data\":" + (data.length() ? data : String("null")) + "}";
  http.sendHeader("Cache-Control", "no-store");
  http.send(200, "application/json", out);
}

void apiScheduleSave() {
  JsonDocument b;
  if (!apiBody(b)) return;
  if (!requireUser(b).length()) return;
  String data;
  serializeJson(b["data"], data);
  xSemaphoreTake(prefsLock, portMAX_DELAY);
  saveBlob("sched", data);
  xSemaphoreGive(prefsLock);
  xSemaphoreTake(pendLock, portMAX_DELAY);
  pendBoardSchedule = data;               // loop() ส่งให้บอร์ดหลัก
  pendSchedBroadcast = true;              // และบอกหน้าเว็บอื่นที่เปิดอยู่ให้โหลดตารางใหม่
  xSemaphoreGive(pendLock);
  JsonDocument d;
  d["ok"] = true;
  apiReply(200, d);
}

// บอร์ดหลักแจ้งว่ารับยาแล้ว: บันทึกลงตารางในกล้อง ให้ทุกเครื่องเห็น แม้ตอนนั้นไม่ได้เปิดหน้าเว็บ
void markTakenStored(int floor, int slot, const char *at) {
  if (floor < 1 || slot < 1) return;
  bool changed = false;
  xSemaphoreTake(prefsLock, portMAX_DELAY);
  JsonDocument d;
  if (!deserializeJson(d, loadBlob("sched"))) {
    for (JsonObject f : d["floors"].as<JsonArray>()) {
      if ((f["floor"] | 0) != floor) continue;
      JsonArray sl = f["slots"].as<JsonArray>();
      if (slot <= (int)sl.size()) {
        sl[slot - 1]["taken"] = at;
        String s;
        serializeJson(d, s);
        saveBlob("sched", s);
        changed = true;
      }
      break;
    }
  }
  xSemaphoreGive(prefsLock);
  if (changed) ws.broadcastTXT("{\"type\":\"sched\"}");
}

void apiScan() {
  JsonDocument b;
  if (!apiBody(b)) return;
  if (!requireUser(b).length()) return;
  int n = WiFi.scanNetworks();
  JsonDocument d;
  JsonArray a = d["networks"].to<JsonArray>();
  for (int i = 0; i < n && a.size() < 20; i++) {
    String ss = WiFi.SSID(i);
    if (!ss.length()) continue;
    bool dup = false;
    for (JsonObject o : a) if (ss == String(o["ssid"] | "")) dup = true;
    if (dup) continue;
    JsonObject o = a.add<JsonObject>();
    o["ssid"] = ss;
    o["rssi"] = WiFi.RSSI(i);
    o["lock"] = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
  }
  WiFi.scanDelete();
  apiReply(200, d);
}

void apiWifi() {
  JsonDocument b;
  if (!apiBody(b)) return;
  if (!requireUser(b).length()) return;
  String ss = b["ssid"] | "", pw = b["pass"] | "";
  if (!ss.length()) { apiError(400, "bad", "กรุณาใส่ชื่อ Wi-Fi"); return; }
  wifiChanging = true;
  WiFi.disconnect();
  useDhcp();
  WiFi.begin(ss.c_str(), pw.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(250);
  JsonDocument d;
  bool ok = WiFi.status() == WL_CONNECTED;
  if (ok) applyFixedIp();
  d["ok"] = ok;
  if (ok) {
    staSsid = ss; staPass = pw;
    prefs.putString("ssid", ss);
    prefs.putString("pass", pw);
    d["ip"] = WiFi.localIP().toString();
    d["host"] = String(HOSTNAME) + ".local";
    if (!ntpStarted) { configTzTime(TZ_INFO, NTP1, NTP2); ntpStarted = true; }
    Serial.println("ต่อ Wi-Fi ใหม่ " + ss + " สำเร็จ IP: " + WiFi.localIP().toString());
  } else {
    useDhcp();
    WiFi.begin(staSsid.c_str(), staPass.c_str());   // กลับไปใช้ Wi-Fi เดิม
  }
  lastReconnectMs = millis();
  wifiChanging = false;
  apiReply(200, d);
}

void startHttp() {
  http.on("/", HTTP_GET, []() {
    http.sendHeader("Content-Encoding", "gzip");
    http.sendHeader("Cache-Control", "no-cache");
    http.send_P(200, "text/html; charset=utf-8", (PGM_P)INDEX_HTML_GZ, INDEX_HTML_GZ_LEN);
  });
  http.on("/logo.png", HTTP_GET, []() {
    http.sendHeader("Cache-Control", "max-age=86400");
    http.send_P(200, "image/png", (PGM_P)LOGO_PNG, LOGO_PNG_LEN);
  });
  http.on("/api/info", HTTP_GET, apiInfo);
  http.on("/api/register", HTTP_POST, []() { apiRegisterOrLogin(true); });
  http.on("/api/login", HTTP_POST, []() { apiRegisterOrLogin(false); });
  http.on("/api/me", HTTP_POST, apiMe);
  http.on("/api/logout", HTTP_POST, apiLogout);
  http.on("/api/schedule", HTTP_POST, apiSchedule);
  http.on("/api/schedule/save", HTTP_POST, apiScheduleSave);
  http.on("/api/scan", HTTP_POST, apiScan);
  http.on("/api/wifi", HTTP_POST, apiWifi);
  http.onNotFound([]() { http.send(404, "text/plain", "not found"); });
  http.begin();
  xTaskCreatePinnedToCore([](void *) {
    for (;;) { http.handleClient(); vTaskDelay(2); }
  }, "http", 12288, nullptr, 1, nullptr, 0);
}

// ==========================================
// Wi-Fi
// ==========================================
// ต่อได้แล้ว: ถ้าเป็นฮอตสปอต iPhone ให้ย้ายไปใช้เลขคงที่ (ทำครั้งเดียวต่อการต่อ Wi-Fi)
void applyFixedIp() {
  if (fixedChecked || WiFi.status() != WL_CONNECTED) return;
  fixedChecked = true;
  if (WiFi.gatewayIP() != FIXED_GW || WiFi.localIP() == FIXED_IP) return;
  if (WiFi.config(FIXED_IP, FIXED_GW, FIXED_MASK, FIXED_GW))
    Serial.println("ใช้เลขคงที่ " + FIXED_IP.toString() + " -> เปิดเว็บ http://" + FIXED_IP.toString());
}
void useDhcp() {                          // ก่อนเปลี่ยนไป Wi-Fi อื่น: กลับไปรับเลขอัตโนมัติ
  WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  fixedChecked = false;
}

void startWifi() {
  staSsid = prefs.getString("ssid", WIFI_SSID);
  staPass = prefs.getString("pass", WIFI_PASS);
  WiFi.mode(WIFI_AP_STA);                 // ต่อ Wi-Fi/ฮอตสปอต และเปิด Wi-Fi ของตัวเองพร้อมกัน
  // ลดกำลังส่ง Wi-Fi: กระแสกระชากตอนส่งข้อมูลลดลงมาก กันกล้องรีเซ็ตเพราะไฟตก (ระยะยังพอสำหรับมือถือที่วางใกล้เครื่อง)
  WiFi.setTxPower(WIFI_POWER_11dBm);
  WiFi.setHostname(HOSTNAME);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.begin(staSsid.c_str(), staPass.c_str());
  Serial.print("กำลังต่อ Wi-Fi " + staSsid);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.setSleep(false);
    applyFixedIp();
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
    configTzTime(TZ_INFO, NTP1, NTP2);      // เริ่มดึงเวลาจากอินเทอร์เน็ต
    ntpStarted = true;
  } else {
    Serial.println("ยังต่อ Wi-Fi " + staSsid + " ไม่ได้ (จะลองต่อใหม่เรื่อย ๆ)");
  }
  Serial.println("Wi-Fi ของกล้อง " + String(AP_SSID) + " (รหัส " + AP_PASS + ") -> http://" + WiFi.softAPIP().toString());
  if (MDNS.begin(HOSTNAME)) { MDNS.addService("http", "tcp", 80); MDNS.addService("ws", "tcp", 81); }
}

void bootStep(const char *msg) {   // พิมพ์ทันที (flush) เผื่อบอร์ดค้างในขั้นถัดไป
  Serial.println(msg);
  Serial.flush();
}

void setup() {
  setCpuFrequencyMhz(160);        // ลดความเร็ว CPU จาก 240 MHz: กินไฟน้อยลง ทำงานได้เหมือนเดิม
  Serial.begin(115200);
  delay(1500);                    // รอให้ Serial Monitor พร้อม
  bootStep("\n===== กล้องเครื่องจ่ายยา เริ่มทำงาน =====");
  Serial.printf("PSRAM: %s (%u bytes)  Flash: %u bytes\n", psramFound() ? "พบ" : "ไม่พบ",
                (unsigned)ESP.getPsramSize(), (unsigned)ESP.getFlashChipSize());
  Serial.flush();

  prefs.begin("pill", false);          // บัญชี ตารางเวลา Wi-Fi ที่ตั้งจากเว็บ
  prefsLock = xSemaphoreCreateMutex();
  pendLock = xSemaphoreCreateMutex();

  bootStep("[1/4] เปิด UART ไปบอร์ดหลัก (RX14, TX21)");
  Board.setRxBufferSize(4096);
  Board.begin(115200, SERIAL_8N1, BOARD_RX_PIN, BOARD_TX_PIN);

  // ต่อ Wi-Fi ก่อนเปิดกล้อง ให้ Wi-Fi จองหน่วยความจำก่อน
  bootStep("[2/4] ต่อ Wi-Fi...");
  startWifi();

#if USE_CAMERA
  bootStep("[3/4] เปิดกล้อง...");
  camOk = initCamera();
  bootStep(camOk ? "[3/4] เปิดกล้องสำเร็จ" : "[3/4] เปิดกล้องไม่สำเร็จ (ทำงานต่อโดยไม่มีกล้อง)");
#else
  bootStep("[3/4] ข้ามกล้อง (USE_CAMERA = 0)");
#endif

  bootStep("[4/4] เปิดหน้าเว็บ (พอร์ต 80) และ WebSocket (พอร์ต 81)");
  startHttp();
  ws.begin();
  ws.onEvent(onWs);
  ws.enableHeartbeat(15000, 3000, 2);   // ตัดหน้าเว็บที่ปิดไปแล้ว
  Serial.println("WebSocket พร้อมที่พอร์ต 81");
  if (WiFi.status() == WL_CONNECTED) Serial.println("เปิดเว็บจากมือถือ/คอมที่ต่อ " + staSsid + ": http://" + WiFi.localIP().toString() + " หรือ http://pill.local");
  Serial.println("หรือต่อ Wi-Fi " + String(AP_SSID) + " (รหัส " + AP_PASS + ") แล้วเปิด http://192.168.4.1");
  Serial.println("พิมพ์ help ใน Serial Monitor เพื่อดูคำสั่งทดสอบ");
}

void loop() {
  ws.loop();
  if (pendSchedBroadcast) {               // งานที่ task หน้าเว็บฝากไว้
    xSemaphoreTake(pendLock, portMAX_DELAY);
    String data = pendBoardSchedule;
    pendBoardSchedule = "";
    pendSchedBroadcast = false;
    xSemaphoreGive(pendLock);
    sendScheduleToBoard(data);
    ws.broadcastTXT("{\"type\":\"sched\"}");
  }
  pollBoard();
  pollConsole();

  if (millis() - lastNetMs > 3000) {
    lastNetMs = millis();
    sendNetToBoard();
  }
  // หลุด Wi-Fi/ฮอตสปอต: ลองต่อใหม่ทุก 15 วินาที (Wi-Fi ของกล้องเองยังเปิดอยู่)
  if (!wifiChanging && WiFi.status() != WL_CONNECTED && millis() - lastReconnectMs > 15000) {
    lastReconnectMs = millis();
    WiFi.begin(staSsid.c_str(), staPass.c_str());
  }
  applyFixedIp();                           // ต่อฮอตสปอตได้ทีหลัง: ใช้เลขคงที่
  if (!ntpStarted && WiFi.status() == WL_CONNECTED) {   // ต่อได้ทีหลัง: เริ่มดึงเวลา
    configTzTime(TZ_INFO, NTP1, NTP2);
    ntpStarted = true;
  }

  // ส่งเวลาให้บอร์ดหลัก: ครั้งแรกทันทีที่ได้เวลา (ลองทุก 2 วินาที) จากนั้นทุก 10 นาที
  if (ntpStarted) {
    uint32_t wait = timeSentOnce ? TIME_SYNC_MS : 2000;
    uint32_t since = timeSentOnce ? millis() - lastTimeSentMs : millis() - lastTimeTryMs;
    if (since >= wait) {
      lastTimeTryMs = millis();
      if (sendTimeToBoard()) {
        if (!timeSentOnce) Serial.println("ได้เวลาจากอินเทอร์เน็ตแล้ว ส่งให้บอร์ดหลัก");
        timeSentOnce = true;
        lastTimeSentMs = millis();
      }
    }
  }
}
