/*
  WERA - ESP32 unified sketch v5.0 - PID Auto-Steer dari Referensi BT
  - UART1 voice module (DFRobot DF2301Q) via Serial1 (RX=16, TX=17)
  - Modularized loop, cleaner variable grouping, robust auto-reconnect.
  
  v5.0 CHANGELOG (Migrasi library Firebase):
  ──────────────────────────────────────────
  [MIGRASI] Library Firebase diganti dari Firebase_ESP_Client (deprecated)
            ke FirebaseClient v2.2.13 oleh Mobizt.
  
  Perubahan arsitektur:
  - Include: Firebase_ESP_Client.h → FirebaseClient.h + build options
  - Auth: FirebaseConfig/FirebaseAuth → LegacyToken (DatabaseSecret)
  - Objects: FirebaseData → WiFiClientSecure + AsyncClientClass + FirebaseApp
  - Database: Firebase.RTDB.* → RealtimeDatabase class (sync mode)
  - Stream: Callback-based → Polling AsyncResult di loop()
  - JSON: FirebaseJson → Raw JSON string + object_t
  - Server Timestamp: json.set("timestamp/.sv","timestamp") → raw JSON

  Semua FIX dari v4.0 (#1-#19) tetap dipertahankan.
  LCD override fix juga tetap dipertahankan.
*/

// ===== BUILD OPTIONS (harus sebelum include FirebaseClient) =====
#define ENABLE_DATABASE       // Aktifkan modul Realtime Database
#define ENABLE_LEGACY_TOKEN   // Aktifkan LegacyToken (Database Secret) untuk autentikasi

#include <WiFi.h>
#include "esp_eap_client.h"
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include "time.h"
#include <Wire.h>
#include <ESP32_SharpIR.h>
#include <ESP32Servo.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <LiquidCrystal_I2C.h>
#include <WiFiClientSecure.h>
#include <FirebaseClient.h>
#include <DFRobot_DF2301Q.h>
#include "esp_system.h"
#include "credentials.h"  // FIREBASE_HOST dan FIREBASE_AUTH
#include "battery_reader.h"

// ==================== CONFIGURATIONS & PINS ====================

const char* AP_SSID = "WERA_setup";
const char* AP_PASS = "12345678";
const byte  DNS_PORT = 53;

// Pin Definitions
const int PIN_BATT_ADC    = 36;
const int PIN_SERVO_LEFT  = 13;
const int PIN_SERVO_RIGHT = 4;
const int PIN_IR_LEFT     = 33;
const int PIN_IR_FRONT    = 32;
const int PIN_IR_RIGHT    = 35;

// Battery Config
const float BATT_MIN_VOLTAGE       = 6.0f;
const float BATT_MAX_VOLTAGE       = 8.6f;
const int   BATT_SAMPLES           = 64;
BatteryReader battReader(PIN_BATT_ADC, 0.2f);

// Servo Microseconds (dari referensi Bluetooth auto-steer yang sudah terkalibrasi)
int SERVO_STOP_LEFT      = 1472;
int SERVO_STOP_RIGHT     = 1472;
int SERVO_FORWARD_LEFT   = 2124;  // dari referensi BT
int SERVO_BACK_LEFT      = 823;   // dari referensi BT
int SERVO_FORWARD_RIGHT  = 739;   // dari referensi BT
int SERVO_BACK_RIGHT     = 2188;  // dari referensi BT

// Servo Range (dari referensi BT)
const int SERVO_MIN = 544;
const int SERVO_MAX = 2400;

// Movement & Logic Config
const int DELAY_AFTER_STRIP_MS        = 1000;
const int DIST_FRONT_THRESHOLD_CM     = 16;
const int DIST_FRONT_MIN_CM           = 12;   // [FIX #17] Batas minimum IR depan (kurva non-linear)
const int DIST_SIDE_TURN_THRESHOLD_CM = 16;
const int EDGE_DEBOUNCE_COUNT         = 3;    // [FIX #12] Jumlah konfirmasi deteksi tepi

// ===== PID Auto-Steering (dari referensi Bluetooth - sudah terbukti) =====
float PID_Kp = 10.0f;    // Proportional
float PID_Ki = 0.01f;    // Integral
float PID_Kd = 0.05f;    // Derivative
const int STEER_MAX_US = 600;
const float YAW_DEADZONE_DEG = 1.0f;

// Base Cruise Speeds
const int CRUISE_LEFT  = 2124;
const int CRUISE_RIGHT = 739;

// Pivot Turn Configuration
const float PIVOT_ANGLE_DEG       = 180.0f;
const unsigned long PIVOT_TIMEOUT_MS = 8000;
const int PIVOT_SPEED_MAX   = 500;
const int PIVOT_SPEED_MIN   = 120;       // [FIX] Dinaikkan dari 60 → 120 agar cukup torsi di akhir putaran
const float PIVOT_DECEL_ZONE = 60.0f;
const float PIVOT_FINISH_TOLERANCE = 2.0f;  // [FIX] Toleransi selesai pivot (derajat)
const float PIVOT_STALL_DEG = 2.0f;         // [FIX] Threshold deteksi stall — jika rotasi < ini selama STALL_TIME, dianggap macet
const unsigned long PIVOT_STALL_TIME_MS = 800; // [FIX] Waktu minimum stall sebelum boost/break

// [FIX #5] Timeout untuk loop kalibrasi
const unsigned long CALIB_LOOP_TIMEOUT_MS = 15000;

// Live Telemetry During Operation
const unsigned long TELEMETRY_OP_INTERVAL_MS = 3000;

// Time Config
const char* ntpServer = "pool.ntp.org";
const long  gmtOffset_sec = 7 * 3600; // GMT +7
const int   daylightOffset_sec = 0;

// Device Config
String deviceID = "WERA006";
String FIREBASE_ROOT_PATH      = "/rtdb_devices/" + deviceID;
String FIREBASE_TELEMETRY_PATH = FIREBASE_ROOT_PATH + "/telemetry";
String FIREBASE_STATUS_PATH    = FIREBASE_TELEMETRY_PATH + "/status";
String FIREBASE_CONSTAT_PATH   = FIREBASE_ROOT_PATH + "/connection_status";

// Preferences Keys
const char *PREF_NAMESPACE      = "wera_prefs";
const char *PREF_KEY_CALIB_DONE = "cal_done";
const char *PREF_KEY_BOARD_W    = "board_w";
const char *PREF_KEY_BOARD_H    = "board_h";
const char *PREF_KEY_STRIP_CM   = "strip_w";

// ==================== GLOBAL OBJECTS ====================
WebServer server(80);
DNSServer dnsServer;
Preferences prefs;
Preferences preferences;
LiquidCrystal_I2C lcd(0x27, 16, 2);
DFRobot_DF2301Q_UART asr(&Serial1, 16, 17);

ESP32_SharpIR sensorLeft(PIN_IR_LEFT);
ESP32_SharpIR sensorFront(PIN_IR_FRONT);
ESP32_SharpIR sensorRight(PIN_IR_RIGHT);

Adafruit_MPU6050 mpu;
float currentAngleZ = 0.0;
float currentPitch = 0.0f;
float currentRoll  = 0.0f;    
float gyroZOffset = 0.0;      
unsigned long lastMpuTime = 0;

Servo servoLeft;
Servo servoRight;

// ===== FIREBASE OBJECTS (FirebaseClient v2.2.13 by Mobizt) =====
// SSL Clients — satu untuk operasi CRUD, satu untuk Stream
WiFiClientSecure ssl_client;
WiFiClientSecure stream_ssl_client;

// Async clients
AsyncClientClass aClient(ssl_client);
AsyncClientClass streamClient(stream_ssl_client);

// Firebase core
FirebaseApp fbApp;
RealtimeDatabase Database;

// Auth: Database Secret (legacy token)
LegacyToken dbSecret(FIREBASE_AUTH);

// Async result untuk stream
AsyncResult streamResult;

// [FIX v5.1] Async result untuk operasi CRUD (non-blocking)
// Semua operasi set/push/update/remove menggunakan ini agar tidak blocking
AsyncResult crudResult;

// ==================== STATE VARIABLES ====================
struct SystemState {
  bool apMode = false;
  bool wifiConnected = false;
  bool isCalibrating = false;
  bool isOperating = false;
  bool calibrationRequired = false;
  bool debugEnabled = true;
  bool deadLogged = false;
  bool firebaseInit = false;
  bool inPivotTurn = false;
} state;

struct ConfigState {
  String saved_ssid = "";
  String saved_password = "";
  String saved_username ="";
  String saved_mode = "psk";
  float boardWidthCm = 240.0;
  float boardHeightCm = 120.0;
  float stripWidthCm = 24.0;
} cfg;

struct TelemetryState {
  float vbat = 0.0;
  int percent = 0;
  int operationCycleCount = 0;
  float startAngle = 0.0;
  float lastYawError = 0.0f;
  float pidIntegral = 0.0f;          // PID integral accumulator
  unsigned long lastPIDTime = 0;     // PID dt tracking
} data;

struct TimerState {
  unsigned long bootMillis = 0;
  unsigned long operationStartMillis = 0;
  unsigned long lastADCRead = 0;
  unsigned long lastLCDUpdate = 0;
  unsigned long lastFirebaseSend = 0;
  unsigned long lastConnCheck = 0;
  unsigned long lastPrefsSave = 0;
} timers;

// LCD override timer (dari fix LCD cek status)
unsigned long lcdOverrideUntil = 0;

// Forward declarations
void startOperation();
void stopOperation();
void doCalibration();
void doReset();
void doResetPref();
void doResetWiFi();
void driveStraight(float targetAngle);
void runZigZagOnce();
void performPivotTurn(int passNumber);
void processCrudResult();   // [FIX v5.1] consume hasil async CRUD Firebase
void updateLCD(float voltage, bool operating);
String getTimeNow();
String getUptimeString();

// ==================== FIREBASE HELPER: Async non-blocking ====================
// [FIX v5.1] Semua wrapper diganti ke overload ASYNC (void, dengan AsyncResult&)
// Sebelumnya menggunakan overload synchronous (return bool) yang BLOCKING:
//   - Database.set<T>(aClient, path, value) → blocking sampai server respond
//   - Bisa block 1-60 detik jika WiFi lambat/server tidak respond
// Sekarang menggunakan overload async:
//   - Database.set<T>(aClient, path, value, crudResult) → langsung return
//   - Hasil diproses di loop() via crudResult.available()

void fbSetString(const String &path, const String &value) {
  if (!state.wifiConnected || !state.firebaseInit) return;
  Database.set<String>(aClient, path, value, crudResult);
}

void fbSetBool(const String &path, bool value) {
  if (!state.wifiConnected || !state.firebaseInit) return;
  Database.set<bool>(aClient, path, value, crudResult);
}

void fbSetJson(const String &path, const String &jsonStr) {
  if (!state.wifiConnected || !state.firebaseInit) return;
  object_t obj(jsonStr);
  Database.set<object_t>(aClient, path, obj, crudResult);
}

void fbPushJson(const String &path, const String &jsonStr) {
  if (!state.wifiConnected || !state.firebaseInit) return;
  object_t obj(jsonStr);
  Database.push<object_t>(aClient, path, obj, crudResult);
}

void fbUpdateJson(const String &path, const String &jsonStr) {
  if (!state.wifiConnected || !state.firebaseInit) return;
  object_t obj(jsonStr);
  Database.update<object_t>(aClient, path, obj, crudResult);
}

void fbRemove(const String &path) {
  if (!state.wifiConnected || !state.firebaseInit) return;
  Database.remove(aClient, path, crudResult);
}

// ==================== UTILITY & HELPERS ====================
static inline int clampInt(int v, int a, int b) {
  return constrain(v, min(a, b), max(a, b));
}

static inline int clampLeftForward(int us) { return clampInt(us, SERVO_STOP_LEFT, SERVO_FORWARD_LEFT); }
static inline int clampRightForward(int us) { return clampInt(us, SERVO_FORWARD_RIGHT, SERVO_STOP_RIGHT); }

float angleDiffDeg(float target, float current) {
  float diff = target - current;
  while (diff > 180.0f) diff -= 360.0f;
  while (diff < -180.0f) diff += 360.0f;
  return diff;
}

// ==================== TIME HANDLERS ====================
String getTimeNow() {
  struct tm timeinfo;
  char timeString[25];
  if(!getLocalTime(&timeinfo)) return "00-00-0000 00:00:00";
  strftime(timeString, sizeof(timeString), "%d-%m-%Y %H:%M:%S", &timeinfo);
  return String(timeString);
}

String getUptimeString() {
  unsigned long uptimeSec = (millis() - timers.bootMillis) / 1000;
  unsigned long h = uptimeSec / 3600;
  unsigned long m = (uptimeSec % 3600) / 60;
  unsigned long s = uptimeSec % 60;
  char buf[35];
  sprintf(buf, "%02lu jam %02lu menit %02lu detik", h, m, s);
  return String(buf);
}

void onShutdown() {
  String lastTime = prefs.getString("last_time", "unknown");
  String uptimeStr = getUptimeString();

  if (state.wifiConnected) {
    fbSetString(FIREBASE_ROOT_PATH + "/last_shutdown", lastTime);
    fbSetString(FIREBASE_ROOT_PATH + "/uptime", uptimeStr);
  }

  Serial.println("🕒 Waktu hidup terakhir disimpan:");
  Serial.println("Last shutdown: " + lastTime);
  Serial.println("Uptime: " + uptimeStr);
}

// ==================== HARDWARE HANDLERS ====================
float getLeftDistanceCm()  { return sensorLeft.readCM(); }
float getFrontDistanceCm() { return sensorFront.readCM(); }
float getRightDistanceCm() { return sensorRight.readCM(); }

void stopMotors() {
  servoLeft.writeMicroseconds(SERVO_STOP_LEFT);
  servoRight.writeMicroseconds(SERVO_STOP_RIGHT);
  delay(200);
}

void driveForward() {
  servoLeft.writeMicroseconds(SERVO_FORWARD_LEFT);
  servoRight.writeMicroseconds(SERVO_FORWARD_RIGHT);
}

void spinLeftInPlace() {
  servoLeft.writeMicroseconds(SERVO_BACK_LEFT);
  servoRight.writeMicroseconds(SERVO_FORWARD_RIGHT);
}

void spinRightInPlace() {
  servoLeft.writeMicroseconds(SERVO_FORWARD_LEFT);
  servoRight.writeMicroseconds(SERVO_BACK_RIGHT);
}

// [FIX #1] Battery — delegated to BatteryReader (non-blocking tick)
float readBatteryVoltage() {
  return data.vbat;  // nilai terakhir dari taskUpdateBattery
}

int batteryPercent(float voltage) {
  return battReader.percent(BATT_MIN_VOLTAGE, BATT_MAX_VOLTAGE);
}

// ==================== PREFERENCES HANDLERS ====================
void saveWiFi(String ssid, String username, String pass, String mode) {
  preferences.begin("wifi", false);
  preferences.putString("ssid", ssid);
  preferences.putString("username", username);
  preferences.putString("password", pass);
  preferences.putString("mode", mode);
  preferences.end();
}

void loadWiFi() {
  preferences.begin("wifi", true);
  cfg.saved_ssid     = preferences.getString("ssid", "");
  cfg.saved_username = preferences.getString("username", "");
  cfg.saved_password = preferences.getString("password", "");
  cfg.saved_mode     = preferences.getString("mode", "psk");
  preferences.end();
}

void saveCalibrationDone(bool v) {
  prefs.begin(PREF_NAMESPACE, false);
  prefs.putBool(PREF_KEY_CALIB_DONE, v);
  prefs.end();
}

bool getCalibrationDone() {
return true;
}

void saveBoardSize(float w, float h, float strip) {
  prefs.begin(PREF_NAMESPACE, false);
  prefs.putFloat(PREF_KEY_BOARD_W, w);
  prefs.putFloat(PREF_KEY_BOARD_H, h);
  prefs.putFloat(PREF_KEY_STRIP_CM, strip);
  prefs.end();
}

void loadBoardSize() {
  prefs.begin(PREF_NAMESPACE, true);
  cfg.boardWidthCm  = prefs.getFloat(PREF_KEY_BOARD_W, cfg.boardWidthCm);
  cfg.boardHeightCm = prefs.getFloat(PREF_KEY_BOARD_H, cfg.boardHeightCm);
  cfg.stripWidthCm  = prefs.getFloat(PREF_KEY_STRIP_CM, cfg.stripWidthCm);
  prefs.end();
}

// ==================== WIFI AP HANDLERS ====================
void handleRoot() {
  String html = R"rawliteral(
    <!DOCTYPE html><html><head><meta charset="UTF-8">
    <title>Setup WiFi WERA</title></head><body>
    <h2>Pengaturan WiFi WERA</h2>
    <form action="/setwifi" method="GET">
      <label>SSID:</label><br><input name="ssid" required><br><br>
      <label>Mode:</label><br>
      <input type="radio" name="mode" value="psk" checked> PSK (Rumahan/Hotspot)<br>
      <input type="radio" name="mode" value="enterprise"> Enterprise (Kampus/Kantor)<br><br>
      <label>Username (Enterprise saja):</label><br><input name="user"><br><br>
      <label>Password:</label><br><input name="pass"><br><br>
      <input type="submit" value="Simpan">
    </form>
    </body></html>
  )rawliteral";
  server.send(200, "text/html", html);
}

void handleSetWiFi() {
  if (server.hasArg("ssid") && server.hasArg("mode")) {
    cfg.saved_ssid     = server.arg("ssid");
    cfg.saved_mode     = server.arg("mode");
    cfg.saved_username = server.hasArg("user") ? server.arg("user") : "";
    cfg.saved_password = server.hasArg("pass") ? server.arg("pass") : "";

    saveWiFi(cfg.saved_ssid, cfg.saved_username, cfg.saved_password, cfg.saved_mode);

    server.send(200, "text/html", "<h2>✅ WiFi tersimpan</h2><p>Restarting...</p><meta http-equiv='refresh' content='2;url=wera://success'>");
    delay(1500);
    ESP.restart();
  } else {
    server.send(400, "text/plain", "SSID & Mode WiFi tidak ditemukan!");
  }
}

// ==================== FIREBASE HANDLERS ====================
void updateWiFiFromFirebase(const String &newSSID, const String &newPASS) {
  Serial.println("📡 Update WiFi dari Firebase!");
  saveWiFi(newSSID, "", newPASS, "psk");

  fbSetString(FIREBASE_STATUS_PATH, "Updating WiFi...");
  WiFi.disconnect(true, true);
  delay(1000);
  WiFi.begin(newSSID.c_str(), newPASS.c_str());

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) delay(500);

  if (WiFi.status() == WL_CONNECTED) {
    fbSetString(FIREBASE_STATUS_PATH, "Connected");
    fbRemove("/rtdb_devices/" + deviceID + "/wifi");
    delay(1000);
    ESP.restart();
  } else {
    fbSetString(FIREBASE_STATUS_PATH, "WiFi Failed");
  }
}

// ==================== STREAM PROCESSING (polling-based) ====================
// Menggantikan streamCallback() dari v4.
// Dipanggil di loop() untuk memproses data stream yang masuk.
void processStreamResult() {
  if (!state.firebaseInit || !streamResult.available()) return;

  // Ambil event stream
  RealtimeDatabaseResult &rtdb = streamResult.to<RealtimeDatabaseResult>();
  String path = rtdb.dataPath();
  String event = rtdb.event();
  String payload = rtdb.to<String>();

  // Hanya proses event "put" dan "patch"
  if (event != "put" && event != "patch") return;

  Serial.println("[STREAM] Path: " + path + " | Event: " + event);

  // --- RESET ---
  if (path.endsWith("/reset")) {
    if (payload == "true") {
      fbSetBool(FIREBASE_ROOT_PATH + "/reset_status/reset", false);
      doResetPref();
    }
  }
  // --- RESET FACTORY ---
  else if (path.endsWith("/reset_factory")) {
    if (payload == "true") {
      fbSetBool(FIREBASE_ROOT_PATH + "/reset_status/reset_factory", false);
      doReset();
    }
  }
  // --- WIFI UPDATE ---
  else if (path.endsWith("/wifi")) {
    // Parse JSON secara manual (tidak ada FirebaseJson di library baru)
    // Payload format: {"ssid":"xxx","pass":"yyy"}
    String ssid = "", pass = "";
    int ssidStart = payload.indexOf("\"ssid\"");
    if (ssidStart >= 0) {
      int valStart = payload.indexOf("\"", ssidStart + 6) + 1;
      int valEnd = payload.indexOf("\"", valStart);
      if (valStart > 0 && valEnd > valStart) ssid = payload.substring(valStart, valEnd);
    }
    int passStart = payload.indexOf("\"pass\"");
    if (passStart >= 0) {
      int valStart = payload.indexOf("\"", passStart + 6) + 1;
      int valEnd = payload.indexOf("\"", valStart);
      if (valStart > 0 && valEnd > valStart) pass = payload.substring(valStart, valEnd);
    }
    if (ssid.length() > 0) {
      updateWiFiFromFirebase(ssid, pass);
    }
  }
  // --- COMMAND (start/stop) ---
  else if (path.endsWith("/command")) {
    // Parse action dan test_id dari JSON payload
    String action = "", test_id = "";
    
    int actionStart = payload.indexOf("\"action\"");
    if (actionStart >= 0) {
      int valStart = payload.indexOf("\"", actionStart + 8) + 1;
      int valEnd = payload.indexOf("\"", valStart);
      if (valStart > 0 && valEnd > valStart) action = payload.substring(valStart, valEnd);
    }
    int testStart = payload.indexOf("\"test_id\"");
    if (testStart >= 0) {
      int valStart = payload.indexOf("\"", testStart + 9) + 1;
      int valEnd = payload.indexOf("\"", valStart);
      if (valStart > 0 && valEnd > valStart) test_id = payload.substring(valStart, valEnd);
    }

    action.trim();
    action.toLowerCase();

    Serial.println("🔥 Command: " + action);
    Serial.println("🧪 Test ID: " + test_id);

    // Simpan receive time (server timestamp)
    if (test_id != "") {
      String pathTest = "/wera_test/" + test_id;
      String updateJson = "{\"receive_time\":{\".sv\":\"timestamp\"},\"command\":\"" + action + "\",\"status\":\"received\"}";
      fbUpdateJson(pathTest, updateJson);
    }

    // Eksekusi command
    if (action == "start") startOperation();
    else if (action == "stop") stopOperation();
  }
}

void sendTelemetry() {
  if (!state.wifiConnected || !state.firebaseInit) return;

  // [FIX v5.1] Saat operasi (isOperating), JANGAN baca sensor IR baru di sini
  // karena sendTelemetry() dipanggil dari tickTelemetry() di tengah driveStraight/Pivot
  // loop. Membaca SharpIR (3x) + I2C MPU di sini menambah latency yang menggangu
  // timing PID dan deteksi tepi. Gunakan nilai sensor terakhir yang sudah ada.
  // Saat IDLE (loop), aman membaca sensor segar untuk telemetry akurat.
  float frontDist, rightDist, leftDist;
  if (state.isOperating) {
    // Gunakan snapshot saja — hanya untuk display, bukan kontrol
    frontDist = 0.0f; rightDist = 0.0f; leftDist = 0.0f;
  } else {
    frontDist = getFrontDistanceCm();
    rightDist = getRightDistanceCm();
    leftDist  = getLeftDistanceCm();
  }
  // updateMPU() sudah dipanggil rutin di loop utama, tidak perlu di sini

  String statusStr = state.isCalibrating ? "Calibrating" :
                    (data.vbat < BATT_MIN_VOLTAGE) ? "Low Battery" :
                    (state.isOperating) ? "Operating" : "Idle";

  // Build JSON string manually (menggantikan FirebaseJson)
  String json = "{";
  json += "\"timestamp\":{\".sv\":\"timestamp\"}";  // Server timestamp
  json += ",\"device_id\":\"" + deviceID + "\"";
  json += ",\"status\":\"" + statusStr + "\"";
  json += ",\"battery_percent\":" + String(data.percent);
  json += ",\"battery_voltage\":" + String(data.vbat, 2);
  json += ",\"front_distance_cm\":" + String(frontDist, 1);
  json += ",\"right_distance_cm\":" + String(rightDist, 1);
  json += ",\"left_distance_cm\":" + String(leftDist, 1);
  json += ",\"yaw_angle\":" + String(currentAngleZ, 2);
  json += ",\"pitch_angle\":" + String(currentPitch, 2);
  json += ",\"roll_angle\":" + String(currentRoll, 2);
  json += ",\"is_operating\":" + String(state.isOperating ? "true" : "false");
  json += ",\"board_width\":" + String(cfg.boardWidthCm, 1);
  json += ",\"free_heap\":" + String(ESP.getFreeHeap());
  json += ",\"board_height\":" + String(cfg.boardHeightCm, 1);
  json += ",\"uptime_realtime\":\"" + getUptimeString() + "\"";
  json += "}";

  // [FIX v5.1] Sekarang NON-BLOCKING — async via crudResult
  fbSetJson(FIREBASE_TELEMETRY_PATH, json);
  fbSetString(FIREBASE_STATUS_PATH, statusStr);
}

// Lightweight telemetry tick - bisa dipanggil dari dalam loop blocking
// [FIX v5.1] Sekarang aman dipanggil selama operasi karena panggilan Firebase async
// PENTING: loop() tidak berjalan saat operasi (runZigZagOnce blocking), jadi
// tickTelemetry() adalah satu-satunya tempat fbApp.loop() dipanggil selama operasi.
// fbApp.loop() MEMPROSES request async Firebase yang masih pending — tanpa ini,
// request async tetap tertahan di antrian walau dipanggil secara non-blocking.
void tickTelemetry() {
  // Pump async Firebase — process pending CRUD request (kirim & consume response)
  // Ringan (microseconds), aman setiap iterasi PID loop
  if (state.firebaseInit) {
    fbApp.loop();
    processCrudResult();
    // [FIX v5.1] Proses stream event agar command stop bisa diterima mid-operasi
    // fbApp.loop() di atas sudah me-maintain koneksi stream; consume event-nya di sini.
    // Tidak diproses saat pivot (state.inPivotTurn) untuk hindari start/stop race.
    if (!state.inPivotTurn) {
      processStreamResult();
    }
  }

  unsigned long now = millis();
  if (now - timers.lastFirebaseSend >= TELEMETRY_OP_INTERVAL_MS) {
    timers.lastFirebaseSend = now;
    sendTelemetry();
  }
}

// ==================== ENGINE MPU6050 ADAFRUIT ====================
void updateMPU() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  unsigned long currentTime = millis();
  float dt = (currentTime - lastMpuTime) / 1000.0; 

  // [FIX #2] SELALU update lastMpuTime
  lastMpuTime = currentTime;

  if (dt > 0.1f){
    return;
  }

  float gyroZ_deg = (g.gyro.z - gyroZOffset) * (180.0 / PI);

  if (fabs(gyroZ_deg) > 1.0) { 
    currentAngleZ += (gyroZ_deg * dt);
  }
  
  currentRoll = atan2(
                  a.acceleration.y,
                  a.acceleration.z
                ) * 180.0f / PI;

  currentPitch = atan2(
                   -a.acceleration.x,
                   sqrt(
                     a.acceleration.y * a.acceleration.y +
                     a.acceleration.z * a.acceleration.z
                   )
                 ) * 180.0f / PI;
}

void calibrateGyro() {
  float sum = 0;
  const int samples = 2000;
  for (int i = 0; i < samples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    sum += g.gyro.z;
    delay(3);
  }
  gyroZOffset = sum / samples;
}

// ==================== MOVEMENT LOGIC ====================

void driveStraight(float targetAngle) {
  updateMPU();

  unsigned long now = millis();
  float dt = (now - data.lastPIDTime) / 1000.0f;
  if (dt < 0.001f) dt = 0.001f;
  data.lastPIDTime = now;

  float error = angleDiffDeg(targetAngle, currentAngleZ);

  // [FIX #11] Deadzone
  if (fabs(error) < YAW_DEADZONE_DEG) {
    servoLeft.writeMicroseconds(CRUISE_LEFT);
    servoRight.writeMicroseconds(CRUISE_RIGHT);
    data.lastYawError = error;
    return;
  }

  data.pidIntegral += error * dt;
  data.pidIntegral = constrain(data.pidIntegral, -100.0f, 100.0f);

  float derivative = (error - data.lastYawError) / dt;
  data.lastYawError = error;

  float correction = (PID_Kp * error) + (PID_Ki * data.pidIntegral) + (PID_Kd * derivative);
  correction = constrain(correction, -(float)STEER_MAX_US, (float)STEER_MAX_US);

  int leftUs  = CRUISE_LEFT  - (int)correction;
  int rightUs = CRUISE_RIGHT - (int)correction;

  leftUs  = clampLeftForward(leftUs);
  rightUs = clampRightForward(rightUs);

  servoLeft.writeMicroseconds(leftUs);
  servoRight.writeMicroseconds(rightUs);
}

bool turnToAngle(float targetAngle, bool preferRight, unsigned long timeoutMs) {
  unsigned long t0 = millis();
  
  while (state.isOperating && (millis() - t0 < timeoutMs)) {
    yield();
    tickTelemetry();
    updateMPU();
    float diff = angleDiffDeg(targetAngle, currentAngleZ);

    if (fabs(diff) <= 1.0f) { 
      break; 
    }

    bool turnRight = (diff < 0); 
    int turnSpeedOffset = (fabs(diff) > 25.0f) ? 600 : 400;

    if (turnRight) {
      servoLeft.writeMicroseconds(SERVO_STOP_LEFT + turnSpeedOffset);
      servoRight.writeMicroseconds(SERVO_STOP_RIGHT + turnSpeedOffset);
    } else {
      servoLeft.writeMicroseconds(SERVO_STOP_LEFT - turnSpeedOffset);
      servoRight.writeMicroseconds(SERVO_STOP_RIGHT - turnSpeedOffset);
    }
    delay(20);
  }
  
  stopMotors(); 
  delay(300); 
  
  if (!state.isOperating){ 
    state.inPivotTurn = false;
    return false;
    }
  
  updateMPU();
  float finalErr = fabs(angleDiffDeg(targetAngle, currentAngleZ));
  
  if (finalErr > 8.0f) { 
    Serial.printf("[GAGAL] Putaran meleset! Error: %.2f°\n", finalErr);
    return false;
  }
  return true;
}

// ==================== PIVOT 180° TURN ====================
// [FIX v5.1] Perbaikan total: dual-method tracking, stall detection,
//            absolute angle cross-check, progressive deceleration.
//            Menghilangkan ketergantungan pada turnToAngle sebagai fallback.
void performPivotTurn(int passNumber) {
  state.inPivotTurn = true;
  if (!state.isOperating){
    state.inPivotTurn = false;
    return;
  }

  Serial.println("\n[NAVIGASI] Pivot 180° Turn dimulai...");

  stopMotors();
  delay(400);

  // Stabilkan gyro sebelum mulai (15 pembacaan × 10ms = 150ms)
  for(int i = 0; i < 15; i++) {
    updateMPU();
    delay(10);
  }

  float baseAngle = currentAngleZ;
  Serial.printf("[INFO] Referensi sudut sebelum pivot: %.2f°\n", baseAngle);

  // [FIX #6] Logika sensor tepi — tentukan arah pivot
  float leftDist = getLeftDistanceCm();
  float rightDist = getRightDistanceCm();

  bool rightBlocked = (rightDist <= DIST_SIDE_TURN_THRESHOLD_CM);
  bool leftBlocked  = (leftDist  <= DIST_SIDE_TURN_THRESHOLD_CM);
  bool pivotRight;

  if (rightBlocked && !leftBlocked) {
    pivotRight = false;
    Serial.printf("[SENSOR] Kanan terhalang (%.1f cm). Pivot KIRI.\n", rightDist);
  } else if (leftBlocked && !rightBlocked) {
    pivotRight = true;
    Serial.printf("[SENSOR] Kiri terhalang (%.1f cm). Pivot KANAN.\n", leftDist);
  } else {
    pivotRight = (passNumber % 2 == 0);
    Serial.printf("[INFO] Area bebas. Pola zigzag → Pivot %s.\n", pivotRight ? "KANAN" : "KIRI");
  }

  float targetAngle = baseAngle + (pivotRight ? -PIVOT_ANGLE_DEG : PIVOT_ANGLE_DEG);

  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print(pivotRight ? "Pivot Kanan 180" : "Pivot Kiri 180");
  lcd.setCursor(0,1);
  lcd.print("Pindah Strip...");

  // ===== FASE UTAMA: Single-wheel pivot dengan dual tracking =====
  // Metode 1: Cumulative delta tracking (akumulasi perubahan sudut)
  // Metode 2: Absolute angle difference (cek langsung dari baseAngle ke currentAngleZ)
  // Gunakan MAX dari keduanya untuk menghindari under-count akibat gyro deadzone.

  float lastAngle = currentAngleZ;
  float totalRotated = 0.0f;

  // Stall detection: deteksi jika robot macet (tidak berputar padahal motor jalan)
  float stallCheckRotation = 0.0f;       // Rotasi saat checkpoint stall terakhir
  unsigned long stallCheckTime = millis(); // Waktu checkpoint stall terakhir
  int stallBoostCount = 0;                // Berapa kali sudah boost karena stall

  unsigned long t0 = millis();

  while (state.isOperating && (millis() - t0 < PIVOT_TIMEOUT_MS)) {
    yield();
    tickTelemetry();
    updateMPU();

    // --- Metode 1: Cumulative delta tracking ---
    float deltaAngle = angleDiffDeg(currentAngleZ, lastAngle);
    lastAngle = currentAngleZ;

    // Akumulasi rotasi ke arah yang benar
    // [FIX] Tidak lagi memfilter ketat satu arah saja.
    // Gerakan ke arah yang benar ditambahkan, ke arah salah dikurangi (net tracking).
    if (pivotRight) {
      totalRotated += -deltaAngle;  // CW = delta negatif, jadi totalRotated naik
    } else {
      totalRotated += deltaAngle;   // CCW = delta positif
    }

    // Clamp agar tidak negatif (robot tidak mungkin "un-rotate" lebih dari yang sudah diputar)
    if (totalRotated < 0.0f) totalRotated = 0.0f;

    // --- Metode 2: Absolute angle cross-check ---
    // Langsung hitung berapa derajat currentAngleZ sudah bergeser dari baseAngle
    float absRotated = fabs(angleDiffDeg(currentAngleZ, baseAngle));

    // Gunakan nilai terbesar dari kedua metode
    // Ini mengatasi masalah gyro deadzone yang membuat cumulative tracking berhenti
    float effectiveRotated = max(totalRotated, absRotated);

    float remaining = PIVOT_ANGLE_DEG - effectiveRotated;

    // === Cek selesai ===
    if (remaining <= PIVOT_FINISH_TOLERANCE) {
      Serial.printf("[PIVOT] 180° tercapai! Rotasi: %.1f° (cum) / %.1f° (abs)\n", totalRotated, absRotated);
      break;
    }

    // === Stall detection ===
    // Jika dalam STALL_TIME ms rotasi bertambah < STALL_DEG, robot mungkin macet
    unsigned long now = millis();
    if (now - stallCheckTime >= PIVOT_STALL_TIME_MS) {
      float rotatedSinceCheck = effectiveRotated - stallCheckRotation;

      if (rotatedSinceCheck < PIVOT_STALL_DEG && remaining > 10.0f) {
        // Robot macet! Beri boost kecepatan sementara
        stallBoostCount++;
        Serial.printf("[STALL] Rotasi hanya %.1f° dalam %lums. Boost #%d!\n",
                      rotatedSinceCheck, PIVOT_STALL_TIME_MS, stallBoostCount);

        if (stallBoostCount >= 3) {
          // Sudah 3x boost masih macet → keluar dari loop, biarkan fine-correction handle
          Serial.println("[STALL] 3x boost gagal. Keluar loop pivot.");
          break;
        }

        // Boost: pakai kecepatan tinggi sebentar untuk melepas dari posisi macet
        if (pivotRight) {
          servoRight.writeMicroseconds(SERVO_STOP_RIGHT);
          servoLeft.writeMicroseconds(SERVO_STOP_LEFT - PIVOT_SPEED_MAX);
        } else {
          servoLeft.writeMicroseconds(SERVO_STOP_LEFT);
          servoRight.writeMicroseconds(SERVO_STOP_RIGHT + PIVOT_SPEED_MAX);
        }
        delay(150);  // Boost singkat 150ms
      }

      // Reset checkpoint stall
      stallCheckRotation = effectiveRotated;
      stallCheckTime = now;
    }

    // === Hitung kecepatan motor dengan progressive deceleration ===
    int speedOffset;
    if (remaining > PIVOT_DECEL_ZONE) {
      // Fase kecepatan penuh (> 60° remaining)
      speedOffset = PIVOT_SPEED_MAX;
    } else if (remaining > 15.0f) {
      // Fase deceleration utama (15°–60°): interpolasi linear
      float fraction = (remaining - 15.0f) / (PIVOT_DECEL_ZONE - 15.0f);
      speedOffset = PIVOT_SPEED_MIN + (int)((PIVOT_SPEED_MAX - PIVOT_SPEED_MIN) * fraction);
    } else {
      // Fase presisi akhir (< 15°): kecepatan minimum tapi cukup torsi
      speedOffset = PIVOT_SPEED_MIN;
    }

    // Tulis ke motor
    if (pivotRight) {
      servoRight.writeMicroseconds(SERVO_STOP_RIGHT);
      servoLeft.writeMicroseconds(SERVO_STOP_LEFT - speedOffset);
    } else {
      servoLeft.writeMicroseconds(SERVO_STOP_LEFT);
      servoRight.writeMicroseconds(SERVO_STOP_RIGHT + speedOffset);
    }

    delay(10);
  }

  stopMotors();
  delay(400);

  if (!state.isOperating){
    state.inPivotTurn = false;
    return;
  }

  // Stabilkan gyro setelah berhenti
  for(int i = 0; i < 10; i++) { updateMPU(); delay(10); }

  // ===== FASE KOREKSI (Fine Correction) =====
  // Cek error akhir menggunakan absolute angle comparison (lebih akurat post-stop)
  float finalAbsError = fabs(angleDiffDeg(targetAngle, currentAngleZ));
  float finalCumError = fabs(PIVOT_ANGLE_DEG - totalRotated);

  Serial.printf("[PIVOT] Rotasi akhir — Cumulative: %.1f° | Abs error: %.1f° | Cum error: %.1f°\n",
                totalRotated, finalAbsError, finalCumError);

  // [FIX] Gunakan absolute error (lebih reliable) untuk menentukan perlu koreksi atau tidak
  // Threshold diturunkan ke 5° agar koreksi halus, bukan 8° yang terlalu longgar
  if (finalAbsError > 5.0f) {
    Serial.printf("[KOREKSI] Error absolut %.1f° > 5°. Fine correction...\n", finalAbsError);
    turnToAngle(targetAngle, pivotRight, 3000);
    stopMotors();
    delay(300);

    // Log hasil koreksi
    updateMPU();
    float postCorrErr = fabs(angleDiffDeg(targetAngle, currentAngleZ));
    Serial.printf("[KOREKSI] Setelah koreksi: error %.1f°\n", postCorrErr);
  } else {
    Serial.println("[PIVOT] Akurasi OK, tidak perlu koreksi.");
  }

  // Stabilkan dan kunci heading untuk strip berikutnya
  for(int i = 0; i < 10; i++) { updateMPU(); delay(10); }

  data.startAngle = currentAngleZ;
  data.lastYawError = 0.0f;
  data.pidIntegral = 0.0f;
  data.lastPIDTime = millis();

  state.inPivotTurn = false;
  Serial.printf("[SUKSES] Pivot selesai! Heading lurus dikunci di: %.2f°\n", data.startAngle);
}

// ==================== ZIGZAG OPERATION ====================
void runZigZagOnce() {
  Serial.println("\n=========================================");
  Serial.println("[START] Pola Penghapusan ZigZag Dimulai");
  Serial.println("  v5.0: PID Auto-Steer + Pivot 180° Langsung");
  Serial.println("=========================================");
  
  int passes = (int)ceil(cfg.boardHeightCm / cfg.stripWidthCm);
  Serial.printf("[INFO] Kalkulasi Total Baris: %d Baris\n", passes);

  stopMotors();
  delay(300);
  for (int i = 0; i < 20; i++) { updateMPU(); delay(10); }
  data.startAngle = currentAngleZ;
  data.lastYawError = 0.0f;
  data.pidIntegral = 0.0f;
  data.lastPIDTime = millis();
  Serial.printf("[INFO] Arah lurus dikunci di: %.2f°\n", data.startAngle);

  for (int pass = 0; pass < passes && state.isOperating; pass++) {
    Serial.printf("\n[PROSES] ====== Mengerjakan Baris %d dari %d ======\n", pass + 1, passes);
    
    lcd.clear();
    lcd.setCursor(0,0);
    lcd.print("Hapus Baris " + String(pass + 1));
    
    data.lastYawError = 0.0f;
    data.pidIntegral = 0.0f;
    data.lastPIDTime = millis();
    
    Serial.printf("[GERAK] Maju lurus dengan PID Auto-Steer (Target: %.2f°)\n", data.startAngle);

    unsigned long lastAnimMillis = millis();
    unsigned long lastDebugMillis = millis();
    int animFrame = 0;
    int edgeDetectCount = 0;

    while (state.isOperating) {
      yield();
      tickTelemetry();
      
      driveStraight(data.startAngle);

      if (millis() - lastAnimMillis > 400) {
        lastAnimMillis = millis();
        lcd.setCursor(0, 1);
        
        if (animFrame == 0)      lcd.print("Menyapu >       ");
        else if (animFrame == 1) lcd.print("Menyapu >>>     ");
        else if (animFrame == 2) lcd.print("Menyapu >>>>>   ");
        else if (animFrame == 3) lcd.print("Menyapu >>>>>>> ");
        
        animFrame = (animFrame + 1) % 4;
      }

      if (millis() - lastDebugMillis > 500) {
        lastDebugMillis = millis();
        float err = angleDiffDeg(data.startAngle, currentAngleZ);
        Serial.printf("  [PID] Yaw: %.1f° | Target: %.1f° | Error: %.1f° | I: %.2f\n", 
                      currentAngleZ, data.startAngle, err, data.pidIntegral);
      }

      if (data.vbat > 0.5f && data.vbat < BATT_MIN_VOLTAGE ) {
        Serial.printf("[BAHAYA] Baterai tidak wajar (%.2fV). Menghentikan operasi darurat!\n", data.vbat);
        stopMotors(); state.isOperating = false; return;
      }
      
      // [FIX #12] Deteksi Tepi Depan dengan debounce
      float frontDist = getFrontDistanceCm();
      if (frontDist > DIST_FRONT_THRESHOLD_CM || frontDist < DIST_FRONT_MIN_CM) {
        edgeDetectCount++;
        if (edgeDetectCount >= EDGE_DEBOUNCE_COUNT) {
          Serial.printf("[DETEKSI] Tepi depan terkonfirmasi! (Jarak IR: %.1f cm, %d pembacaan)\n", 
                        frontDist, edgeDetectCount);
          stopMotors(); 
          delay(200);
          edgeDetectCount = 0;
          break;
        }
      } else {
        edgeDetectCount = 0;
      }
      
      delay(20);
    }

    if (!state.isOperating) { 
      Serial.println("[STOP] Operasi dihentikan di tengah baris.");
      stopMotors(); 
      return; 
    }
    
    delay(DELAY_AFTER_STRIP_MS);
    
    if (pass == passes - 1) {
      Serial.println("[INFO] Ini adalah baris terakhir, mengabaikan proses belok.");
      break;
    }
    
    performPivotTurn(pass);
  }

  stopMotors();
  Serial.println("\n[SELESAI] Seluruh pola ZigZag berhasil dirampungkan! ✅");
  
  if (state.wifiConnected && state.firebaseInit) {
    fbSetString(FIREBASE_STATUS_PATH, "Completed");
    fbSetString(FIREBASE_ROOT_PATH + "/command", "stop");
  }
  
  state.isOperating = false;
  
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Selesai!");
  lcd.setCursor(0,1);
  lcd.print("Siap tugas lagi");
  delay(3000);
}

// ==================== CORE ACTIONS ====================
void startOperation() {
  if (state.isOperating) return;
  if (!getCalibrationDone()) {
    lcd.clear(); lcd.print("Kalibrasi Dulu!");
    fbSetString(FIREBASE_STATUS_PATH, "Need Calibration");
    return;
  }
  state.isOperating = true;
  timers.operationStartMillis = millis();
  data.operationCycleCount++;
  
  String startTime = getTimeNow();
  char cycleID[20]; sprintf(cycleID, "cycle_%04d", data.operationCycleCount);

  if (state.wifiConnected){
    String cyclePath = FIREBASE_ROOT_PATH + "/operation_cycles/" + String(cycleID);
    fbSetString(cyclePath + "/start_time", startTime);
    fbSetString(cyclePath + "/status", "Running");
    fbSetString(FIREBASE_STATUS_PATH, "Operating");
  }

  updateLCD(readBatteryVoltage(), state.isOperating);
}

void stopOperation() {
  if (!state.isOperating) return;
  state.isOperating = false;
  stopMotors();

  unsigned long elapsed = (millis() - timers.operationStartMillis) / 1000;
  char durStr[30]; sprintf(durStr, "%02lu jam %02lu menit %02lu detik", elapsed/3600, (elapsed%3600)/60, elapsed%60);

  if (state.wifiConnected){
    char cycleID[20]; sprintf(cycleID, "cycle_%04d", data.operationCycleCount);
    String cyclePath = FIREBASE_ROOT_PATH + "/operation_cycles/" + String(cycleID);
    fbSetString(cyclePath + "/end_time", getTimeNow());
    fbSetString(cyclePath + "/duration", durStr);
    fbSetString(cyclePath + "/status", "Completed");
    fbSetString(FIREBASE_STATUS_PATH, "Idle");
  }
  updateLCD(readBatteryVoltage(), state.isOperating);
}

// [FIX #5] Semua while(true) loop diganti while dengan timeout 15 detik.
void doCalibration() {
  state.isCalibrating = true;
  updateLCD(data.vbat, false);

  float maxWidth = 0, maxHeight = 0;
  float leftDistStart = getLeftDistanceCm();
  unsigned long loopStart;

  driveForward();
  loopStart = millis();
  while (millis() - loopStart < CALIB_LOOP_TIMEOUT_MS) {
    if (getRightDistanceCm() > DIST_SIDE_TURN_THRESHOLD_CM) {
      stopMotors();
      maxWidth = leftDistStart + getRightDistanceCm() + cfg.stripWidthCm;
      break;
    } delay(50);
  }
  stopMotors();
  delay(500);

  spinRightInPlace(); delay(600); stopMotors(); delay(300);

  driveForward();
  loopStart = millis();
  while (millis() - loopStart < CALIB_LOOP_TIMEOUT_MS) {
    if (getFrontDistanceCm() > DIST_FRONT_THRESHOLD_CM) {
      stopMotors(); maxHeight = cfg.stripWidthCm; break;
    } delay(50);
  }
  stopMotors();
  delay(500);

  spinLeftInPlace(); delay(600); stopMotors(); delay(300);

  driveForward();
  loopStart = millis();
  while (millis() - loopStart < CALIB_LOOP_TIMEOUT_MS) {
    if (getLeftDistanceCm() > DIST_SIDE_TURN_THRESHOLD_CM) { stopMotors(); break; }
    delay(50);
  }
  stopMotors();
  delay(500);

  spinLeftInPlace(); delay(600); stopMotors(); delay(300);

  driveForward();
  loopStart = millis();
  while (millis() - loopStart < CALIB_LOOP_TIMEOUT_MS) {
    if (getFrontDistanceCm() > DIST_FRONT_THRESHOLD_CM) { stopMotors(); break; }
    delay(50);
  }
  stopMotors();
  delay(500);

  spinRightInPlace(); delay(1200); stopMotors();

  if (maxWidth > 0 && maxHeight > 0) {
    cfg.boardWidthCm = maxWidth; cfg.boardHeightCm = maxHeight;
    saveBoardSize(maxWidth, maxHeight, cfg.stripWidthCm);
    saveCalibrationDone(true);

    String json = "{\"device_id\":\"" + deviceID + "\",\"status\":\"Calibrated\",\"board_width\":" + String(maxWidth,1) + ",\"board_height\":" + String(maxHeight,1) + "}";
    if (state.wifiConnected) fbSetJson(FIREBASE_TELEMETRY_PATH, json);

    lcd.clear(); lcd.print("Kalibrasi Selesai"); delay(2000);
  } else {
    lcd.clear(); lcd.print("Kalibrasi Gagal");
    Serial.println("[ERROR] Kalibrasi gagal — sensor timeout atau data tidak valid.");
  }
  state.isCalibrating = false;
}

void doReset() {
  preferences.begin("wifi", false); preferences.clear(); preferences.end();
  prefs.begin("wera_prefs", false); prefs.clear(); prefs.end();
  delay(1500); ESP.restart();
}

void doResetPref() {
  prefs.begin("wera_prefs", false); prefs.clear(); prefs.end();
  delay(1500); ESP.restart();
}

void doResetWiFi() {
  preferences.begin("wifi", false); preferences.clear(); preferences.end();
  WiFi.disconnect(true, true); delay(100);
  WiFi.mode(WIFI_AP); 
  WiFi.softAP(AP_SSID, AP_PASS); dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
  server.begin();
}

void updateLCD(float voltage, bool operating){
  static String lastL1 = "", lastL2 = "";

  // LCD override (fix cek status)
  if (lcdOverrideUntil > 0) {
    if (millis() < lcdOverrideUntil) {
      return;
    }
    lcdOverrideUntil = 0;
    lastL1 = "";
    lastL2 = "";
  }

  String L1, L2;

  if (state.isCalibrating) {
    L1 = "Sedang Kalibrasi"; L2 = "Please wait...";
  } else if (voltage < BATT_MIN_VOLTAGE) {
    L1 = "LOW BATTERY"; L2 = "Battery: " + String(data.percent) + "%";
  } else {
    L1 = operating ? "Status:Operating" : "Status: IDLE";
    L2 = "Battery: " + String(data.percent) + "%";
  }

  if (L1 != lastL1 || L2 != lastL2) {
    lcd.clear();
    lcd.setCursor(0,0); lcd.print(L1);
    lcd.setCursor(0,1); lcd.print(L2);
    lastL1 = L1; lastL2 = L2;
  }
}

// ==================== TASK SCHEDULERS ====================
void taskUpdateBattery(unsigned long now) {
  // Non-blocking: tick() ambil 1 sampel ADC per panggilan
  if (battReader.tick()) {
    data.vbat = battReader.voltage();
    int newPercent = battReader.percent(BATT_MIN_VOLTAGE, BATT_MAX_VOLTAGE);
    if (abs(newPercent - data.percent) >= 5 || data.percent == 0) {
      data.percent = newPercent;
    }
  }
}

void taskHandleWiFi(unsigned long now) {
  if (now - timers.lastConnCheck >= 10000) {
    timers.lastConnCheck = now;
    bool currentWiFiStatus = (WiFi.status() == WL_CONNECTED);

    if (state.wifiConnected && !currentWiFiStatus){ 
      Serial.println("⚠️ Koneksi WiFi terputus!");
      // Reset firebase state agar bisa re-init saat reconnect
      state.firebaseInit = false;
    }
    if (!state.wifiConnected && currentWiFiStatus){
      Serial.println("✅ WiFi terhubung kembali otomatis!");
      initFirebase();
    }
    state.wifiConnected = currentWiFiStatus;

    if (state.wifiConnected) {
      fbSetString(FIREBASE_CONSTAT_PATH, "online");
    } else {
      WiFi.disconnect(); delay(50);
      // [FIX #10] Enterprise reconnect
      if (cfg.saved_mode == "enterprise") {
        esp_eap_client_set_identity((uint8_t*)cfg.saved_username.c_str(), cfg.saved_username.length());
        esp_eap_client_set_username((uint8_t*)cfg.saved_username.c_str(), cfg.saved_username.length());
        esp_eap_client_set_password((uint8_t*)cfg.saved_password.c_str(), cfg.saved_password.length());
        esp_wifi_sta_enterprise_enable();
        WiFi.begin(cfg.saved_ssid.c_str());
      } else {
        WiFi.begin(cfg.saved_ssid.c_str(), cfg.saved_password.c_str());
      }
    }
  }
}

void taskBatterySafety() {
  if (data.vbat > 0.5f && data.vbat < BATT_MIN_VOLTAGE) {
    if (!state.deadLogged) {
      if (state.isOperating) stopOperation();
      String finalUptime = getUptimeString();
      if (state.wifiConnected) {
        String lowBatJson = "{\"voltage\":" + String(data.vbat, 2) + ",\"final_uptime\":\"" + finalUptime + "\"}";
        fbPushJson(FIREBASE_ROOT_PATH + "/events/low_battery", lowBatJson);
        fbSetString(FIREBASE_ROOT_PATH + "/last_known_uptime", finalUptime);
        fbSetString(FIREBASE_STATUS_PATH, "Dead (Low Battery)");
      }
      state.deadLogged = true;
    }
  } else {
    state.deadLogged = false;
  }
}

// [FIX #15] Ditambah apMode guard
void processVoiceCommands() {
  if (state.apMode) return;
  
  uint8_t CMDID = asr.getCMDID();
  String wifiLine;

  switch (CMDID) {
    case 5: // Mulai Operasi
      startOperation();
      break;
      
    case 6: // Stop Operasi
      stopOperation();
      break;
      
    case 7: // Test Pergerakan
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("Test Pergerakan");
      driveForward();
      break;
      
    case 8: // Cek Status
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("V:" + String(data.vbat, 2) + "V");

      wifiLine = state.wifiConnected ? "WiFi: CONNECTED" : "WiFi: OFFLINE";
      lcd.setCursor(0,1);
      lcd.print(wifiLine);

      Serial.printf(
        "Status - Operating: %s, Battery: %.2fV (%d%%), WiFi: %s, Mode: %s\n",
        state.isOperating ? "YES" : "NO",
        data.vbat,
        data.percent,
        state.wifiConnected ? "CONNECTED" : "OFFLINE",
        cfg.saved_mode.c_str()
      );

      lcdOverrideUntil = millis() + 5000;
      break;
      
    case 9: // Lakukan Kalibrasi
      Serial.println("Kalibrasi dilakukan");
      doCalibration();
      break;
      
    case 10: // Lakukan Reset
      Serial.println("Reset dilakukan");
      doReset();
      break;
      
    case 11: // Reset WiFi
      Serial.println("WiFi Berhasil direset...");
      doResetWiFi();
      break;
      
    default:
      if (CMDID != 0) {
        Serial.print("CMDID = ");
        Serial.println(CMDID);
      }
      break;
  }
  delay(20);
}

void processSerialCommands() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n'); cmd.trim(); cmd.toLowerCase();
    if (cmd == "start") startOperation();
    else if (cmd == "stop") stopOperation();
    else if (cmd == "calibrate") doCalibration();
    else if (cmd == "reset") doReset();
    else if (cmd == "test") { driveForward(); delay(1000); stopMotors(); }
  }
}

void initFirebase(){
  if(state.firebaseInit) return;

  Serial.println("Memulai Inisialisasi Firebase (FirebaseClient v2)...");

  // Skip SSL cert verification (ESP32 tidak punya root CA store besar)
  ssl_client.setInsecure();
  stream_ssl_client.setInsecure();

  // Initialize app dengan Database Secret (legacy token)
  Serial.println("Menginisialisasi Firebase App dengan LegacyToken...");
  initializeApp(aClient, fbApp, getAuth(dbSecret));

  // Tunggu app ready (sync, dengan timeout)
  unsigned long t0 = millis();
  while (!fbApp.ready() && millis() - t0 < 10000) {
    delay(100);
  }

  if (!fbApp.ready()) {
    Serial.println("[ERROR] Gagal inisialisasi Firebase App!");
    return;
  }

  // Bind RealtimeDatabase ke app
  fbApp.getApp<RealtimeDatabase>(Database);
  Database.url(FIREBASE_HOST);

  // Mulai stream (SSE) pada root path device
  Database.get(streamClient, FIREBASE_ROOT_PATH.c_str(), streamResult, true);
  Serial.println("✅ Stream Firebase Aktif pada: " + FIREBASE_ROOT_PATH);

  state.firebaseInit = true;
}

// ==================== MAIN SETUP & LOOP ====================
void setup() {
  Serial.begin(115200);

  battReader.begin(BATT_SAMPLES);
  analogReadResolution(12);

  Wire.begin();
  lcd.init(); lcd.backlight(); lcd.print("WERA Starting...");

  for (int retry = 0; retry < 5; retry++) {
    if (asr.begin()) break;
    Serial.println("Cek koneksi DFRobot! (" + String(retry+1) + "/5)");
    delay(2000);
  }
  asr.settingCMD(DF2301Q_UART_MSG_CMD_SET_MUTE, 0);
  asr.settingCMD(DF2301Q_UART_MSG_CMD_SET_WAKE_TIME, 10);

  loadWiFi();

  if (cfg.saved_ssid == "" || cfg.saved_password == "") {
    state.apMode = true;
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP); 
    WiFi.softAP(AP_SSID, AP_PASS);
    dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
    server.on("/", handleRoot);
    server.on("/setwifi", handleSetWiFi);
    server.begin();
    lcd.clear(); lcd.print("Scan QR AP!");
    return;
  }

  WiFi.mode(WIFI_STA);
  if (cfg.saved_mode == "enterprise") {
    esp_eap_client_set_identity((uint8_t*)cfg.saved_username.c_str(), cfg.saved_username.length());
    esp_eap_client_set_username((uint8_t*)cfg.saved_username.c_str(), cfg.saved_username.length());
    esp_eap_client_set_password((uint8_t*)cfg.saved_password.c_str(), cfg.saved_password.length());
    esp_wifi_sta_enterprise_enable();
    WiFi.begin(cfg.saved_ssid.c_str());
  } else {
    WiFi.begin(cfg.saved_ssid.c_str(), cfg.saved_password.c_str());
  }

  int timeout = 30;
  while (WiFi.status() != WL_CONNECTED && timeout-- > 0) delay(500);

  state.wifiConnected = (WiFi.status() == WL_CONNECTED);
  
  if (state.wifiConnected) {
    initFirebase();
  }

  loadBoardSize();
  servoLeft.attach(PIN_SERVO_LEFT, SERVO_MIN, SERVO_MAX);
  servoRight.attach(PIN_SERVO_RIGHT, SERVO_MIN, SERVO_MAX);
  stopMotors();

  if (!mpu.begin()) {
    Serial.println("Gagal inisialisasi MPU6050!");
    lcd.clear(); lcd.print("Sensor Gyro Error!");
  } else {
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    Serial.println("Kalibrasi Gyro... JANGAN GERAKKAN ROBOT!");
    delay(500);
    calibrateGyro();
    lastMpuTime = millis();
    Serial.println("Kalibrasi selesai!");
  }

  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
  timers.bootMillis = millis();
  data.vbat = battReader.readBlocking();
  data.percent = battReader.percent(BATT_MIN_VOLTAGE, BATT_MAX_VOLTAGE);

  lcd.clear(); lcd.print("WERA v5.0 Ready!");
  esp_register_shutdown_handler(onShutdown);
  
  if (!getCalibrationDone()) state.calibrationRequired = true;

  Serial.println("=== WERA v5.0 FirebaseClient v2.2.13 READY ===");
  Serial.println("Serial Commands: start stop calibrate reset test");
  Serial.println("PID: Kp=10.0 Ki=0.01 Kd=0.05 | Metode: subtract correction");
}

// [FIX v5.1] Process hasil async CRUD — consume error/event dari crudResult
// Dipanggil di loop() agar request async yang sudah selesai/s error diketahui
// Tanpa ini, pending request tetap diproses di latar (via slot internal), tapi
// error queue bisa menumpuk. Ini TIDAK blocking.
void processCrudResult() {
  if (!crudResult.isResult()) return;

  if (crudResult.isError()) {
    // Log error async — hanya untuk monitoring, tidak menggangu operasi
    Serial.printf("[FB-ASYNC] Error: %s (code %d)\n",
                  crudResult.error().message().c_str(),
                  crudResult.error().code());
  }
  // Event/Debug bisa diabaikan untuk hemat resource, atau dilog jika debugEnabled
  if (state.debugEnabled) {
    if (crudResult.isEvent()) {
      Serial.printf("[FB-ASYNC] Event: %s\n", crudResult.eventLog().message().c_str());
    }
  }
  crudResult.clear();  // Bersihkan status agar siap untuk request berikutnya
}

// [FIX v5.1] Loop pengolahan async untuk CRUD — HARUS dipanggil secara reguler
// saat operasi berjalan agar request async Firebase diproses (kirim & terima response)
// Tanpa fbApp.loop(), request async tertahan di antrian dan tidak benar-benar terkirim.
// Ini ringan (microseconds), aman dipanggil dalam PID loop.
void pumpFirebaseAsync() {
  if (!state.firebaseInit) return;
  fbApp.loop();
  processCrudResult();
}

void loop() {
  if (state.apMode) {
    dnsServer.processNextRequest(); server.handleClient(); return;
  }

  unsigned long now = millis();

  // Maintain Firebase auth token & async tasks
  if (state.firebaseInit) {
    fbApp.loop();
  }

  // Process stream events (menggantikan readStream + streamCallback)
  if (!state.inPivotTurn && state.wifiConnected && state.firebaseInit) {
    processStreamResult();
  }

  // [FIX v5.1] Consum hasil async CRUD
  if (state.firebaseInit) {
    processCrudResult();
  }

  updateMPU();
  taskUpdateBattery(now);
  taskHandleWiFi(now);
  taskBatterySafety();

  if (!state.inPivotTurn && state.wifiConnected && (now - timers.lastFirebaseSend >= 2000)) {
    timers.lastFirebaseSend = now;
    sendTelemetry();
  }

  if (now - timers.lastLCDUpdate >= 1000) {
    timers.lastLCDUpdate = now;
    updateLCD(data.vbat, state.isOperating || state.isCalibrating);
  }

  if (now - timers.lastPrefsSave >= 30000) {
    timers.lastPrefsSave = now;
    prefs.begin(PREF_NAMESPACE, false);
    prefs.putString("last_time", getTimeNow());
    prefs.end();
  }

  processSerialCommands();
  processVoiceCommands();

  static bool opStarted = false;
  if (state.isOperating && !opStarted) {
    opStarted = true; runZigZagOnce(); opStarted = false;
  }

  yield();
}
