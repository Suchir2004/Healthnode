/*
 * ============================================================
 *  AI-POWERED HEALTHCARE MONITORING SYSTEM
 *  Hardware: NodeMCU ESP8266
 *  Sensors : MAX30100, MLX90614, AD8232, SSD1306 OLED
 *  IDE     : Arduino IDE 1.8+ / 2.x
 * ============================================================
 *
 * REQUIRED LIBRARIES (install via Library Manager):
 *   - ESP8266WiFi          (bundled with ESP8266 core)
 *   - ESP8266WebServer     (bundled with ESP8266 core)
 *   - arduinoWebSockets    by Links2004  ← install via Library Manager
 *   - Adafruit SSD1306     by Adafruit
 *   - Adafruit GFX Library by Adafruit
 *   - MAX30100lib          by oxullo
 *   - Adafruit MLX90614    by Adafruit
 *   - ArduinoJson          by bblanchon (v6)
 *   - EEPROM               (bundled)
 *
 * WIRING SUMMARY (see circuit_diagram.txt for full detail):
 *   SSD1306 OLED  → D1(SCL), D2(SDA), 3.3V, GND
 *   MAX30100      → D1(SCL), D2(SDA), 3.3V, GND
 *   MLX90614      → D1(SCL), D2(SDA), 3.3V, GND
 *   AD8232 ECG    → A0(OUT), D5(LO-), D6(LO+), 3.3V, GND
 *   Buzzer        → D8  (active-low passive buzzer)
 *   Button UP     → D0  (INPUT_PULLUP) – navigate up in menu
 *   Button OK     → D7  (INPUT_PULLUP) – confirm / select
 *   Button DOWN   → D3  (INPUT_PULLUP) – navigate down in menu
 * ============================================================
 */

// ─────────────────────────────────────────────────────────────
//  INCLUDES
// ─────────────────────────────────────────────────────────────
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>   // bundled with ESP8266 core
#include <WebSocketsServer.h>   // arduinoWebSockets by Links2004
#include <EEPROM.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <MAX30100_PulseOximeter.h>
#include <Adafruit_MLX90614.h>
#include <ArduinoJson.h>

// ─────────────────────────────────────────────────────────────
//  PIN DEFINITIONS
// ─────────────────────────────────────────────────────────────
#define PIN_BUZZER      D8    // Passive buzzer
// Navigation tactile buttons
#define PIN_BTN_UP      D0    // Navigate up in menu
#define PIN_BTN_OKAY    D7    // Confirm / select menu item
#define PIN_BTN_DOWN    D3    // Navigate down in menu
#define PIN_ECG_OUT     A0
#define PIN_ECG_LO_NEG  D5
#define PIN_ECG_LO_POS  D6

// ─────────────────────────────────────────────────────────────
//  OLED CONFIG
// ─────────────────────────────────────────────────────────────
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ─────────────────────────────────────────────────────────────
//  SENSOR OBJECTS
// ─────────────────────────────────────────────────────────────
PulseOximeter pox;
Adafruit_MLX90614 mlx = Adafruit_MLX90614();

// ─────────────────────────────────────────────────────────────
//  WEB SERVER (HTTP port 80) + WEBSOCKET (port 81)
// ─────────────────────────────────────────────────────────────
ESP8266WebServer server(80);
WebSocketsServer webSocket(81);  // ws://[ip]:81/

// ─────────────────────────────────────────────────────────────
//  EEPROM LAYOUT  (max 512 bytes)
//  [0]    = magic byte (0xA5 → credentials stored)
//  [1-65] = SSID  (max 64 chars + null)
//  [66-130]= PASSWORD (max 64 chars + null)
// ─────────────────────────────────────────────────────────────
#define EEPROM_SIZE       512
#define EEPROM_MAGIC_ADDR 0
#define EEPROM_SSID_ADDR  1
#define EEPROM_PASS_ADDR  66
#define EEPROM_MAGIC_VAL  0xA5

// ─────────────────────────────────────────────────────────────
//  GLOBAL STATE
// ─────────────────────────────────────────────────────────────
enum SystemMode { MODE_AP_SETUP, MODE_NORMAL };
SystemMode sysMode = MODE_AP_SETUP;

enum MenuOption { MENU_TEMP = 0, MENU_SPO2, MENU_ECG, MENU_DIAGNOSIS, MENU_RESET_WIFI, MENU_COUNT };
const char* menuLabels[] = { "Body Temp", "SpO2 & Pulse", "ECG Monitor", "Disease Predict", "Reset WiFi" };
int menuIndex = 0;
bool inSensorMode = false;
unsigned long sensorStartMs = 0;
unsigned long sensorDuration = 0;  // ms

// ─── Live reading storage ──────────────────────────────────
struct HealthData {
  float  ambientTemp  = 0;
  float  bodyTemp     = 0;
  float  spo2         = 0;
  float  bpm          = 0;
  int    ecgRaw       = 0;
  bool   ecgLeadOff   = false;
  String tempStatus   = "---";
  String spo2Status   = "---";
  String ecgStatus    = "---";
  // rolling ECG buffer for web graph (128 samples)
  int    ecgBuf[128];
  int    ecgBufIdx    = 0;
  // rolling pulse buffer (64 samples)
  float  pulseBuf[64];
  int    pulseBufIdx  = 0;
} hd;

// ─── Button debounce ──────────────────────────────────────
struct Button {
  uint8_t pin;
  bool    lastState;
  unsigned long lastDebounce;
};
// Three tactile navigation buttons: UP (D0), OKAY (D7), DOWN (D3)
Button btnUp   = { PIN_BTN_UP,   HIGH, 0 };
Button btnOkay = { PIN_BTN_OKAY, HIGH, 0 };
Button btnDown = { PIN_BTN_DOWN, HIGH, 0 };
#define DEBOUNCE_MS 50

// ─── Timing ───────────────────────────────────────────────
unsigned long lastOledUpdate  = 0;
unsigned long lastWsBroadcast = 0;
unsigned long lastPoxUpdate   = 0;
unsigned long connectedShowMs = 0;
bool showingConnectedMsg      = false;

// ─────────────────────────────────────────────────────────────
//  EEPROM HELPERS
// ─────────────────────────────────────────────────────────────
void eepromWriteString(int addr, const String& s, int maxLen) {
  int len = min((int)s.length(), maxLen - 1);
  for (int i = 0; i < len; i++) EEPROM.write(addr + i, s[i]);
  EEPROM.write(addr + len, 0);
  EEPROM.commit();
}

String eepromReadString(int addr, int maxLen) {
  String s = "";
  for (int i = 0; i < maxLen; i++) {
    char c = (char)EEPROM.read(addr + i);
    if (c == 0) break;
    s += c;
  }
  return s;
}

bool credentialsStored() {
  return EEPROM.read(EEPROM_MAGIC_ADDR) == EEPROM_MAGIC_VAL;
}

// ─────────────────────────────────────────────────────────────
//  BUZZER HELPERS  (non-blocking single beeps via millis)
// ─────────────────────────────────────────────────────────────
unsigned long buzzerOffAt = 0;

void beep(int durationMs) {
  digitalWrite(PIN_BUZZER, HIGH);
  buzzerOffAt = millis() + durationMs;
}

void buzzerTick() {
  if (buzzerOffAt && millis() >= buzzerOffAt) {
    digitalWrite(PIN_BUZZER, LOW);
    buzzerOffAt = 0;
  }
}

// ─────────────────────────────────────────────────────────────
//  OLED HELPERS
// ─────────────────────────────────────────────────────────────
void oledClear() {
  display.clearDisplay();
}
void oledPrint(int x, int y, uint8_t sz, const String& txt) {
  display.setTextSize(sz);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(x, y);
  display.print(txt);
}
void oledShow() {
  display.display();
}

void drawMenuOLED() {
  oledClear();
  // Header
  display.fillRect(0, 0, 128, 12, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(20, 2);
  display.print("HEALTHNODE V1");
  display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);

  // Scroll window logic
  int startIdx = 0;
  if (menuIndex >= 3) startIdx = menuIndex - 2;
  
  for (int i = 0; i < 3; i++) {
    int itemIdx = startIdx + i;
    if (itemIdx >= MENU_COUNT) break;
    int yPos = 16 + i * 13;
    
    if (itemIdx == menuIndex) {
      display.fillRect(0, yPos - 1, 128, 11, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
      display.setCursor(4, yPos);
      display.print("> " + String(menuLabels[itemIdx]));
    } else {
      display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
      display.setCursor(4, yPos);
      display.print("  " + String(menuLabels[itemIdx]));
    }
  }
  display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);

  // Navigation hint: UP | OK | DOWN
  display.drawLine(0, 54, 128, 54, SSD1306_WHITE);
  display.setCursor(2, 56);
  display.print("UP");
  display.setCursor(52, 56);
  display.print("[OK]");
  display.setCursor(104, 56);
  display.print("DN");
  oledShow();
}

void drawSensorHeader(const char* title, int secondsLeft) {
  oledClear();
  display.fillRect(0, 0, 128, 12, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
  display.setCursor(2, 2);
  display.print(title);
  
  display.setCursor(100, 2);
  if (secondsLeft > 0) display.print(String(secondsLeft) + "s");
  display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
}

void drawTempScreen(int secLeft) {
  drawSensorHeader("BODY TEMP", secLeft);
  display.drawRect(0, 15, 60, 30, SSD1306_WHITE);
  display.drawRect(64, 15, 64, 30, SSD1306_WHITE);
  
  oledPrint(4, 19, 1, "Ambt");
  oledPrint(4, 30, 1, String(hd.ambientTemp, 1));
  
  oledPrint(68, 19, 1, "Body");
  oledPrint(68, 30, 1, String(hd.bodyTemp, 1));

  display.fillRect(0, 50, 128, 14, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
  display.setCursor(4, 53);
  display.print("Status: " + hd.tempStatus);
  display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
  oledShow();
}

void drawSpo2Screen(int secLeft) {
  drawSensorHeader("SPO2 & PULSE", secLeft);
  display.drawRect(0, 15, 60, 30, SSD1306_WHITE);
  display.drawRect(64, 15, 64, 30, SSD1306_WHITE);

  oledPrint(4, 19, 1, "SpO2");
  oledPrint(4, 30, 1, String((int)hd.spo2) + "%");
  
  oledPrint(68, 19, 1, "Pulse");
  oledPrint(68, 30, 1, String((int)hd.bpm));

  display.fillRect(0, 50, 128, 14, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
  display.setCursor(4, 53);
  display.print("Sts: " + hd.spo2Status);
  display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
  oledShow();
}

void drawECGScreen(int secLeft) {
  drawSensorHeader("ECG MONITOR", secLeft);
  if (hd.ecgLeadOff) {
    display.fillRect(10, 25, 108, 20, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    display.setCursor(38, 31);
    display.print("LEAD OFF");
    display.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
  } else {
    // Mini scrolling graph (bottom 30px rows 34-63)
    int graphY = 63;
    int graphH = 28;
    for (int x = 1; x < 128; x++) {
      int idx  = (hd.ecgBufIdx + x) % 128;
      int idxP = (hd.ecgBufIdx + x - 1) % 128;
      int y  = graphY - map(hd.ecgBuf[idx],  0, 1023, 0, graphH);
      int yp = graphY - map(hd.ecgBuf[idxP], 0, 1023, 0, graphH);
      display.drawLine(x - 1, yp, x, y, SSD1306_WHITE);
    }
    oledPrint(2, 16, 1, "Sig: " + hd.ecgStatus);
    oledPrint(2, 26, 1, "Raw: " + String(hd.ecgRaw));
  }
  oledShow();
}

// ─────────────────────────────────────────────────────────────
//  SENSOR CLASSIFICATION
// ─────────────────────────────────────────────────────────────
String classifyTemp(float t) {
  if (t < 36.0) return "Low";
  if (t <= 37.5) return "Normal";
  if (t <= 38.5) return "Low Fever";
  return "Fever";
}

String classifySpo2(float s) {
  if (s >= 95) return "Normal";
  if (s >= 90) return "Low";
  return "Critical";
}

String classifyECG(int* buf, int len) {
  // Basic: check variance — high variance = possible abnormal
  long sum = 0, sumSq = 0;
  for (int i = 0; i < len; i++) { sum += buf[i]; sumSq += (long)buf[i] * buf[i]; }
  long mean = sum / len;
  long variance = sumSq / len - mean * mean;
  if (variance > 15000) return "Abnormal";
  return "Normal";
}

// ─────────────────────────────────────────────────────────────
//  BUTTON READING (debounced, returns true on falling edge)
// ─────────────────────────────────────────────────────────────
bool readButton(Button& btn) {
  bool current = digitalRead(btn.pin);
  if (current != btn.lastState) {
    btn.lastDebounce = millis();
  }
  if ((millis() - btn.lastDebounce) > DEBOUNCE_MS) {
    if (current == LOW && btn.lastState == HIGH) {
      btn.lastState = current;
      return true;  // pressed event
    }
  }
  btn.lastState = current;
  return false;
}

// ─────────────────────────────────────────────────────────────
//  SENSOR ACTIVATION / DEACTIVATION
// ─────────────────────────────────────────────────────────────
void activateSensor(MenuOption opt) {
  inSensorMode   = true;
  menuIndex      = opt;  // Sync the OLED menu state with the requested test
  sensorStartMs  = millis();

  switch (opt) {
    case MENU_TEMP:
      sensorDuration = 5000;
      beep(100);
      break;
    case MENU_SPO2:
      sensorDuration = 10000;
      pox.begin(); // Reset library state machine and filters
      pox.setIRLedCurrent(MAX30100_LED_CURR_7_6MA);
      beep(100);
      break;
    case MENU_ECG:
      sensorDuration = 20000;
      beep(100);
      break;
    case MENU_DIAGNOSIS:
      sensorDuration = 0;  // no timer
      beep(200);
      break;
    case MENU_RESET_WIFI:
      sensorDuration = 0;
      oledClear();
      display.fillRect(0, 20, 128, 20, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
      display.setCursor(15, 26);
      display.print("RESETTING WIFI");
      oledShow();
      EEPROM.write(EEPROM_MAGIC_ADDR, 0);
      EEPROM.commit();
      delay(1500);
      ESP.restart();
      break;
  }
}

void deactivateSensor() {
  inSensorMode = false;
  beep(200);
  // Classify final results
  hd.tempStatus = classifyTemp(hd.bodyTemp);
  hd.spo2Status = classifySpo2(hd.spo2);
  hd.ecgStatus  = classifyECG(hd.ecgBuf, 128);
}

// ─────────────────────────────────────────────────────────────
//  WEBSOCKET EVENT HANDLER
// ─────────────────────────────────────────────────────────────
void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  // No special handling needed – broadcast loop pushes data to all clients
}

// ─────────────────────────────────────────────────────────────
//  WEBSOCKET BROADCAST
// ─────────────────────────────────────────────────────────────
void broadcastWS() {
  if (webSocket.connectedClients() == 0) return;

  StaticJsonDocument<512> doc;
  doc["ambientTemp"]  = hd.ambientTemp;
  doc["bodyTemp"]     = hd.bodyTemp;
  doc["spo2"]         = hd.spo2;
  doc["bpm"]          = hd.bpm;
  doc["ecgRaw"]       = hd.ecgRaw;
  doc["ecgLeadOff"]   = hd.ecgLeadOff;
  doc["tempStatus"]   = hd.tempStatus;
  doc["spo2Status"]   = hd.spo2Status;
  doc["ecgStatus"]    = hd.ecgStatus;
  doc["menuIndex"]    = menuIndex;
  doc["inSensor"]     = inSensorMode;
  doc["sensorLeft"]   = (inSensorMode && sensorDuration > 0)
                          ? (int)((sensorDuration - (millis() - sensorStartMs)) / 1000)
                          : -1;

  // Compact ECG buffer (every 4th sample → 32 points)
  JsonArray ecgArr = doc.createNestedArray("ecgArr");
  for (int i = 0; i < 32; i++) {
    ecgArr.add(hd.ecgBuf[(hd.ecgBufIdx + i * 4) % 128]);
  }
  // Pulse buffer (every 2nd sample → 32 points)
  JsonArray pulseArr = doc.createNestedArray("pulseArr");
  for (int i = 0; i < 32; i++) {
    pulseArr.add(hd.pulseBuf[(hd.pulseBufIdx + i * 2) % 64]);
  }

  String json;
  serializeJson(doc, json);
  webSocket.broadcastTXT(json);
}

// ─────────────────────────────────────────────────────────────
//  SETUP-MODE HTML (WiFi credential form)
// ─────────────────────────────────────────────────────────────
const char SETUP_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>HealthNode Setup</title>
<style>
 body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;
      background:#0d1b2a;font-family:system-ui,sans-serif;color:#e0f0ff;}
 .card{background:#142236;border:1px solid #1e3a5f;border-radius:16px;padding:40px 32px;
       max-width:380px;width:90%;text-align:center;box-shadow:0 8px 32px #00000088;}
 h2{margin:0 0 8px;color:#4fc3f7;font-size:1.5rem;}
 p{margin:0 0 28px;color:#78909c;font-size:.9rem;}
 input{width:100%;box-sizing:border-box;padding:12px 16px;margin-bottom:14px;
       background:#0d1b2a;border:1px solid #1e3a5f;border-radius:8px;
       color:#e0f0ff;font-size:1rem;outline:none;}
 input:focus{border-color:#4fc3f7;}
 button{width:100%;padding:14px;background:#0288d1;border:none;border-radius:8px;
        color:#fff;font-size:1rem;font-weight:600;cursor:pointer;transition:.2s;}
 button:hover{background:#0277bd;}
 .logo{font-size:2.5rem;margin-bottom:12px;}
</style></head><body>
<div class="card">
 <div class="logo">🏥</div>
 <h2>HealthNode Setup</h2>
 <p>Connect your device to WiFi</p>
 <form action="/save" method="POST">
  <input type="text" name="ssid" placeholder="WiFi Network Name" required>
  <input type="password" name="pass" placeholder="WiFi Password" required>
  <button type="submit">Connect Device</button>
 </form>
</div></body></html>
)rawliteral";

const char SAVED_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Connecting...</title>
<style>
 body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;
      background:#0d1b2a;font-family:system-ui,sans-serif;color:#e0f0ff;text-align:center;}
 .card{background:#142236;border:1px solid #1e3a5f;border-radius:16px;padding:40px 32px;max-width:380px;width:90%;}
 h2{color:#66bb6a;}
 p{color:#78909c;}
</style></head><body>
<div class="card">
 <div style="font-size:3rem">✅</div>
 <h2>Credentials Saved!</h2>
 <p>Device is connecting to your WiFi.<br>Check the OLED for the IP address.</p>
</div></body></html>
)rawliteral";

// ─────────────────────────────────────────────────────────────
//  SETUP-MODE INIT
// ─────────────────────────────────────────────────────────────
void startAPMode() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP("HealthNode-Setup", "12345678");

  oledClear();
  oledPrint(10, 5,  1, "== SETUP MODE ==");
  oledPrint(0,  20, 1, "Connect to WiFi:");
  oledPrint(0,  32, 1, "HealthNode-Setup");
  oledPrint(0,  44, 1, "12345678");
  oledPrint(0,  56, 1, "IP: 192.168.4.1");
  oledShow();

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", SETUP_HTML);
  });

  server.on("/save", HTTP_POST, []() {
    if (server.hasArg("ssid") && server.hasArg("pass")) {
      String ssid = server.arg("ssid");
      String pass = server.arg("pass");
      EEPROM.write(EEPROM_MAGIC_ADDR, EEPROM_MAGIC_VAL);
      eepromWriteString(EEPROM_SSID_ADDR, ssid, 65);
      eepromWriteString(EEPROM_PASS_ADDR, pass, 65);
    }
    server.send_P(200, "text/html", SAVED_HTML);
    delay(1500);
    ESP.restart();
  });

  server.begin();
}

// ─────────────────────────────────────────────────────────────
//  NORMAL MODE – API ENDPOINTS + WEB DASHBOARD
// ─────────────────────────────────────────────────────────────
// Forward-declare INDEX_HTML at file scope so lambdas below can reference it.
// (PROGMEM section attributes are only valid at file scope, not inside lambdas.)
extern const char INDEX_HTML[] PROGMEM;
// ─────────────────────────────────────────────────────────────
void setupNormalServer() {
  // ── JSON REST endpoints ──────────────────────────────────
  server.on("/temp", HTTP_GET, []() {
    StaticJsonDocument<128> doc;
    doc["ambient"]  = hd.ambientTemp;
    doc["body"]     = hd.bodyTemp;
    doc["status"]   = hd.tempStatus;
    String json; serializeJson(doc, json);
    server.send(200, "application/json", json);
  });

  server.on("/spo2", HTTP_GET, []() {
    StaticJsonDocument<128> doc;
    doc["spo2"]   = hd.spo2;
    doc["bpm"]    = hd.bpm;
    doc["status"] = hd.spo2Status;
    String json; serializeJson(doc, json);
    server.send(200, "application/json", json);
  });

  server.on("/ecg", HTTP_GET, []() {
    StaticJsonDocument<512> doc;
    doc["raw"]      = hd.ecgRaw;
    doc["leadOff"]  = hd.ecgLeadOff;
    doc["status"]   = hd.ecgStatus;
    JsonArray arr = doc.createNestedArray("samples");
    for (int i = 0; i < 128; i++) arr.add(hd.ecgBuf[i]);
    String json; serializeJson(doc, json);
    server.send(200, "application/json", json);
  });

  server.on("/status", HTTP_GET, []() {
    StaticJsonDocument<256> doc;
    doc["ambientTemp"] = hd.ambientTemp;
    doc["bodyTemp"]    = hd.bodyTemp;
    doc["spo2"]        = hd.spo2;
    doc["bpm"]         = hd.bpm;
    doc["ecgRaw"]      = hd.ecgRaw;
    doc["ecgLeadOff"]  = hd.ecgLeadOff;
    doc["tempStatus"]  = hd.tempStatus;
    doc["spo2Status"]  = hd.spo2Status;
    doc["ecgStatus"]   = hd.ecgStatus;
    String json; serializeJson(doc, json);
    server.send(200, "application/json", json);
  });

  // ── Control endpoints (from web) ────────────────────────
  server.on("/start", HTTP_GET, []() {
    if (server.hasArg("sensor")) {
      String s = server.arg("sensor");
      if (s == "temp")  activateSensor(MENU_TEMP);
      if (s == "spo2")  activateSensor(MENU_SPO2);
      if (s == "ecg")   activateSensor(MENU_ECG);
    }
    server.send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/reset", HTTP_GET, []() {
    server.send(200, "application/json", "{\"ok\":true}");
    delay(500);
    EEPROM.write(EEPROM_MAGIC_ADDR, 0);
    EEPROM.commit();
    ESP.restart();
  });

  // ── WebSocket (port 81) ──────────────────────────────────
  webSocket.begin();
  webSocket.onEvent(onWsEvent);

  // ── Root → serve index.html from PROGMEM ────────────────
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });

  server.begin();
}

// ─────────────────────────────────────────────────────────────
//  SENSOR READING  (called every loop tick when active)
// ─────────────────────────────────────────────────────────────
void updateSensors() {
  // Always update MAX30100 frequently
  pox.update();
  if (millis() - lastPoxUpdate > 100) {
    lastPoxUpdate = millis();
    hd.spo2 = pox.getSpO2();
    hd.bpm  = pox.getHeartRate();
    // Store pulse waveform proxy (use bpm variance as amplitude stand-in)
    hd.pulseBuf[hd.pulseBufIdx] = hd.bpm;
    hd.pulseBufIdx = (hd.pulseBufIdx + 1) % 64;
    hd.spo2Status = classifySpo2(hd.spo2);
  }

  // Recover MAX30100 if FIFO overflowed (e.g. blocked by web server page load)
  static unsigned long lastFifoCheck = 0;
  if (millis() - lastFifoCheck >= 1000) {
    lastFifoCheck = millis();
    Wire.beginTransmission(0x57);
    Wire.write(0x03); // OVF_COUNTER register
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)0x57, (uint8_t)1);
    if (Wire.available() && Wire.read() > 0) {
      // FIFO overflowed, which permanently freezes the oxullo library. Reset pointers!
      Wire.beginTransmission(0x57);
      Wire.write(0x02); // FIFO_WR_PTR
      Wire.write(0x00);
      Wire.write(0x00);
      Wire.write(0x00);
      Wire.endTransmission();
    }
  }

  // Read MLX Temp every 500ms to avoid blocking I2C too much
  static unsigned long lastTempUpdate = 0;
  if (millis() - lastTempUpdate >= 500) {
    lastTempUpdate = millis();
    hd.ambientTemp = mlx.readAmbientTempC();
    hd.bodyTemp    = mlx.readObjectTempC();
    hd.tempStatus  = classifyTemp(hd.bodyTemp);
  }

  // Read ECG every 10ms (100Hz) to get a stable waveform
  static unsigned long lastEcgUpdate = 0;
  if (millis() - lastEcgUpdate >= 10) {
    lastEcgUpdate = millis();
    hd.ecgLeadOff = digitalRead(PIN_ECG_LO_NEG) || digitalRead(PIN_ECG_LO_POS);
    if (!hd.ecgLeadOff) {
      hd.ecgRaw = analogRead(PIN_ECG_OUT);
      hd.ecgBuf[hd.ecgBufIdx] = hd.ecgRaw;
      hd.ecgBufIdx = (hd.ecgBufIdx + 1) % 128;
    }
    hd.ecgStatus = classifyECG(hd.ecgBuf, 128);
  }
}

// ─────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  EEPROM.begin(EEPROM_SIZE);
  Wire.begin();

  // GPIO
  pinMode(PIN_BUZZER,   OUTPUT); digitalWrite(PIN_BUZZER, LOW);
  // Navigation tactile buttons
  pinMode(PIN_BTN_UP,   INPUT_PULLUP);
  pinMode(PIN_BTN_DOWN, INPUT_PULLUP);
  pinMode(PIN_BTN_OKAY, INPUT_PULLUP);
  pinMode(PIN_ECG_LO_NEG, INPUT);
  pinMode(PIN_ECG_LO_POS, INPUT);

  // OLED
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 init failed"));
    while (1);
  }
  display.clearDisplay();
  display.display();

  // Startup splash
  oledClear();
  oledPrint(10,  5, 1, "HealthNode v1.0");
  oledPrint(20, 22, 1, "Initialising...");
  oledShow();
  beep(150);
  delay(1200);

  // MLX90614
  if (!mlx.begin()) {
    Serial.println("MLX90614 not found");
  }

  // Decide mode
  if (credentialsStored()) {
    sysMode = MODE_NORMAL;
    String ssid = eepromReadString(EEPROM_SSID_ADDR, 65);
    String pass = eepromReadString(EEPROM_PASS_ADDR, 65);

    oledClear();
    oledPrint(0,  5, 1, "Connecting WiFi");
    oledPrint(0, 20, 1, ssid);
    oledShow();

    WiFi.mode(WIFI_STA);
    // CRITICAL FIX FOR CONGESTED HACKATHON ENVIRONMENTS:
    // Disable Modem Sleep so the radio never turns off, preventing missed beacons.
    // Set PHY mode to 11G which is much more robust against noise than 11N.
    WiFi.setSleepMode(WIFI_NONE_SLEEP);
    WiFi.setPhyMode(WIFI_PHY_MODE_11G);
    WiFi.setAutoReconnect(true);
    WiFi.begin(ssid.c_str(), pass.c_str());

    unsigned long wifiStart = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 15000) {
      delay(300);
      Serial.print(".");
    }

    if (WiFi.status() == WL_CONNECTED) {
      String ip = WiFi.localIP().toString();
      oledClear();
      oledPrint(15,  8, 1, "Connected!");
      oledPrint(0,  24, 1, "IP Address:");
      oledPrint(10, 36, 1, ip);
      oledShow();
      beep(300);
      showingConnectedMsg = true;
      connectedShowMs = millis();
      setupNormalServer();
    } else {
      // WiFi failed → fallback to AP
      EEPROM.write(EEPROM_MAGIC_ADDR, 0);
      EEPROM.commit();
      ESP.restart();
    }
  } else {
    sysMode = MODE_AP_SETUP;
    startAPMode();
  }

  // MAX30100 MUST be initialized after all WiFi and setup delays
  // If started earlier, the 15-second WiFi connection loop will cause its
  // tiny 16-sample FIFO buffer to overflow and permanently crash the I2C bus!
  if (!pox.begin()) {
    Serial.println("MAX30100 init failed");
  } else {
    pox.setIRLedCurrent(MAX30100_LED_CURR_7_6MA);
  }
}

// ─────────────────────────────────────────────────────────────
//  LOOP
// ─────────────────────────────────────────────────────────────
void loop() {
  buzzerTick();
  server.handleClient();   // process HTTP requests
  webSocket.loop();        // process WebSocket frames

  if (sysMode == MODE_AP_SETUP) {
    return;  // AP mode: just serve the setup page
  }

  // ── Read sensors (must run continuously to prevent MAX30100 FIFO overflow) ──
  updateSensors();

  // ── Hide "Connected" splash after 20s ───────────────────
  if (showingConnectedMsg) {
    if (millis() - connectedShowMs >= 20000) {
      showingConnectedMsg = false;
      drawMenuOLED();
    }
    // We intentionally DO NOT return here anymore so that broadcastWS()
    // runs and populates the dashboard immediately instead of waiting 20s!
  }

  // ── Auto-end sensor session when timer expires ──────────
  if (inSensorMode && sensorDuration > 0 &&
      millis() - sensorStartMs >= sensorDuration) {
    deactivateSensor();
    drawMenuOLED();
  }

  // ── Button handling ─────────────────────────────────────
  if (!inSensorMode) {
    if (readButton(btnUp)) {
      beep(40);  // Short click feedback
      menuIndex = (menuIndex - 1 + MENU_COUNT) % MENU_COUNT;
      drawMenuOLED();
    }
    if (readButton(btnDown)) {
      beep(40);  // Short click feedback
      menuIndex = (menuIndex + 1) % MENU_COUNT;
      drawMenuOLED();
    }
    if (readButton(btnOkay)) {
      beep(80);  // Slightly longer confirm beep
      activateSensor((MenuOption)menuIndex);
    }
  } else {
    // In sensor mode: ANY button exits early
    if (readButton(btnUp) || readButton(btnDown) || readButton(btnOkay)) {
      beep(40);  // Short click feedback for exit
      deactivateSensor();
      drawMenuOLED();
    }
  }

  // ── OLED update (non-blocking, 200 ms) ──────────────────
  if (millis() - lastOledUpdate >= 200) {
    lastOledUpdate = millis();
    if (inSensorMode) {
      int secLeft = (sensorDuration > 0)
        ? (int)((sensorDuration - (millis() - sensorStartMs)) / 1000)
        : 0;
      switch ((MenuOption)menuIndex) {
        case MENU_TEMP:      drawTempScreen(secLeft); break;
        case MENU_SPO2:      drawSpo2Screen(secLeft); break;
        case MENU_ECG:       drawECGScreen(secLeft);  break;
        case MENU_DIAGNOSIS: /* handled by web UI */  break;
      }
    }
  }

  // ── WebSocket broadcast (non-blocking, 250 ms) ──────────
  if (millis() - lastWsBroadcast >= 250) {
    lastWsBroadcast = millis();
    broadcastWS();
  }
}

// ─────────────────────────────────────────────────────────────
//  INDEX.HTML  — served from PROGMEM
//  (the actual content lives in index.html; embed it here
//   after compiling with bin2c or paste directly)
// ─────────────────────────────────────────────────────────────
// NOTE: Because the full dashboard HTML is very large for PROGMEM,
// the recommended approach is to serve it from LittleFS (SPIFFS).
// The const below is a placeholder redirect; replace with the full
// HTML string OR use LittleFS as shown in the comment block below.
//
// === LITTLEFS APPROACH (recommended for full index.html) ===
// 1. Install LittleFS plugin for Arduino IDE
// 2. Place index.html in <sketch>/data/ folder
// 3. Upload via Tools > ESP8266 LittleFS Data Upload
// 4. Replace server.on("/", ...) with:
//      server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
//    and add at top of setupNormalServer():
//      LittleFS.begin();
// ===========================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>HealthNode Dashboard</title>
<style>
  /* Minimal inline redirect style */
  body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;
       background:#0d1b2a;font-family:system-ui;color:#e0f0ff;text-align:center;}
  p{color:#78909c;}a{color:#4fc3f7;}
</style>
</head>
<body>
<div>
  <div style="font-size:3rem">🏥</div>
  <h2>HealthNode Connected</h2>
  <p>Please upload <strong>index.html</strong> to LittleFS.<br>
  See firmware comments for instructions.</p>
  <p><a href="/status">View JSON status →</a></p>
</div>
</body>
</html>
)rawliteral";
