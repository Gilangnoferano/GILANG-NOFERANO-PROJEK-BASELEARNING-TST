/*
  PROJECT: Monitoring Kualitas dan Level Air Tandon - Kelompok B
  Board  : ESP32-S3 Dev Module (N16R8)
  IDE    : Arduino IDE

  PIN:
    AUTO/MANUAL button : GPIO1  -> button to GND
    Pump ON button     : GPIO2  -> button to GND
    pH analog          : GPIO4  -> through voltage divider / signal conditioner
    TDS analog         : GPIO5  -> signal must be <= 3.3V
    Turbidity analog   : GPIO6  -> signal must be <= 3.3V
    DS18B20 data       : GPIO7  -> 4.7k pull-up to 3.3V
    LCD + DS3231 SDA   : GPIO17
    LCD + DS3231 SCL   : GPIO18
    JSN-SR04T TRIG     : GPIO15
    JSN-SR04T ECHO     : GPIO16 -> voltage divider if module ECHO is 5V
    Relay IN           : GPIO10
    Green LED          : GPIO39 -> 220 ohm resistor
    Buzzer             : GPIO40 -> transistor driver if required
    Pump OFF button    : GPIO42 -> button to GND
    Red LED            : GPIO47 -> 220 ohm resistor

  IMPORTANT:
  - Relay module 5V is assumed ACTIVE-LOW. If your relay is ACTIVE-HIGH,
    change RELAY_ACTIVE_LOW to false.
  - Never connect 5V analog signals directly to ESP32 pins.
  - Do not connect mains voltage to ESP32. AC pump wiring must be done
    with MCB protection and by a qualified person.
  - This firmware provides a local AP dashboard. Cloud IoT credentials
    are not supplied, so cloud service integration is not enabled here.
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <RTClib.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>

// ---------------- PIN CONFIGURATION ----------------
#define PIN_BUTTON_MODE   1
#define PIN_BUTTON_ON     2
#define PIN_PH            4
#define PIN_TDS           5
#define PIN_TURBIDITY     6
#define PIN_DS18B20       7
#define PIN_JSN_TRIG      15
#define PIN_JSN_ECHO      16
#define PIN_RELAY         10
#define PIN_LED_GREEN     39
#define PIN_BUZZER        40
#define PIN_BUTTON_OFF    42
#define PIN_LED_RED       47
#define PIN_I2C_SDA       17
#define PIN_I2C_SCL       18

// ---------------- HARDWARE SETTINGS ----------------
const bool RELAY_ACTIVE_LOW = true;
const uint8_t LCD_ADDRESS = 0x27;       // Change to 0x3F if your LCD uses that address
const uint8_t LCD_COLUMNS = 20;
const uint8_t LCD_ROWS = 4;

LiquidCrystal_I2C lcd(LCD_ADDRESS, LCD_COLUMNS, LCD_ROWS);
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18b20(&oneWire);
RTC_DS3231 rtc;
WebServer server(80);
Preferences prefs;

// ---------------- DEFAULT CONFIGURATION ----------------
// Edit these values to match the real tank and calibration results.
struct Config {
  float tankHeightCm = 150.0;       // bottom to sensor reference point
  float tankLengthCm = 100.0;
  float tankWidthCm = 100.0;
  float pumpOnPercent = 25.0;       // pump ON when level is at/below this
  float pumpOffPercent = 90.0;      // pump OFF when level reaches this
  float dryRunPercent = 8.0;        // stop pump if water falls below this
  float maxPumpMinutes = 20.0;      // maximum continuous pump ON time
  float phMin = 6.5;
  float phMax = 8.5;
  float tdsMax = 500.0;
  float turbidityMax = 25.0;
  float phSlope = 1.0;              // calibrate using pH 4 and pH 7 buffers
  float phOffset = 0.0;
  float tdsFactor = 1.0;            // calibrate against a reference TDS meter
  float turbidityClearVoltage = 3.0; // calibration reference; adjust to your sensor
  float turbidityFactor = 1000.0;    // indicative conversion factor; calibrate
} cfg;

struct SensorData {
  float distanceCm = NAN;
  float levelCm = NAN;
  float levelPercent = NAN;
  float volumeLiters = NAN;
  float ph = NAN;
  float tds = NAN;
  float turbidity = NAN;
  float temperatureC = NAN;
  String quality = "Membaca...";
  bool sensorFault = false;
} data;

enum OperatingMode { MODE_AUTO, MODE_MANUAL };
OperatingMode mode = MODE_AUTO;

bool pumpOn = false;
bool manualPumpRequest = false;
bool rtcAvailable = false;
bool dsAvailable = false;

unsigned long lastSensorRead = 0;
unsigned long lastLcdUpdate = 0;
unsigned long lastWebUpdate = 0;
unsigned long pumpStartedAt = 0;
unsigned long lastButtonMode = 0;
unsigned long lastButtonOn = 0;
unsigned long lastButtonOff = 0;
unsigned long lastBuzzerToggle = 0;
bool buzzerState = false;

const unsigned long SENSOR_INTERVAL_MS = 2000;
const unsigned long LCD_INTERVAL_MS = 1000;
const unsigned long BUTTON_DEBOUNCE_MS = 250;

// ---------------- GENERAL HELPERS ----------------
float readAnalogAverage(uint8_t pin, uint8_t samples = 20) {
  uint32_t total = 0;
  for (uint8_t i = 0; i < samples; i++) {
    total += analogRead(pin);
    delay(2);
  }
  return (float)total / samples;
}

float adcVoltage(uint8_t pin) {
  float raw = readAnalogAverage(pin);
  return raw * 3.3f / 4095.0f;
}

float readDistanceCm() {
  const uint8_t samples = 5;
  float readings[samples];
  uint8_t valid = 0;

  for (uint8_t i = 0; i < samples; i++) {
    digitalWrite(PIN_JSN_TRIG, LOW);
    delayMicroseconds(3);
    digitalWrite(PIN_JSN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_JSN_TRIG, LOW);

    unsigned long duration = pulseIn(PIN_JSN_ECHO, HIGH, 30000UL);
    if (duration > 0) {
      float cm = duration * 0.0343f / 2.0f;
      if (cm >= 20.0f && cm <= 500.0f) readings[valid++] = cm;
    }
    delay(30);
  }

  if (valid == 0) return NAN;

  // Simple median sort
  for (uint8_t i = 0; i < valid; i++) {
    for (uint8_t j = i + 1; j < valid; j++) {
      if (readings[j] < readings[i]) {
        float t = readings[i]; readings[i] = readings[j]; readings[j] = t;
      }
    }
  }
  return readings[valid / 2];
}

float readPH() {
  // Generic analog conversion. Must be calibrated with pH 4 and pH 7 buffers.
  float voltage = adcVoltage(PIN_PH);
  float rawPH = 7.0f + (2.5f - voltage) * 3.5f;
  return constrain(rawPH * cfg.phSlope + cfg.phOffset, 0.0f, 14.0f);
}

float readTDS(float temperatureC) {
  // Generic TDS analog conversion. Calibrate cfg.tdsFactor using a reference meter.
  float voltage = adcVoltage(PIN_TDS);
  float compensation = 1.0f + 0.02f * (temperatureC - 25.0f);
  if (compensation < 0.5f) compensation = 0.5f;
  float compensatedVoltage = voltage / compensation;
  float ppm = (133.42f * pow(compensatedVoltage, 3)
             - 255.86f * pow(compensatedVoltage, 2)
             + 857.39f * compensatedVoltage) * 0.5f;
  return max(0.0f, ppm * cfg.tdsFactor);
}

float readTurbidity() {
  // Indicative conversion only. Calibrate against clear/turbid reference samples.
  float voltage = adcVoltage(PIN_TURBIDITY);
  float ntu = (cfg.turbidityClearVoltage - voltage) * cfg.turbidityFactor;
  return constrain(ntu, 0.0f, 3000.0f);
}

void readSensors() {
  data.distanceCm = readDistanceCm();

  ds18b20.requestTemperatures();
  float temp = ds18b20.getTempCByIndex(0);
  if (temp != DEVICE_DISCONNECTED_C && temp > -50 && temp < 125) {
    data.temperatureC = temp;
    dsAvailable = true;
  } else {
    data.temperatureC = 25.0f; // fallback for TDS compensation only
    dsAvailable = false;
  }

  data.ph = readPH();
  data.tds = readTDS(data.temperatureC);
  data.turbidity = readTurbidity();

  if (!isnan(data.distanceCm)) {
    data.levelCm = constrain(cfg.tankHeightCm - data.distanceCm, 0.0f, cfg.tankHeightCm);
    data.levelPercent = 100.0f * data.levelCm / cfg.tankHeightCm;
    data.volumeLiters = (cfg.tankLengthCm * cfg.tankWidthCm * data.levelCm) / 1000.0f;
  } else {
    data.levelCm = data.levelPercent = data.volumeLiters = NAN;
  }

  data.sensorFault = isnan(data.distanceCm) || !dsAvailable;
  bool phOk = data.ph >= cfg.phMin && data.ph <= cfg.phMax;
  bool tdsOk = data.tds <= cfg.tdsMax;
  bool turbidityOk = data.turbidity <= cfg.turbidityMax;

  if (phOk && tdsOk && turbidityOk) data.quality = "Layak";
  else if ((data.ph >= cfg.phMin - 0.5f && data.ph <= cfg.phMax + 0.5f) &&
           data.tds <= cfg.tdsMax * 1.25f &&
           data.turbidity <= cfg.turbidityMax * 1.5f) data.quality = "Perhatian";
  else data.quality = "Tidak Layak";
}

// ---------------- PUMP CONTROL ----------------
void writeRelay(bool on) {
  if (RELAY_ACTIVE_LOW) digitalWrite(PIN_RELAY, on ? LOW : HIGH);
  else digitalWrite(PIN_RELAY, on ? HIGH : LOW);
}

void setPump(bool on) {
  if (on && !pumpOn) pumpStartedAt = millis();
  if (!on) manualPumpRequest = false;
  pumpOn = on;
  writeRelay(pumpOn);
}

void pumpControl() {
  if (isnan(data.levelPercent)) {
    setPump(false);
    return;
  }

  // Independent safety: stop if the water source/tank level is critically low.
  if (pumpOn && data.levelPercent <= cfg.dryRunPercent) {
    setPump(false);
    return;
  }

  if (pumpOn && (millis() - pumpStartedAt) >= (unsigned long)(cfg.maxPumpMinutes * 60000.0f)) {
    setPump(false);
    return;
  }

  if (mode == MODE_AUTO) {
    if (data.levelPercent <= cfg.pumpOnPercent) setPump(true);
    else if (data.levelPercent >= cfg.pumpOffPercent) setPump(false);
  } else {
    if (manualPumpRequest) setPump(true);
    // Manual OFF is handled by the physical button or web control.
  }
}

// ---------------- BUTTONS ----------------
void handleButtons() {
  unsigned long now = millis();

  if (digitalRead(PIN_BUTTON_MODE) == LOW && now - lastButtonMode > BUTTON_DEBOUNCE_MS) {
    mode = (mode == MODE_AUTO) ? MODE_MANUAL : MODE_AUTO;
    manualPumpRequest = false;
    if (mode == MODE_AUTO) setPump(false); // let auto logic decide on next cycle
    lastButtonMode = now;
  }

  if (digitalRead(PIN_BUTTON_ON) == LOW && now - lastButtonOn > BUTTON_DEBOUNCE_MS) {
    if (mode == MODE_MANUAL && !isnan(data.levelPercent) && data.levelPercent > cfg.dryRunPercent) {
      manualPumpRequest = true;
      setPump(true);
    }
    lastButtonOn = now;
  }

  if (digitalRead(PIN_BUTTON_OFF) == LOW && now - lastButtonOff > BUTTON_DEBOUNCE_MS) {
    manualPumpRequest = false;
    setPump(false);
    lastButtonOff = now;
  }
}

// ---------------- LCD ----------------
void updateLCD() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Level:");
  if (isnan(data.levelPercent)) lcd.print("Error");
  else {
    lcd.print(data.levelPercent, 1);
    lcd.print("% ");
    lcd.print(data.volumeLiters, 0);
    lcd.print("L");
  }

  lcd.setCursor(0, 1);
  lcd.print("pH:");
  lcd.print(data.ph, 1);
  lcd.print(" TDS:");
  lcd.print(data.tds, 0);

  lcd.setCursor(0, 2);
  lcd.print("NTU:");
  lcd.print(data.turbidity, 0);
  lcd.print(" T:");
  if (dsAvailable) lcd.print(data.temperatureC, 1);
  else lcd.print("--");
  lcd.print("C");

  lcd.setCursor(0, 3);
  lcd.print(mode == MODE_AUTO ? "AUTO " : "MANUAL ");
  lcd.print("PUMP:");
  lcd.print(pumpOn ? "ON " : "OFF");
  lcd.print(" ");
  lcd.print(data.quality.substring(0, 5));
}

// ---------------- ALARM / INDICATORS ----------------
void updateIndicators() {
  bool badWater = data.quality == "Tidak Layak";
  bool lowLevel = !isnan(data.levelPercent) && data.levelPercent <= cfg.pumpOnPercent;
  digitalWrite(PIN_LED_GREEN, pumpOn ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, (badWater || lowLevel || data.sensorFault) ? HIGH : LOW);

  if (badWater || data.sensorFault) {
    if (millis() - lastBuzzerToggle >= 500) {
      buzzerState = !buzzerState;
      digitalWrite(PIN_BUZZER, buzzerState ? HIGH : LOW);
      lastBuzzerToggle = millis();
    }
  } else {
    buzzerState = false;
    digitalWrite(PIN_BUZZER, LOW);
  }
}

// ---------------- CONFIG SAVE / LOAD ----------------
void loadConfig() {
  prefs.begin("tandon", true);
  cfg.tankHeightCm = prefs.getFloat("height", cfg.tankHeightCm);
  cfg.tankLengthCm = prefs.getFloat("length", cfg.tankLengthCm);
  cfg.tankWidthCm = prefs.getFloat("width", cfg.tankWidthCm);
  cfg.pumpOnPercent = prefs.getFloat("onpct", cfg.pumpOnPercent);
  cfg.pumpOffPercent = prefs.getFloat("offpct", cfg.pumpOffPercent);
  cfg.dryRunPercent = prefs.getFloat("drypct", cfg.dryRunPercent);
  cfg.maxPumpMinutes = prefs.getFloat("maxmin", cfg.maxPumpMinutes);
  cfg.phMin = prefs.getFloat("phmin", cfg.phMin);
  cfg.phMax = prefs.getFloat("phmax", cfg.phMax);
  cfg.tdsMax = prefs.getFloat("tdsmax", cfg.tdsMax);
  cfg.turbidityMax = prefs.getFloat("ntumax", cfg.turbidityMax);
  cfg.phSlope = prefs.getFloat("phslp", cfg.phSlope);
  cfg.phOffset = prefs.getFloat("phoff", cfg.phOffset);
  cfg.tdsFactor = prefs.getFloat("tdsf", cfg.tdsFactor);
  cfg.turbidityClearVoltage = prefs.getFloat("ntuv", cfg.turbidityClearVoltage);
  cfg.turbidityFactor = prefs.getFloat("ntuf", cfg.turbidityFactor);
  prefs.end();
}

void saveConfig() {
  prefs.begin("tandon", false);
  prefs.putFloat("height", cfg.tankHeightCm);
  prefs.putFloat("length", cfg.tankLengthCm);
  prefs.putFloat("width", cfg.tankWidthCm);
  prefs.putFloat("onpct", cfg.pumpOnPercent);
  prefs.putFloat("offpct", cfg.pumpOffPercent);
  prefs.putFloat("drypct", cfg.dryRunPercent);
  prefs.putFloat("maxmin", cfg.maxPumpMinutes);
  prefs.putFloat("phmin", cfg.phMin);
  prefs.putFloat("phmax", cfg.phMax);
  prefs.putFloat("tdsmax", cfg.tdsMax);
  prefs.putFloat("ntumax", cfg.turbidityMax);
  prefs.putFloat("phslp", cfg.phSlope);
  prefs.putFloat("phoff", cfg.phOffset);
  prefs.putFloat("tdsf", cfg.tdsFactor);
  prefs.putFloat("ntuv", cfg.turbidityClearVoltage);
  prefs.putFloat("ntuf", cfg.turbidityFactor);
  prefs.end();
}

// ---------------- LOCAL WEB DASHBOARD ----------------
String pageHtml() {
  String html = R"HTML(
<!doctype html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Monitoring Tandon</title>
<style>
body{font-family:Arial;background:#eef2f5;margin:0;padding:18px;color:#18212b}
main{max-width:760px;margin:auto}.card{background:white;border-radius:12px;padding:16px;margin:12px 0;box-shadow:0 2px 8px #0001}
h2{margin-top:0}.grid{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}
.item{background:#f4f7fa;padding:12px;border-radius:8px}.v{font-size:1.4em;font-weight:bold}
button{padding:12px 18px;border:0;border-radius:8px;background:#1769aa;color:white;margin:4px}
input{width:100%;padding:9px;margin:5px 0 12px;box-sizing:border-box}
small{color:#586575}@media(max-width:480px){.grid{grid-template-columns:1fr}}
</style></head><body><main><div class="card"><h2>Monitoring Kualitas & Level Air</h2>
<div id="status">Mengambil data...</div></div>
<div class="card"><h3>Kontrol Pompa</h3>
<button onclick="fetch('/mode?set=auto')">AUTO</button>
<button onclick="fetch('/mode?set=manual')">MANUAL</button>
<button onclick="fetch('/pump?set=on')">POMPA ON</button>
<button onclick="fetch('/pump?set=off')">POMPA OFF</button>
<p><small>Pompa ON manual hanya diizinkan jika level di atas batas dry-run.</small></p></div>
<div class="card"><h3>Pengaturan</h3><form action="/config" method="get">
<label>Tinggi tandon (cm)</label><input name="height" type="number" step="0.1">
<label>Panjang tandon (cm)</label><input name="length" type="number" step="0.1">
<label>Lebar tandon (cm)</label><input name="width" type="number" step="0.1">
<label>Batas pompa ON (%)</label><input name="onpct" type="number" step="0.1">
<label>Batas pompa OFF (%)</label><input name="offpct" type="number" step="0.1">
<label>Batas dry-run (%)</label><input name="drypct" type="number" step="0.1">
<label>Maksimum pompa ON (menit)</label><input name="maxmin" type="number" step="0.1">
<label>pH minimum</label><input name="phmin" type="number" step="0.1">
<label>pH maksimum</label><input name="phmax" type="number" step="0.1">
<label>TDS maksimum (ppm)</label><input name="tdsmax" type="number" step="1">
<label>Turbidity maksimum (NTU)</label><input name="ntumax" type="number" step="1">
<button type="submit">Simpan Pengaturan</button></form></div>
<script>
async function refresh(){try{let r=await fetch('/data');let d=await r.json();
document.getElementById('status').innerHTML=
'<div class="grid">'+
'<div class="item">Level<div class="v">'+d.level+' %</div>'+d.liters+' liter</div>'+
'<div class="item">Jarak<div class="v">'+d.distance+' cm</div></div>'+
'<div class="item">pH<div class="v">'+d.ph+'</div></div>'+
'<div class="item">TDS<div class="v">'+d.tds+' ppm</div></div>'+
'<div class="item">Kekeruhan<div class="v">'+d.ntu+' NTU</div></div>'+
'<div class="item">Suhu<div class="v">'+d.temp+' C</div></div>'+
'<div class="item">Kualitas<div class="v">'+d.quality+'</div></div>'+
'<div class="item">Pompa<div class="v">'+d.pump+'</div>'+d.mode+'</div></div>';
}catch(e){document.getElementById('status').innerText='Koneksi terputus';}}
refresh();setInterval(refresh,2000);
</script></main></body></html>
)HTML";
  return html;
}

String numberOrNull(float v, uint8_t decimals = 1) {
  if (isnan(v)) return "null";
  return String(v, decimals);
}

void setupWebServer() {
  server.on("/", HTTP_GET, []() { server.send(200, "text/html", pageHtml()); });

  server.on("/data", HTTP_GET, []() {
    String json = "{";
    json += "\"distance\":" + numberOrNull(data.distanceCm, 1) + ",";
    json += "\"level\":" + numberOrNull(data.levelPercent, 1) + ",";
    json += "\"liters\":" + numberOrNull(data.volumeLiters, 1) + ",";
    json += "\"ph\":" + numberOrNull(data.ph, 2) + ",";
    json += "\"tds\":" + numberOrNull(data.tds, 0) + ",";
    json += "\"ntu\":" + numberOrNull(data.turbidity, 0) + ",";
    json += "\"temp\":" + numberOrNull(data.temperatureC, 1) + ",";
    json += "\"quality\":\"" + data.quality + "\",";
    json += "\"pump\":\"" + String(pumpOn ? "ON" : "OFF") + "\",";
    json += "\"mode\":\"" + String(mode == MODE_AUTO ? "AUTO" : "MANUAL") + "\"}";
    server.send(200, "application/json", json);
  });

  server.on("/mode", HTTP_GET, []() {
    if (server.hasArg("set")) {
      mode = server.arg("set") == "manual" ? MODE_MANUAL : MODE_AUTO;
      manualPumpRequest = false;
      if (mode == MODE_AUTO) setPump(false);
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/pump", HTTP_GET, []() {
    if (server.hasArg("set")) {
      if (server.arg("set") == "off") {
        manualPumpRequest = false;
        setPump(false);
      } else if (mode == MODE_MANUAL && !isnan(data.levelPercent) &&
                 data.levelPercent > cfg.dryRunPercent) {
        manualPumpRequest = true;
        setPump(true);
      }
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/config", HTTP_GET, []() {
    if (server.hasArg("height")) cfg.tankHeightCm = server.arg("height").toFloat();
    if (server.hasArg("length")) cfg.tankLengthCm = server.arg("length").toFloat();
    if (server.hasArg("width")) cfg.tankWidthCm = server.arg("width").toFloat();
    if (server.hasArg("onpct")) cfg.pumpOnPercent = server.arg("onpct").toFloat();
    if (server.hasArg("offpct")) cfg.pumpOffPercent = server.arg("offpct").toFloat();
    if (server.hasArg("drypct")) cfg.dryRunPercent = server.arg("drypct").toFloat();
    if (server.hasArg("maxmin")) cfg.maxPumpMinutes = server.arg("maxmin").toFloat();
    if (server.hasArg("phmin")) cfg.phMin = server.arg("phmin").toFloat();
    if (server.hasArg("phmax")) cfg.phMax = server.arg("phmax").toFloat();
    if (server.hasArg("tdsmax")) cfg.tdsMax = server.arg("tdsmax").toFloat();
    if (server.hasArg("ntumax")) cfg.turbidityMax = server.arg("ntumax").toFloat();

    cfg.tankHeightCm = max(1.0f, cfg.tankHeightCm);
    cfg.tankLengthCm = max(1.0f, cfg.tankLengthCm);
    cfg.tankWidthCm = max(1.0f, cfg.tankWidthCm);
    cfg.pumpOnPercent = constrain(cfg.pumpOnPercent, 0.0f, 99.0f);
    cfg.pumpOffPercent = constrain(cfg.pumpOffPercent, cfg.pumpOnPercent + 1.0f, 100.0f);
    cfg.dryRunPercent = constrain(cfg.dryRunPercent, 0.0f, cfg.pumpOnPercent);
    cfg.maxPumpMinutes = max(0.1f, cfg.maxPumpMinutes);
    saveConfig();
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.begin();
}

// ---------------- SETUP ----------------
void setup() {
  // Set relay OFF as early as possible to keep pump safe during startup.
  pinMode(PIN_RELAY, OUTPUT);
  writeRelay(false);

  pinMode(PIN_BUTTON_MODE, INPUT_PULLUP);
  pinMode(PIN_BUTTON_ON, INPUT_PULLUP);
  pinMode(PIN_BUTTON_OFF, INPUT_PULLUP);

  pinMode(PIN_JSN_TRIG, OUTPUT);
  pinMode(PIN_JSN_ECHO, INPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  digitalWrite(PIN_JSN_TRIG, LOW);
  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_LED_RED, LOW);
  digitalWrite(PIN_BUZZER, LOW);

  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("MONITORING TANDON");
  lcd.setCursor(0, 1);
  lcd.print("Starting system...");

  ds18b20.begin();
  rtcAvailable = rtc.begin();

  loadConfig();

  // Local access point for setup and monitoring.
  WiFi.mode(WIFI_AP);
  WiFi.softAP("TANDON-KELOMPOK-B", "tandon123");
  setupWebServer();

  // Initial sensor reading; pump remains OFF after reset.
  setPump(false);
  readSensors();
  updateLCD();

  Serial.println();
  Serial.println("Monitoring Tandon siap.");
  Serial.print("WiFi AP: TANDON-KELOMPOK-B | Password: tandon123");
  Serial.print(" | IP: ");
  Serial.println(WiFi.softAPIP());
}

// ---------------- MAIN LOOP ----------------
void loop() {
  server.handleClient();
  handleButtons();

  unsigned long now = millis();

  if (now - lastSensorRead >= SENSOR_INTERVAL_MS) {
    lastSensorRead = now;
    readSensors();
    pumpControl();
    updateIndicators();

    Serial.print("Level: "); Serial.print(data.levelPercent);
    Serial.print("% | pH: "); Serial.print(data.ph);
    Serial.print(" | TDS: "); Serial.print(data.tds);
    Serial.print(" | NTU: "); Serial.print(data.turbidity);
    Serial.print(" | Temp: "); Serial.print(data.temperatureC);
    Serial.print(" | Pump: "); Serial.println(pumpOn ? "ON" : "OFF");
  }

  if (now - lastLcdUpdate >= LCD_INTERVAL_MS) {
    lastLcdUpdate = now;
    updateLCD();
  }
}
