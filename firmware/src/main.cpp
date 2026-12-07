#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <ESP32Servo.h>
#include <ArduinoJson.h>
#include "config.h"

HardwareSerial Modem(1);
VL53L0X tofL, tofR;
Servo srv;
SemaphoreHandle_t mx;

struct Telem { float us[4]={-1,-1,-1,-1}, tof[2]={-1,-1}; int soilRaw=0, soil=0;
  double lat=0, lon=0; bool fix=false; int sats=0; float heading=-1; int rssi=0;
  float imuPitch=0, imuRoll=0, imuYaw=0, lux=-1; bool imuOk=false, lightOk=false; } T;
struct Cmd { bool autoMode=false, estop=false; int l=0, r=0, servo=90, rv=-1; } C;
double RT[60][2]; int rtN=0, wp=0;
volatile uint32_t lastOk=0;
bool imuReady=false, imuInitialized=false;
bool lightReady=false;
uint8_t lightAddress=0;
float imuPitch=0, imuRoll=0, imuYaw=0;
uint32_t imuLastMs=0;

// ---------------- modem ----------------
String at(const String& cmd, const char* expect="OK", uint32_t to=2000) {
  if (cmd.length()) { while (Modem.available()) Modem.read(); Modem.println(cmd); }
  String r; uint32_t t = millis();
  while (millis() - t < to) {
    while (Modem.available()) r += (char)Modem.read();
    if (r.indexOf(expect) >= 0) break;
    delay(2);
  }
  return r;
}

bool modemInit() {
  Modem.begin(115200, SERIAL_8N1, MODEM_RX, MODEM_TX);
  if (PIN_PWRKEY >= 0) pinMode(PIN_PWRKEY, OUTPUT);
  bool ok = false;
  for (int i = 0; i < 10 && !ok; i++) { ok = at("AT").indexOf("OK") >= 0; if (!ok) delay(500); }
  if (!ok && PIN_PWRKEY >= 0) { digitalWrite(PIN_PWRKEY, HIGH); delay(600); digitalWrite(PIN_PWRKEY, LOW); delay(7000); ok = at("AT").indexOf("OK") >= 0; }
  if (!ok) return false;
  at("ATE0"); at("AT+CFUN=1");
  for (int i = 0; i < 30; i++) {          // wait for network registration (home or roaming)
    String s = at("AT+CEREG?");
    if (s.indexOf(",1") >= 0 || s.indexOf(",5") >= 0) break;
    delay(1000);
  }
  at("AT+QICSGP=1,1,\"" APN "\",\"\",\"\",1");
  at("AT+QIACT=1", "OK", 15000);
  at("AT+QHTTPCFG=\"contextid\",1");
  at("AT+QHTTPCFG=\"contenttype\",4");     // application/json
  at("AT+QHTTPCFG=\"sslctxid\",1");
  at("AT+QSSLCFG=\"sslversion\",1,4");
  at("AT+QSSLCFG=\"ciphersuite\",1,0xFFFF");
  at("AT+QSSLCFG=\"seclevel\",1,0");       // no cert check; load a CA + seclevel 1 for production
  at("AT+QSSLCFG=\"sni\",1,1");
  at("AT+QGPS=1");
  return true;
}

bool httpPost(const String& body, String& out) {
  String url = String(SERVER_URL) + "?k=" + DEVICE_KEY;
  if (at("AT+QHTTPURL=" + String(url.length()) + ",30", "CONNECT", 3000).indexOf("CONNECT") < 0) return false;
  Modem.print(url); at("", "OK", 3000);
  if (at("AT+QHTTPPOST=" + String(body.length()) + ",30,30", "CONNECT", 3000).indexOf("CONNECT") < 0) return false;
  Modem.print(body);
  String r = at("", "+QHTTPPOST:", 30000);
  if (r.indexOf("+QHTTPPOST: 0,200") < 0) return false;
  r = at("AT+QHTTPREAD=30", "+QHTTPREAD:", 10000);
  int a = r.indexOf("CONNECT"); if (a < 0) return false;
  int s = r.indexOf('{', a), e = r.lastIndexOf('}');
  if (s < 0 || e < s) return false;
  out = r.substring(s, e + 1); return true;
}

double distM(double a, double b, double c, double d) {
  double R = 6371000, p1 = a * DEG_TO_RAD, p2 = c * DEG_TO_RAD, dp = p2 - p1, dl = (d - b) * DEG_TO_RAD;
  double h = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
  return 2 * R * asin(sqrt(h));
}
double bearingTo(double a, double b, double c, double d) {
  double p1 = a * DEG_TO_RAD, p2 = c * DEG_TO_RAD, dl = (d - b) * DEG_TO_RAD;
  double y = sin(dl) * cos(p2), x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl);
  return fmod(atan2(y, x) * RAD_TO_DEG + 360, 360);
}

void readGps() {
  static double pl = 0, po = 0;
  String r = at("AT+QGPSLOC=2", "OK", 1500);   // +QGPSLOC: UTC,lat,lon,hdop,alt,fix,cog,spkm,spkn,date,nsat
  int i = r.indexOf("+QGPSLOC:");
  bool fix = false; double la = 0, lo = 0; int ns = 0;
  if (i >= 0) {
    String f[11]; int n = 0, st = r.indexOf(' ', i) + 1;
    for (int k = st; k <= (int)r.length() && n < 11; k++)
      if (k == (int)r.length() || r[k] == ',' || r[k] == '\r') { f[n++] = r.substring(st, k); st = k + 1; if (k < (int)r.length() && r[k] == '\r') break; }
    if (n >= 11) { la = f[1].toDouble(); lo = f[2].toDouble(); ns = f[10].toInt(); fix = true; }
  }
  int rssi = 0; String cs = at("AT+CSQ"); int q = cs.indexOf("+CSQ: ");
  if (q >= 0) { int v = cs.substring(q + 6).toInt(); rssi = v == 99 ? 0 : -113 + 2 * v; }
  xSemaphoreTake(mx, portMAX_DELAY);
  T.fix = fix; T.sats = ns; T.rssi = rssi;
  if (fix) {
    T.lat = la; T.lon = lo;
    if (pl == 0) { pl = la; po = lo; }
    else if (distM(pl, po, la, lo) > 2.0) { T.heading = bearingTo(pl, po, la, lo); pl = la; po = lo; }
  }
  xSemaphoreGive(mx);
}

void netTask(void*) {
  while (!modemInit()) { Serial.println("modem init failed, retry"); delay(3000); }
  Serial.println("modem ready");
  for (;;) {
    uint32_t t0 = millis();
    readGps();
    Telem t; Cmd c;
    xSemaphoreTake(mx, portMAX_DELAY); t = T; c = C; int w = wp; xSemaphoreGive(mx);
    JsonDocument d;
    for (int i = 0; i < 4; i++) d["us"][i] = t.us[i];
    for (int i = 0; i < 2; i++) d["tof"][i] = t.tof[i];
    d["soil"] = t.soil; d["raw"] = t.soilRaw; d["fix"] = t.fix; d["sats"] = t.sats;
    d["lat"] = serialized(String(t.lat, 7)); d["lon"] = serialized(String(t.lon, 7));
    d["hdg"] = t.heading; d["rssi"] = t.rssi; d["wp"] = w; d["rv"] = c.rv;
    d["imu"]["ok"] = t.imuOk; d["imu"]["pitch"] = t.imuPitch;
    d["imu"]["roll"] = t.imuRoll; d["imu"]["yaw"] = t.imuYaw;
    d["lux"] = t.lux; d["lightOk"] = t.lightOk;
    d["auto"] = c.autoMode; d["estop"] = c.estop; d["servo"] = c.servo; d["up"] = millis() / 1000;
    String body, resp; serializeJson(d, body);
    if (httpPost(body, resp)) {
      JsonDocument j;
      if (!deserializeJson(j, resp)) {
        xSemaphoreTake(mx, portMAX_DELAY);
        C.autoMode = j["mode"] == "auto"; C.estop = j["estop"] | false;
        C.l = j["l"] | 0; C.r = j["r"] | 0; C.servo = j["servo"] | 90;
        if (j["route"].is<JsonArray>()) {
          rtN = 0; for (JsonArray p : j["route"].as<JsonArray>()) if (rtN < 60) { RT[rtN][0] = p[0]; RT[rtN][1] = p[1]; rtN++; }
          wp = 0; C.rv = j["rv"] | 0;
        }
        xSemaphoreGive(mx);
        lastOk = millis();
      }
    } else Serial.println("post failed");
    int rest = POST_MS - (int)(millis() - t0); if (rest > 0) delay(rest);
  }
}

// ---------------- sensors / actuators ----------------
float usRead(int i) {
  digitalWrite(US_TRIG[i], LOW); delayMicroseconds(2);
  digitalWrite(US_TRIG[i], HIGH); delayMicroseconds(10); digitalWrite(US_TRIG[i], LOW);
  unsigned long d = pulseIn(US_ECHO[i], HIGH, 15000);
  return d ? d * 0.0343f / 2 : -1;
}
float tofRead(VL53L0X& s) {
  uint16_t mm = s.readRangeSingleMillimeters();
  return (s.timeoutOccurred() || mm > 1500) ? -1 : mm / 10.0f;
}
bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(0x68); Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool initMpu6050() {
  Wire.beginTransmission(0x68); Wire.write(0x75);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((uint8_t)0x68, (uint8_t)1) != 1) return false;
  if (Wire.read() != 0x68) return false;
  return mpuWrite(0x6B, 0x00) && mpuWrite(0x1A, 0x03) &&
         mpuWrite(0x1B, 0x00) && mpuWrite(0x1C, 0x00);
}
void updateMpu6050() {
  if (!imuReady) return;
  Wire.beginTransmission(0x68); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((uint8_t)0x68, (uint8_t)14) != 14) {
    xSemaphoreTake(mx, portMAX_DELAY); T.imuOk = false; xSemaphoreGive(mx);
    return;
  }
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();
  const float accelRoll = atan2f((float)ay, (float)az) * RAD_TO_DEG;
  const float accelPitch = atan2f(-(float)ax, sqrtf((float)ay * ay + (float)az * az)) * RAD_TO_DEG;
  const uint32_t now = millis();
  float dt = imuLastMs ? (now - imuLastMs) / 1000.0f : 0;
  imuLastMs = now;
  if (!imuInitialized) {
    imuRoll = accelRoll; imuPitch = accelPitch; imuYaw = 0; imuInitialized = true;
  } else if (dt > 0 && dt < 0.5f) {
    imuRoll = 0.98f * (imuRoll + gx / 131.0f * dt) + 0.02f * accelRoll;
    imuPitch = 0.98f * (imuPitch + gy / 131.0f * dt) + 0.02f * accelPitch;
    imuYaw += gz / 131.0f * dt;
  }
  xSemaphoreTake(mx, portMAX_DELAY);
  T.imuPitch = imuPitch; T.imuRoll = imuRoll; T.imuYaw = imuYaw; T.imuOk = true;
  xSemaphoreGive(mx);
}
bool bh1750Command(uint8_t command) {
  Wire.beginTransmission(lightAddress); Wire.write(command);
  return Wire.endTransmission() == 0;
}
bool initBh1750() {
  const uint8_t addresses[] = {0x23, 0x5C};
  for (uint8_t address : addresses) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) { lightAddress = address; break; }
  }
  if (!lightAddress) return false;
  return bh1750Command(0x01) && bh1750Command(0x07) && bh1750Command(0x10);
}
void updateBh1750() {
  static uint32_t lastReadMs=0;
  const uint32_t now=millis();
  if (!lightReady || now-lastReadMs<250) return;
  lastReadMs=now;
  if (Wire.requestFrom(lightAddress,(uint8_t)2)!=2) {
    xSemaphoreTake(mx,portMAX_DELAY); T.lux=-1; T.lightOk=false; xSemaphoreGive(mx);
    return;
  }
  const uint16_t raw=((uint16_t)Wire.read()<<8)|Wire.read();
  xSemaphoreTake(mx,portMAX_DELAY); T.lux=raw/1.2f; T.lightOk=true; xSemaphoreGive(mx);
}
void setM(int rp, int lp, int en, int v) {
  v = constrain(v, -255, 255);
  digitalWrite(en, v != 0); ledcWrite(rp, v > 0 ? v : 0); ledcWrite(lp, v < 0 ? -v : 0);
}
void drive(int l, int r) { setM(L_RPWM, L_LPWM, L_EN, l); setM(R_RPWM, R_LPWM, R_EN, r); }
bool near(float d) { return d > 0 && d < OBST_CM; }

void setup() {
  Serial.begin(115200);
  mx = xSemaphoreCreateMutex();
  int pins[4] = {L_RPWM, L_LPWM, R_RPWM, R_LPWM};
  for (int i = 0; i < 4; i++) ledcAttach(pins[i], 20000, 8);
  pinMode(L_EN, OUTPUT); pinMode(R_EN, OUTPUT); drive(0, 0);
  for (int i = 0; i < 4; i++) { pinMode(US_TRIG[i], OUTPUT); pinMode(US_ECHO[i], INPUT); }
  analogReadResolution(12);
  srv.setPeriodHertz(50); srv.attach(PIN_SERVO, 500, 2400); srv.write(90);
  Wire.begin(I2C_SDA, I2C_SCL);
  pinMode(TOF_XSHUT_L, OUTPUT); pinMode(TOF_XSHUT_R, OUTPUT);
  digitalWrite(TOF_XSHUT_L, LOW); digitalWrite(TOF_XSHUT_R, LOW); delay(20);
  digitalWrite(TOF_XSHUT_L, HIGH); delay(10); tofL.init(); tofL.setAddress(0x30); tofL.setTimeout(100);
  digitalWrite(TOF_XSHUT_R, HIGH); delay(10); tofR.init(); tofR.setAddress(0x31); tofR.setTimeout(100);
  imuReady = initMpu6050();
  Serial.println(imuReady ? "MPU6050 ready" : "MPU6050 not detected");
  lightReady = initBh1750();
  Serial.println(lightReady ? "BH1750 ready" : "BH1750 not detected");
  xTaskCreatePinnedToCore(netTask, "net", 12288, nullptr, 1, nullptr, 0);
}

void loop() {
  static int lastAng = -1;
  float us[4], tof[2];
  for (int i = 0; i < 4; i++) { us[i] = usRead(i); delay(12); }
  tof[0] = tofRead(tofL); tof[1] = tofRead(tofR);
  updateMpu6050();
  updateBh1750();
  int raw = analogRead(PIN_SOIL);
  int pct = constrain(map(raw, SOIL_DRY, SOIL_WET, 0, 100), 0, 100);

  xSemaphoreTake(mx, portMAX_DELAY);
  memcpy(T.us, us, sizeof us); memcpy(T.tof, tof, sizeof tof); T.soilRaw = raw; T.soil = pct;
  Telem t = T; Cmd c = C; int w = wp;
  xSemaphoreGive(mx);

  int l = 0, r = 0;
  bool link = millis() - lastOk < 5000;               // watchdog: stop if LTE link is lost
  if (link && !c.estop) {
    if (!c.autoMode) { l = c.l; r = c.r; }
    else if (t.fix && w < rtN) {
      double d = distM(t.lat, t.lon, RT[w][0], RT[w][1]);
      if (d < WP_RADIUS) { xSemaphoreTake(mx, portMAX_DELAY); wp++; xSemaphoreGive(mx); }
      else if (t.heading < 0) { l = r = 100; }        // creep forward to learn heading from GPS
      else {
        double err = bearingTo(t.lat, t.lon, RT[w][0], RT[w][1]) - t.heading;
        while (err > 180) err -= 360; while (err < -180) err += 360;
        int st = constrain((int)(err * 2.0), -120, 120);
        l = AUTO_SPEED + st; r = AUTO_SPEED - st;
      }
    }
  }
  // obstacle interlock (all modes)
  if (l > 0 && r > 0 && (near(us[0]) || near(tof[0]) || near(tof[1]))) l = r = 0;
  if (l < 0 && r < 0 && near(us[2])) l = r = 0;
  drive(l, r);

  if (c.servo != lastAng) { srv.write(constrain(c.servo, 0, 180)); lastAng = c.servo; }
}
