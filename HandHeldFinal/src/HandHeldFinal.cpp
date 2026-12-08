/* 
 * Project HandHeld - NeuroDrift Controller (with Auto-Pairing & Adafruit IO MQTT)
 * Author: Damien Padilla
 * Date: 12/8/2026
 */

// Include Particle Device OS APIs
#include "Particle.h"
#include "neopixel.h"
#include "Stepper.h"
#include "math.h"
#include "Adafruit_MQTT.h"
#include "Adafruit_MQTT_SPARK.h"
#include "JsonParserGeneratorRK.h"
#include "credentials.h"

SYSTEM_MODE(SEMI_AUTOMATIC);

// --- Pin & Network Definitions ---
const int BOARD_PORT = 8888;
const int HANDHELD_PORT = 8889;
const unsigned long SEND_INTERVAL_MS = 50;
const unsigned long MQTT_INTERVAL_MS = 10000; // 10s interval keeps total writes safely under 30/min

// --- MPU-6050 Constants ---
const float CONFACTOR = 0.0000612061f;
const byte MPU_ADDR = 0x68;

// --- Objects ---
Adafruit_NeoPixel statusLed(1, SPI1, WS2812B);
UDP udp;
TCPClient theClient;

// --- Adafruit IO MQTT Setup ---
Adafruit_MQTT_SPARK mqtt(&theClient, AIO_SERVER, AIO_SERVERPORT, AIO_USERNAME, AIO_KEY);
Adafruit_MQTT_Publish handheldXYFeed = Adafruit_MQTT_Publish(&mqtt, AIO_USERNAME "/feeds/handheld");

// Starts with broadcast discovery on ddciot, then locks onto board's exact IP once it replies
IPAddress boardIP(255, 255, 255, 255);
bool lockedBoardIP = false;
// --- Sensor & Target State ---
float ax = 0.0f;
float ay = 0.0f;
bool onTarget = false;
unsigned long lastSend = 0;
unsigned long lastMqttPublish = 0;
unsigned long lastMqttRetry = 0;

// --- Forward Declarations ---
void MQTT_connect();
bool MQTT_ping();
void publishTelemetryMqtt();

// --- Wake Up MPU-6050 ---
void initMpu6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake up MPU-6050
  Wire.endTransmission(true);
}

// --- Read X/Y Tilt From MPU-6050 ---
void readAccelXY() {
  byte xh, xl, yh, yl, zh, zl;
  int16_t rawX, rawY, rawZ;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6, true);

  if (Wire.available() < 6) {
    return;
  }

  xh = Wire.read();
  xl = Wire.read();
  yh = Wire.read();
  yl = Wire.read();
  zh = Wire.read();
  zl = Wire.read();

  rawX = (int16_t)((xh << 8) | xl);
  rawY = (int16_t)((yh << 8) | yl);
  rawZ = (int16_t)((zh << 8) | zl);

  ax = CONFACTOR * rawX;
  ay = CONFACTOR * rawY;
  (void)rawZ;
}

// --- Set D2 NeoPixel (Red = Off Target, Green = On Target, Blue = Connecting Wi-Fi) ---
void setTargetLed(bool isOnTarget) {
  if (isOnTarget) {
    statusLed.setPixelColor(0, statusLed.Color(0, 200, 0)); // Green = on target!
  } else {
    statusLed.setPixelColor(0, statusLed.Color(200, 0, 0)); // Red = off target
  }
  statusLed.show();
}

// --- Build Local Subnet Broadcast Address (e.g., 10.x.x.255 on ddciot) ---
IPAddress getSubnetBroadcast() {
  IPAddress local = WiFi.localIP();
  if (local[0] == 0) {
    return IPAddress(255, 255, 255, 255);
  }
  return IPAddress(local[0], local[1], local[2], 255);
}

// --- Full Wi-Fi & Saved Credentials Diagnostic ---
void getWiFi() {
  WiFiAccessPoint ap[10];
  int sectype, cytype, found;
  byte mac[6];
  String security[6] = {
      "WLAN_SEC_UNSEC", "WLAN_SEC_WEP", "WLAN_SEC_WPA",
      "WLAN_SEC_WPA2", "WLAN_SEC_WPA_ENTERPRISE", "WLAN_SEC_WPA2_ENTERPRISE"
  };
  String cypher[4] = {
      "N/A", "WLAN_CIPHER_AES", "WLAN_CIPHER_TKIP", "WLAN_CIPHER_AES_TKIP"
  };

  Serial.printf("Scan Photon 2 for WiFi Information \n");
  Serial.printf("ip address: %s \n", WiFi.localIP().toString().c_str());

  WiFi.macAddress(mac);
  Serial.printf("mac: %02X:%02X:%02X:%02X:%02X:%02X \n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  found = WiFi.getCredentials(ap, 5);
  Serial.printf("Credentials for %d Access Points Found \n", found);

  for (int i = 0; i < found; i++) {
    sectype = (int)ap[i].security;
    cytype = (int)ap[i].cipher;
    for (int j = 0; j < 6; j++) {
      mac[j] = ap[i].bssid[j];
    }
    Serial.printf("AP%d ssid: %s \n", i, ap[i].ssid);
    Serial.printf("AP%d mac: %02X:%02X:%02X:%02X:%02X:%02X \n",
                  i, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    Serial.printf("AP%d security: %d (security %s) \n",
                  i, sectype, security[sectype].c_str());
    Serial.printf("AP%d cipher: %d (cipher %s) \n\n",
                  i, cytype, cypher[cytype].c_str());
  }
}

// --- Send X/Y Tilt Over Wi-Fi UDP to Board ---
void sendTiltUdp() {
  if (!WiFi.ready()) {
    return;
  }

  char payload[48];
  snprintf(payload, sizeof(payload), "TILT:%.3f,%.3f", ax, ay);

  if (lockedBoardIP) {
    // Direct unicast once paired
    udp.beginPacket(boardIP, BOARD_PORT);
    udp.write(reinterpret_cast<const uint8_t*>(payload), strlen(payload));
    udp.endPacket();
  } else {
    // Send to both subnet broadcast and global broadcast until NeoBoard replies
    udp.beginPacket(getSubnetBroadcast(), BOARD_PORT);
    udp.write(reinterpret_cast<const uint8_t*>(payload), strlen(payload));
    udp.endPacket();

    udp.beginPacket(IPAddress(255, 255, 255, 255), BOARD_PORT);
    udp.write(reinterpret_cast<const uint8_t*>(payload), strlen(payload));
    udp.endPacket();
  }
}

// --- Listen for HIT:1 / HIT:0 Replies From Board ---
void checkBoardReplyUdp() {
  int packetSize = udp.parsePacket();
  if (packetSize <= 0) {
    return;
  }

  // Lock onto the board's exact IP once it responds
  if (!lockedBoardIP) {
    boardIP = udp.remoteIP();
    lockedBoardIP = true;
    Serial.printf("Paired with NeoBoard at IP: %s\n", boardIP.toString().c_str());
  }

  char buf[32];
  int len = udp.read(buf, sizeof(buf) - 1);
  if (len <= 0) {
    return;
  }
  buf[len] = '\0';

  String msg(buf);
  msg.trim();

  if (msg == "HIT:1") {
    onTarget = true;
    setTargetLed(true);  // Turn D2 NeoPixel GREEN when on target!
  } else if (msg == "HIT:0") {
    onTarget = false;
    setTargetLed(false); // Turn D2 NeoPixel RED when off target
  }
}

// --- Non-Blocking MQTT Connection ---
void MQTT_connect() {
  if (!WiFi.ready() || mqtt.connected()) {
    return;
  }

  unsigned long now = millis();
  if (now - lastMqttRetry < 5000) {
    return;
  }
  lastMqttRetry = now;

  Serial.printf("Connecting to MQTT... ");
  int8_t ret = mqtt.connect();
  if (ret != 0) {
    Serial.printf("Error Code %s\n", mqtt.connectErrorString(ret));
    Serial.printf("Retrying MQTT connection in 5 seconds...\n");
    mqtt.disconnect();
  } else {
    Serial.printf("MQTT Connected!\n");
  }
}

// --- Keep MQTT Alive ---
bool MQTT_ping() {
  static unsigned long lastPing = 0;
  bool pingStatus = true;

  if (!mqtt.connected()) {
    return false;
  }

  if ((millis() - lastPing) > 120000) {
    Serial.printf("Pinging MQTT \n");
    pingStatus = mqtt.ping();
    if (!pingStatus) {
      Serial.printf("Disconnecting \n");
      mqtt.disconnect();
    }
    lastPing = millis();
  }
  return pingStatus;
}

// --- Publish X and Y Axis Values to Adafruit IO "handheld" Feed ---
void publishTelemetryMqtt() {
  if (!mqtt.connected()) {
    return;
  }

  if (mqtt.Update()) {
    JsonWriterStatic<128> jw;
    {
      JsonWriterAutoObject obj(&jw);
      jw.insertKeyValue("x", ax);
      jw.insertKeyValue("y", ay);
    }
    handheldXYFeed.publish(jw.getBuffer());
    Serial.printf("Published X/Y to handheld feed: %s\n", jw.getBuffer());
  }
}

void setup() {
  Serial.begin(115200);
  System.disableFeature(FEATURE_ETHERNET_DETECTION);
  Wire.begin();
  initMpu6050();

  statusLed.begin();
  statusLed.setBrightness(40);
  statusLed.setPixelColor(0, statusLed.Color(0, 0, 180)); // Blue while connecting to ddciot
  statusLed.show();

  WiFi.on();
  WiFi.setCredentials("ddciot"); // Ensures ddciot is registered if not already saved
  WiFi.connect();
  waitFor(WiFi.ready, 15000);

  if (WiFi.ready()) {
    udp.begin(HANDHELD_PORT);
    getWiFi();
    setTargetLed(false); // Connected -> Red until on target
    MQTT_connect();
  }
}

void loop() {
  if (!WiFi.ready() && !WiFi.connecting()) {
    WiFi.connect();
  }

  readAccelXY();
  checkBoardReplyUdp();

  unsigned long now = millis();

  // Fast 50ms UDP update to game board
  if (now - lastSend >= SEND_INTERVAL_MS) {
    lastSend = now;
    sendTiltUdp();
  }

  // Maintain MQTT connection & publish X/Y every 10s
  MQTT_connect();
  MQTT_ping();

  if (now - lastMqttPublish >= MQTT_INTERVAL_MS) {
    lastMqttPublish = now;
    publishTelemetryMqtt();
  }
}
