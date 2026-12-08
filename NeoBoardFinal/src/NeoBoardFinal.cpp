/* 
 * Project NeoBoard - Driving Edition (Zigzag Matrix)
 * Author: Damien padilla
 * Date: 12/3/2026
 */

// Include Particle Device OS APIs
#include "Particle.h"
#include "neopixel.h"
#include "Stepper.h"
#include "Adafruit_ILI9341.h"
#include "math.h"

SYSTEM_MODE(SEMI_AUTOMATIC);

// --- Pin Definitions ---
const int GRID_W = 10;
const int GRID_H = 10;
const int GRID_COUNT = (GRID_W * GRID_H);

const int TFT_CS = D18;
const int TFT_DC = D7;
const int TFT_RST = -1; // Wired to Photon 2 hardware RST pin
const int SWITCH_PIN = D10; // Optional software On/Off switch (LOW = ON, HIGH = OFF)

// --- UDP & Timing Constants ---
const int BOARD_PORT = 8888;
const int HANDHELD_PORT = 8889;
const int MAX_ROUNDS = 5;
const int ROUND_TIME_MS = 10000;
const int HOLD_TIME_MS = 600;
const int MOVE_INTERVAL_MS = 160;
const int ROAD_SCROLL_MS = 140; // Speed of road animation (lower = faster driving)
const int HANDHELD_TIMEOUT_MS = 10000; // 10 seconds of no handheld movement -> Board Tilt mode
const float TILT_DEADZONE = 0.20f;

// --- MPU-6050 Constants ---
const float CONFACTOR = 0.0000612061f;
const byte MPU_ADDR = 0x68;

// --- Stepper Motor (ULN2003 IN1..IN4 -> D6..D3) ---
const int stepPins[4] = {D6, D5, D4, D3};
const int seq[8][4] = {
  {1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
  {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}
};
int stepIdx = 0;

// --- Objects ---
Adafruit_NeoPixel grid(GRID_COUNT, SPI1, WS2812B);
Adafruit_ILI9341 tft(TFT_CS, TFT_DC, TFT_RST);
UDP udp;

IPAddress handheldIP;
bool hasHandheldIP = false;

// --- Game & Tilt State ---
float curAx = 0.0f;
float curAy = 0.0f;
bool usingBackupAccel = true;
unsigned long lastHandheldActivity = 0;

int curX = 4, curY = 8; // Car starts near bottom-center of the road
int tgtX = 5, tgtY = 5;
int roundNum = 1;
int hits = 0;
int misses = 0;
bool gameOver = false;
bool isOnTarget = false;

unsigned long roundStart = 0;
unsigned long holdStart = 0;
unsigned long lastMoveTime = 0;
unsigned long lastRoadScroll = 0;
unsigned long lastTftRefresh = 0;
int roadScrollOffset = 0;
bool holding = false;

// --- Helper: Map (x, y) to 10x10 Serpentine (Zigzag) NeoPixel Index ---
int xyToIndex(int x, int y) {
  if (y % 2 == 0) {
    return (y * GRID_W) + x;                // Even rows: left-to-right (0 -> 9)
  } else {
    return (y * GRID_W) + (GRID_W - 1 - x); // Odd rows: right-to-left (9 -> 0)
  }
}

// --- Wake Up Backup MPU-6050 on Board ---
void initBoardMpu6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);
}

// --- Read Backup MPU-6050 When Handheld Is Offline or Still ---
void readBoardAccelXY() {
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

  curAx = CONFACTOR * rawX;
  curAy = CONFACTOR * rawY;
  (void)rawZ;
}

// --- Step Motor Left (-1) or Right (+1) ---
void stepMotor(int dir) {
  stepIdx = (stepIdx + dir + 8) % 8;
  for (int i = 0; i < 4; i++) {
    digitalWrite(stepPins[i], seq[stepIdx][i]);
  }
}

// --- Spawn a New Target Pixel Inside the Road Lanes (x = 1..8) ---
void pickNewTarget() {
  do {
    tgtX = random(1, GRID_W - 1);
    tgtY = random(1, GRID_H - 1);
  } while (tgtX == curX && tgtY == curY);
  roundStart = millis();
  holding = false;
}

// --- Send HIT:1 or HIT:0 Back to Handheld ---
void sendHitStatusToHandheld(bool hitState) {
  if (!WiFi.ready() || !hasHandheldIP) {
    return;
  }
  const char* msg = hitState ? "HIT:1" : "HIT:0";
  udp.beginPacket(handheldIP, HANDHELD_PORT);
  udp.write(reinterpret_cast<const uint8_t*>(msg), strlen(msg));
  udp.endPacket();
}

// --- Read Incoming UDP Tilt Packets From Handheld ---
void checkHandheldUdp() {
  int packetSize = udp.parsePacket();
  if (packetSize <= 0) {
    return;
  }

  handheldIP = udp.remoteIP();
  hasHandheldIP = true;

  char buf[64];
  int len = udp.read(buf, sizeof(buf) - 1);
  if (len <= 0) {
    return;
  }
  buf[len] = '\0';

  String msg(buf);
  msg.trim();

  if (msg.startsWith("TILT:")) {
    String coords = msg.substring(5);
    int commaIdx = coords.indexOf(',');
    if (commaIdx > 0) {
      float rxAx = coords.substring(0, commaIdx).toFloat();
      float rxAy = coords.substring(commaIdx + 1).toFloat();

      // Count as active handheld control whenever the handheld actually moves
      if (fabsf(rxAx) > TILT_DEADZONE || fabsf(rxAy) > TILT_DEADZONE) {
        lastHandheldActivity = millis();
        usingBackupAccel = false;
      }

      if (!usingBackupAccel) {
        curAx = rxAx;
        curAy = rxAy;
      }
    }
  }
}

// --- Update 10x10 NeoPixel Grid With Scrolling Road Animation ---
void renderGrid() {
  grid.clear();

  if (gameOver) {
    uint32_t endColor = (hits >= 3) ? grid.Color(0, 120, 0) : grid.Color(120, 0, 0);
    for (int i = 0; i < GRID_COUNT; i++) {
      grid.setPixelColor(i, endColor);
    }
    grid.show();
    return;
  }

  // 1. Draw moving road edges (x = 0 and x = 9) & dashed center line (x = 4)
  for (int y = 0; y < GRID_H; y++) {
    // Alternating shoulder posts on outer columns so you feel forward motion
    if ((y + roadScrollOffset) % 2 == 0) {
      grid.setPixelColor(xyToIndex(0, y), grid.Color(35, 35, 35)); // Left guardrail
      grid.setPixelColor(xyToIndex(9, y), grid.Color(35, 35, 35)); // Right guardrail
    }

    // Dashed yellow center stripe scrolling downward
    if ((y + roadScrollOffset) % 3 == 0) {
      grid.setPixelColor(xyToIndex(4, y), grid.Color(40, 30, 0));
    }
  }

  // 2. Draw Target and Car (on top of the road layer)
  int tgtIdx = xyToIndex(tgtX, tgtY);
  int curIdx = xyToIndex(curX, curY);

  if (tgtIdx == curIdx) {
    grid.setPixelColor(curIdx, grid.Color(0, 220, 0)); // Green = on target
  } else {
    grid.setPixelColor(tgtIdx, grid.Color(220, 0, 0)); // Red = target
    grid.setPixelColor(curIdx, grid.Color(0, 80, 255)); // Bright Blue = your car
  }
  grid.show();
}

// --- Update 2.8" ILI9341 TFT Screen ---
void renderTft(const char* alertText) {
  tft.fillScreen(ILI9341_BLACK);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);

  tft.setCursor(10, 10);
  tft.printf("IP: %s", WiFi.localIP().toString().c_str());

  tft.setCursor(10, 40);
  tft.setTextColor(usingBackupAccel ? ILI9341_YELLOW : ILI9341_CYAN);
  tft.printf("CTRL: %s", usingBackupAccel ? "BOARD TILT" : "HANDHELD");

  tft.setTextColor(ILI9341_WHITE);
  tft.setCursor(10, 75);
  tft.printf("Tilt X: %+.2f Y: %+.2f", curAx, curAy);

  tft.setCursor(10, 110);
  tft.printf("Round: %d / %d", min(roundNum, MAX_ROUNDS), MAX_ROUNDS);

  tft.setTextColor(ILI9341_GREEN);
  tft.setCursor(10, 145);
  tft.printf("Success: %d / %d", hits, MAX_ROUNDS);

  tft.setTextColor(ILI9341_RED);
  tft.setCursor(10, 180);
  tft.printf("Missed: %d / %d", misses, MAX_ROUNDS);

  tft.setTextColor(ILI9341_ORANGE);
  tft.setCursor(10, 220);
  tft.print(alertText);
}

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

void setup() {
  Serial.begin(115200);
  System.disableFeature(FEATURE_ETHERNET_DETECTION);
  Wire.begin();
  initBoardMpu6050();

  pinMode(SWITCH_PIN, INPUT_PULLUP);
  for (int i = 0; i < 4; i++) {
    pinMode(stepPins[i], OUTPUT);
    digitalWrite(stepPins[i], LOW);
  }

  grid.begin();
  grid.setBrightness(35);
  grid.clear();
  grid.show();

  tft.begin();
  tft.setRotation(1);
  tft.fillScreen(ILI9341_BLACK);

  WiFi.on();
  WiFi.connect();
  waitFor(WiFi.ready, 10000);

  if (WiFi.ready()) {
    udp.begin(BOARD_PORT);
    getWiFi();
  }

  randomSeed(millis());
  pickNewTarget();
  renderGrid();
  renderTft("GAME STARTED!");
}

void loop() {
  // Optional software On/Off switch on D10 (HIGH = OFF/Paused)
  if (digitalRead(SWITCH_PIN) == HIGH) {
    grid.clear();
    grid.show();
    delay(100);
    return;
  }

  if (!WiFi.ready() && !WiFi.connecting()) {
    WiFi.connect();
  }

  unsigned long now = millis();

  // 1. Check for incoming handheld Wi-Fi tilt packets
  checkHandheldUdp();

  // 2. Failover to board's own accelerometer if handheld hasn't moved for 10 seconds
  if (now - lastHandheldActivity > HANDHELD_TIMEOUT_MS) {
    usingBackupAccel = true;
    readBoardAccelXY();
  }

  if (gameOver) {
    return;
  }

  // 3. Advance the scrolling road animation (decrements offset so road moves downward)
  int dynamicScrollMs = ROAD_SCROLL_MS;
  if (curAy < -TILT_DEADZONE) {
    dynamicScrollMs = 75;  // Tilt forward = gas pedal (road scrolls faster!)
  } else if (curAy > TILT_DEADZONE) {
    dynamicScrollMs = 240; // Tilt back = brake (road scrolls slower)
  }

  if (now - lastRoadScroll >= (unsigned long)dynamicScrollMs) {
    lastRoadScroll = now;
    roadScrollOffset = (roadScrollOffset + 5) % 6; // Shifts pixels down by 1 row each tick
  }

  // 4. Steer car within the road lanes (x = 1 to 8) & step motor on X tilt
  if (now - lastMoveTime >= MOVE_INTERVAL_MS) {
    bool moved = false;

    if (curAx > TILT_DEADZONE) {
      curX = min(curX + 1, GRID_W - 2); // Stay inside right guardrail (x=8)
      stepMotor(1);
      moved = true;
    } else if (curAx < -TILT_DEADZONE) {
      curX = max(curX - 1, 1);          // Stay inside left guardrail (x=1)
      stepMotor(-1);
      moved = true;
    }

    if (curAy > TILT_DEADZONE) {
      curY = min(curY + 1, GRID_H - 1);
      moved = true;
    } else if (curAy < -TILT_DEADZONE) {
      curY = max(curY - 1, 0);
      moved = true;
    }

    if (moved) {
      lastMoveTime = now;
    }
  }

  // 5. Check if cursor is on target pixel
  bool nowOnTarget = (curX == tgtX && curY == tgtY);
  if (nowOnTarget != isOnTarget) {
    isOnTarget = nowOnTarget;
    sendHitStatusToHandheld(isOnTarget);
  }

  if (isOnTarget) {
    if (!holding) {
      holding = true;
      holdStart = now;
    } else if (now - holdStart >= HOLD_TIME_MS) {
      hits++;
      roundNum++;
      sendHitStatusToHandheld(false);
      isOnTarget = false;

      if (roundNum > MAX_ROUNDS) {
        gameOver = true;
        renderGrid();
        renderTft("ALL 5 ROUNDS DONE!");
        return;
      } else {
        pickNewTarget();
        renderTft("TARGET HIT! +1");
      }
    }
  } else {
    holding = false;
  }

  // 6. Check round timeout (Missed Target Alert)
  if (now - roundStart >= ROUND_TIME_MS) {
    misses++;
    roundNum++;
    sendHitStatusToHandheld(false);
    isOnTarget = false;

    if (roundNum > MAX_ROUNDS) {
      gameOver = true;
      renderGrid();
      renderTft("GAME OVER!");
      return;
    } else {
      pickNewTarget();
      renderTft("MISSED TARGET!");
    }
  }

  renderGrid();

  // Refresh live X/Y tilt readout on TFT every 400 ms so screen doesn't flicker
  if (now - lastTftRefresh >= 400) {
    lastTftRefresh = now;
    renderTft(isOnTarget ? "HOLD ON TARGET!" : "DRIVE TO TARGET");
  }
}
