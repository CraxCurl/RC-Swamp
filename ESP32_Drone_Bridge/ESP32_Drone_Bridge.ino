/**
 * =========================================================================================
 *  AERO-LINK SWARM MASTER: ESP32_Drone (Node 1) - UPDATED FOR PINS 32/33
 *  - MPU-6050 on GPIO 32 (SDA) & GPIO 33 (SCL) at 50kHz (stable jumper configuration)
 *  - Auto-retries every 3s if sensor drops
 *  - Connects to Drone 1 Wi-Fi ("WIFI-UFO-289424")
 *  - Connects to Laptop via Bluetooth SPP ("ESP32_Drone") & USB Serial
 *  - Communicates Peer-to-Peer with ESP32_Drone_Slave via ESP-NOW
 * =========================================================================================
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <nvs_flash.h>
#include <esp_task_wdt.h>
#include "BluetoothSerial.h"
#include "esp_bt.h"

// ==================== CONFIGURATION ====================
const char* DRONE_SSID = "WIFI-UFO-289424"; 
const char* DRONE_PASS = ""; // Open Wi-Fi

const uint16_t PORT_RC_UFO = 7099;
const uint16_t PORT_E88    = 8090;
const uint16_t PORT_CAM    = 8080;

const char* BT_DEVICE_NAME = "ESP32_Drone";
const char* BT_PAIRING_PIN = "1234";
const uint8_t NODE_ID      = 1; // 1 = Master

#define LED_PIN 2

// ==================== SWARM PEER-TO-PEER PACKET ====================
typedef struct __attribute__((packed)) {
  uint8_t  msgType;      // 1 = Telemetry, 2 = Swarm Command
  uint8_t  nodeId;       // 1 = Master, 2 = Slave
  uint8_t  cmd;          // 'T', 'L', 'S', 'G', 'F', or 0x66 (Joystick)
  uint8_t  roll;
  uint8_t  pitch;
  uint8_t  throttle;
  uint8_t  yaw;
  float    imuPitch;
  float    imuRoll;
  float    imuYaw;
  float    ax, ay, az;
  float    gx, gy, gz;
  float    temp;
  uint32_t seq;
} SwarmPacket;

SwarmPacket txPkt;
SwarmPacket rxPeerPkt;
bool peerOnline = false;
unsigned long lastPeerRxTime = 0;
uint32_t swarmSeq = 0;
bool swarmSyncEnabled = true;
uint8_t broadcastMac[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ==================== GLOBAL VARIABLES ====================
BluetoothSerial SerialBT;
WiFiUDP udp;
WiFiClient videoClient;

IPAddress droneTargetIP(192, 168, 1, 1);
bool btConnected = false;
bool droneAssociated = false;
unsigned long lastFlightPacket  = 0;
unsigned long lastHeartbeat     = 0;
unsigned long lastWifiCheck     = 0;
unsigned long lastImuSample     = 0;
unsigned long lastImuFilterTime = 0;

// I2C Pin Definitions updated to GPIO 32 (SDA) and GPIO 33 (SCL)
constexpr uint8_t I2C_SDA_PIN = 32;
constexpr uint8_t I2C_SCL_PIN = 33;
uint8_t activeMpuAddr = 0x68;
bool mpu6050Ready = false;

// Calibration & Filter States
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
float pitchAngle = 0.0, rollAngle = 0.0, yawAngle = 0.0;
float curAx = 0, curAy = 0, curAz = 0;
float curGx = 0, curGy = 0, curGz = 0;
float curTemp = 0;

// Camera / FPV State
uint16_t camPort = 8080;
bool camStreamStarted = false;
unsigned long lastCamAttempt = 0;
const size_t MAX_JPEG = 16384;
uint8_t jpegBuf[MAX_JPEG];
size_t jpegLen = 0;
bool receivingJpeg = false;
int prevCamByte = -1;

// Flight Channels
uint8_t curRoll     = 128;
uint8_t curPitch    = 128;
uint8_t curThrottle = 128;
uint8_t curYaw      = 128;
uint8_t curCmd      = 0x00;

void logMsg(const String& msg) {
  Serial.println(msg);
  if (btConnected) {
    SerialBT.println(msg);
  }
}

void sendControlPacket(uint8_t roll, uint8_t pitch, uint8_t throttle, uint8_t yaw, uint8_t cmd);
void triggerGyroBinding();

// ==================== SWARM ESP-NOW SUBSYSTEM ====================
void broadcastSwarmCommand(uint8_t cmdChar, uint8_t r, uint8_t p, uint8_t t, uint8_t y) {
  if (!swarmSyncEnabled) return;
  SwarmPacket cmdPkt = {};
  cmdPkt.msgType  = 2;
  cmdPkt.nodeId   = NODE_ID;
  cmdPkt.cmd      = cmdChar;
  cmdPkt.roll     = r;
  cmdPkt.pitch    = p;
  cmdPkt.throttle = t;
  cmdPkt.yaw      = y;
  cmdPkt.seq      = ++swarmSeq;
  esp_now_send(broadcastMac, (uint8_t*)&cmdPkt, sizeof(SwarmPacket));
}

void onSwarmDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(SwarmPacket)) return;
  SwarmPacket incoming;
  memcpy(&incoming, data, sizeof(SwarmPacket));
  if (incoming.nodeId == NODE_ID) return;

  rxPeerPkt = incoming;
  peerOnline = true;
  lastPeerRxTime = millis();

  if (incoming.msgType == 1) {
    float dPitch = pitchAngle - incoming.imuPitch;
    float dRoll  = rollAngle  - incoming.imuRoll;
    char peerJson[300];
    snprintf(peerJson, sizeof(peerJson),
      "PEER_IMU:{\"node\":%u,\"pitch\":%.2f,\"roll\":%.2f,\"yaw\":%.2f,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"temp\":%.1f,\"dPitch\":%.2f,\"dRoll\":%.2f}",
      incoming.nodeId, incoming.imuPitch, incoming.imuRoll, incoming.imuYaw,
      incoming.ax, incoming.ay, incoming.az, incoming.gx, incoming.gy, incoming.gz,
      incoming.temp, dPitch, dRoll
    );
    Serial.println(peerJson);
    if (btConnected) {
      SerialBT.println(peerJson);
    }
  }
}

void initSwarmMesh() {
  if (WiFi.status() != WL_CONNECTED) {
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE); // Lock to Channel 1 when testing without drone Wi-Fi
  }
  if (esp_now_init() != ESP_OK) {
    logMsg("[SWARM] ESP-NOW Init Failed!");
    return;
  }
  esp_now_register_recv_cb(onSwarmDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastMac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  if (!esp_now_is_peer_exist(broadcastMac)) {
    esp_now_add_peer(&peerInfo);
  }
  logMsg("[SWARM] P2P Mesh Active (Master Node 1 <-> Slave Node 2)");
}

// ==================== I2C & MPU-6050 SUBSYSTEM ====================
bool i2cWriteByte(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool i2cReadBytes(uint8_t address, uint8_t reg, uint8_t* dest, size_t len) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)address, (int)len) != (int)len) return false;
  for (size_t i = 0; i < len; ++i) dest[i] = Wire.read();
  return true;
}

void initImuSensors() {
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, INPUT_PULLUP);
  delay(20);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(50000); // Stable 50kHz clock for pins 32/33
  delay(100);

  mpu6050Ready = false;
  for (uint8_t addr : {0x68, 0x69}) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      activeMpuAddr = addr;
      mpu6050Ready = true;
      break;
    }
  }

  if (mpu6050Ready) {
    uint8_t whoAmI = 0;
    i2cReadBytes(activeMpuAddr, 0x75, &whoAmI, 1);
    logMsg("[IMU] Master Sensor FOUND on Pins 32/33 at 0x" + String(activeMpuAddr, HEX) + " (Chip ID: 0x" + String(whoAmI, HEX) + ")");

    i2cWriteByte(activeMpuAddr, 0x6B, 0x00); // Wake up
    delay(20);
    i2cWriteByte(activeMpuAddr, 0x1B, 0x08); // Gyro ±500 deg/s
    i2cWriteByte(activeMpuAddr, 0x1C, 0x08); // Accel ±4g
    i2cWriteByte(activeMpuAddr, 0x1A, 0x03); // 21Hz DLPF

    logMsg("[IMU] Calibrating... Keep sensor still.");
    long sumGx = 0, sumGy = 0, sumGz = 0;
    for (int i = 0; i < 100; i++) {
      uint8_t raw[6];
      if (i2cReadBytes(activeMpuAddr, 0x43, raw, 6)) {
        sumGx += (int16_t)((raw[0] << 8) | raw[1]);
        sumGy += (int16_t)((raw[2] << 8) | raw[3]);
        sumGz += (int16_t)((raw[4] << 8) | raw[5]);
      }
      delay(3);
    }
    gyroBiasX = (sumGx / 100.0f) / 65.5f;
    gyroBiasY = (sumGy / 100.0f) / 65.5f;
    gyroBiasZ = (sumGz / 100.0f) / 65.5f;
    logMsg("[IMU] Master Ready! Streaming IMU values...");
  } else {
    logMsg("[IMU] NOT DETECTED on Pins 32/33! Retrying in 3s...");
  }

  lastImuFilterTime = millis();
}

void serviceImuTelemetry() {
  if (!mpu6050Ready) {
    if (millis() - lastImuSample >= 3000) {
      lastImuSample = millis();
      initImuSensors();
    }
    return;
  }

  unsigned long now = millis();
  float dt = (now - lastImuFilterTime) / 1000.0f;
  if (dt <= 0.0f) return;
  lastImuFilterTime = now;

  uint8_t raw[14];
  if (!i2cReadBytes(activeMpuAddr, 0x3B, raw, 14)) {
    mpu6050Ready = false;
    return;
  }

  int16_t rawAx = (raw[0] << 8) | raw[1];
  int16_t rawAy = (raw[2] << 8) | raw[3];
  int16_t rawAz = (raw[4] << 8) | raw[5];
  int16_t rawTemp = (raw[6] << 8) | raw[7];
  int16_t rawGx = (raw[8] << 8) | raw[9];
  int16_t rawGy = (raw[10] << 8) | raw[11];
  int16_t rawGz = (raw[12] << 8) | raw[13];

  curAx = rawAx / 8192.0f;
  curAy = rawAy / 8192.0f;
  curAz = rawAz / 8192.0f;
  curGx = (rawGx / 65.5f) - gyroBiasX;
  curGy = (rawGy / 65.5f) - gyroBiasY;
  curGz = (rawGz / 65.5f) - gyroBiasZ;
  curTemp = (rawTemp / 340.0f) + 36.53f;

  float accPitch = atan2(-curAx, sqrt(curAy * curAy + curAz * curAz)) * 180.0f / PI;
  float accRoll  = atan2(curAy, curAz) * 180.0f / PI;

  pitchAngle = 0.98f * (pitchAngle + curGy * dt) + 0.02f * accPitch;
  rollAngle  = 0.98f * (rollAngle  + curGx * dt) + 0.02f * accRoll;
  yawAngle  += curGz * dt;

  if (now - lastImuSample >= 100) {
    lastImuSample = now;

    char json[256];
    snprintf(json, sizeof(json),
      "IMU:{\"node\":%u,\"pitch\":%.2f,\"roll\":%.2f,\"yaw\":%.2f,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"temp\":%.1f,\"peerOnline\":%d}",
      NODE_ID, pitchAngle, rollAngle, yawAngle, curAx, curAy, curAz, curGx, curGy, curGz, curTemp,
      (peerOnline && (now - lastPeerRxTime < 2000)) ? 1 : 0
    );
    Serial.println(json);
    if (btConnected) {
      SerialBT.println(json);
    }

    txPkt.msgType  = 1;
    txPkt.nodeId   = NODE_ID;
    txPkt.imuPitch = pitchAngle;
    txPkt.imuRoll  = rollAngle;
    txPkt.imuYaw   = yawAngle;
    txPkt.ax = curAx; txPkt.ay = curAy; txPkt.az = curAz;
    txPkt.gx = curGx; txPkt.gy = curGy; txPkt.gz = curGz;
    txPkt.temp     = curTemp;
    txPkt.seq      = ++swarmSeq;
    esp_now_send(broadcastMac, (uint8_t*)&txPkt, sizeof(SwarmPacket));
  }
}

// ==================== BLUETOOTH CALLBACK ====================
void btCallback(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
  if (event == ESP_SPP_SRV_OPEN_EVT) {
    btConnected = true;
    Serial.println("[BT] Master Connected to Laptop via Bluetooth SPP!");
  } else if (event == ESP_SPP_CLOSE_EVT) {
    btConnected = false;
    Serial.println("[BT] Master Bluetooth Disconnected!");
    curRoll = 128; curPitch = 128; curThrottle = 128; curYaw = 128; curCmd = 0x00;
  }
}

// ==================== VIDEO PACKET SENDER ====================
void sendVideoFrame(uint8_t* buf, size_t len) {
  uint8_t hdr[8] = {
    0xDE, 0xAD, 0xBE, 0xEF,
    (uint8_t)((len >> 24) & 0xFF),
    (uint8_t)((len >> 16) & 0xFF),
    (uint8_t)((len >> 8) & 0xFF),
    (uint8_t)(len & 0xFF)
  };
  Serial.write(hdr, 8);
  Serial.write(buf, len);
  if (btConnected) {
    SerialBT.write(hdr, 8);
    size_t sent = 0;
    while (sent < len && btConnected) {
      size_t chunk = (len - sent > 512) ? 512 : (len - sent);
      SerialBT.write(buf + sent, chunk);
      sent += chunk;
      vTaskDelay(pdMS_TO_TICKS(1));
    }
  }
}

void serviceVideoRelay() {
  if (WiFi.status() != WL_CONNECTED) {
    if (camStreamStarted) { videoClient.stop(); camStreamStarted = false; }
    return;
  }
  if (!videoClient.connected()) {
    camStreamStarted = false;
    if (millis() - lastCamAttempt > 8000) {
      lastCamAttempt = millis();
      if (videoClient.connect(droneTargetIP, 8080, 200)) { camPort = 8080; camStreamStarted = true; }
      else if (videoClient.connect(droneTargetIP, 80, 200)) { camPort = 80; camStreamStarted = true; }
      if (camStreamStarted) {
        logMsg("[VIDEO] Master Camera linked on " + droneTargetIP.toString() + ":" + String(camPort));
        videoClient.printf("GET /?action=stream HTTP/1.1\r\nHost: %s:%d\r\nUser-Agent: ESP32_FPV\r\nConnection: keep-alive\r\n\r\n",
                           droneTargetIP.toString().c_str(), camPort);
        receivingJpeg = false; jpegLen = 0; prevCamByte = -1;
      }
    }
    return;
  }
  int budget = 1024;
  while (videoClient.available() > 0 && budget-- > 0) {
    int b = videoClient.read();
    if (b < 0) break;
    if (!receivingJpeg) {
      if (prevCamByte == 0xFF && b == 0xD8) {
        receivingJpeg = true; jpegBuf[0] = 0xFF; jpegBuf[1] = 0xD8; jpegLen = 2;
      }
      prevCamByte = b;
    } else {
      if (jpegLen < MAX_JPEG - 2) jpegBuf[jpegLen++] = (uint8_t)b;
      else { receivingJpeg = false; jpegLen = 0; prevCamByte = -1; continue; }
      if (prevCamByte == 0xFF && b == 0xD9) {
        if (jpegLen >= 400) sendVideoFrame(jpegBuf, jpegLen);
        receivingJpeg = false; jpegLen = 0; prevCamByte = -1;
      }
      prevCamByte = b;
    }
  }
}

// ==================== DRONE UDP CONTROL ====================
void sendControlPacket(uint8_t roll, uint8_t pitch, uint8_t throttle, uint8_t yaw, uint8_t cmd) {
  if (WiFi.status() != WL_CONNECTED) return;

  uint8_t cs8 = (roll ^ pitch ^ throttle ^ yaw) & 0xFF;
  uint8_t pkt8[8] = { 0x66, roll, pitch, throttle, yaw, cmd, cs8, 0x99 };
  udp.beginPacket(droneTargetIP, PORT_E88); udp.write(pkt8, 8); udp.endPacket();
  udp.beginPacket(droneTargetIP, PORT_RC_UFO); udp.write(pkt8, 8); udp.endPacket();

  uint8_t flags1 = 0;
  if (cmd == 0x01 || cmd == 0x02) flags1 |= 0x01;
  if (cmd == 0x04) flags1 |= 0x02;
  if (cmd == 0x80) flags1 |= 0x04;
  if (cmd == 0x08) flags1 |= 0x08;

  uint8_t flags2 = 0x02;
  uint8_t cs21 = (flags1 ^ (((pitch ^ roll) ^ throttle) ^ yaw)) ^ (flags2 & 0xFF);
  uint8_t pkt21[21] = {0};
  pkt21[0] = 0x03; pkt21[1] = 0x66; pkt21[2] = 0x14;
  pkt21[3] = roll; pkt21[4] = pitch; pkt21[5] = throttle; pkt21[6] = yaw;
  pkt21[7] = flags1; pkt21[8] = flags2; pkt21[19] = cs21 & 0xFF; pkt21[20] = 0x99;
  udp.beginPacket(droneTargetIP, PORT_RC_UFO); udp.write(pkt21, 21); udp.endPacket();

  uint8_t legacyFlags = 0;
  if (cmd == 0x01) legacyFlags += 1;
  if (cmd == 0x02) legacyFlags += 2;
  if (cmd == 0x04) legacyFlags += 4;
  if (cmd == 0x08) legacyFlags += 8;
  if (cmd == 0x80) legacyFlags += 128;

  uint8_t cs9 = (((roll ^ pitch) ^ throttle) ^ yaw) ^ (legacyFlags & 0xFF);
  uint8_t pkt9[9] = { 0x03, 0x66, roll, pitch, throttle, yaw, legacyFlags, cs9, 0x99 };
  udp.beginPacket(droneTargetIP, PORT_RC_UFO); udp.write(pkt9, 9); udp.endPacket();
}

void sendHeartbeat() {
  if (WiFi.status() != WL_CONNECTED) return;
  uint8_t hb7099[2] = { 0x01, 0x01 };
  udp.beginPacket(droneTargetIP, PORT_RC_UFO); udp.write(hb7099, 2); udp.endPacket();
  uint8_t hbCam[2] = { 0x42, 0x76 };
  udp.beginPacket(droneTargetIP, PORT_CAM); udp.write(hbCam, 2); udp.endPacket();
}

void triggerGyroBinding() {
  logMsg("[DRONE 1] Sending Gyro Calibration & Binding sequence...");
  for (int i = 0; i < 15; i++) {
    sendControlPacket(128, 128, 128, 128, 0x80);
    delay(40);
  }
  logMsg("[DRONE 1] Gyro calibrated! LEDs SOLID.");
}

void connectToDroneWifi() {
  Serial.printf("\n[WIFI] Master connecting to: %s...\n", DRONE_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  delay(50);

  if (strlen(DRONE_PASS) == 0) WiFi.begin(DRONE_SSID);
  else WiFi.begin(DRONE_SSID, DRONE_PASS);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    vTaskDelay(pdMS_TO_TICKS(150));
    attempts++;
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    droneAssociated = true;
    digitalWrite(LED_PIN, HIGH);
    droneTargetIP = WiFi.gatewayIP();
    if (droneTargetIP == IPAddress(0, 0, 0, 0)) droneTargetIP = IPAddress(192, 168, 1, 1);
    udp.begin(PORT_RC_UFO);
    logMsg("\n[WIFI] Master Connected! IP: " + WiFi.localIP().toString());
    for (int i = 0; i < 3; i++) { sendHeartbeat(); delay(80); }
    triggerGyroBinding();
  } else {
    droneAssociated = false;
    digitalWrite(LED_PIN, LOW);
    WiFi.disconnect(); 
    logMsg("\n[WIFI] Master Drone offline. Locked to Ch 1 for ESP-NOW.");
  }
  initSwarmMesh();
}

// ==================== STREAM PROCESSOR ====================
void processIncomingByte(int b, Stream& stream) {
  if (b == 0x66) {
    uint8_t buf[7];
    if (stream.readBytes(buf, 7) == 7 && buf[6] == 0x99) {
      curRoll = buf[0]; curPitch = buf[1]; curThrottle = buf[2]; curYaw = buf[3]; curCmd = buf[4];
      sendControlPacket(curRoll, curPitch, curThrottle, curYaw, curCmd);
      broadcastSwarmCommand(0x66, curRoll, curPitch, curThrottle, curYaw);
    }
  } 
  else if (b == 0x03) {
    if (stream.read() == 0x66 && stream.read() == 0x14) {
      uint8_t buf[18];
      if (stream.readBytes(buf, 18) == 18 && buf[17] == 0x99) {
        curRoll = buf[0]; curPitch = buf[1]; curThrottle = buf[2]; curYaw = buf[3]; curCmd = buf[4];
        sendControlPacket(curRoll, curPitch, curThrottle, curYaw, curCmd);
        broadcastSwarmCommand(0x66, curRoll, curPitch, curThrottle, curYaw);
      }
    }
  }
  else if (b == 't' || b == 'T') {
    logMsg("[SWARM MASTER] Auto-Takeoff Triggered (Master + Slave)");
    broadcastSwarmCommand('T', 128, 128, 128, 128);
    if (droneAssociated && WiFi.status() == WL_CONNECTED) {
      for (int i = 0; i < 20; i++) { sendControlPacket(128, 128, 128, 128, 0x01); delay(40); }
      logMsg("ACK:TAKEOFF:UDP_FORWARDED");
    }
  } 
  else if (b == 'l' || b == 'L') {
    logMsg("[SWARM MASTER] Auto-Landing Triggered (Master + Slave)");
    broadcastSwarmCommand('L', 128, 128, 128, 128);
    if (droneAssociated && WiFi.status() == WL_CONNECTED) {
      for (int i = 0; i < 20; i++) { sendControlPacket(128, 128, 128, 128, 0x02); delay(40); }
      logMsg("ACK:LAND:UDP_FORWARDED");
    }
  } 
  else if (b == 's' || b == 'S') {
    logMsg("[SWARM MASTER] Emergency Stop (Master + Slave)");
    broadcastSwarmCommand('S', 128, 128, 0, 128);
    curThrottle = 0;
    if (droneAssociated && WiFi.status() == WL_CONNECTED) {
      for (int i = 0; i < 15; i++) { sendControlPacket(128, 128, 0, 128, 0x04); delay(40); }
      logMsg("ACK:STOP:UDP_FORWARDED");
    }
  }
  else if (b == 'g' || b == 'G' || b == 'c' || b == 'C') {
    logMsg("[SWARM MASTER] Gyro Calibration");
    broadcastSwarmCommand('G', 128, 128, 128, 128);
    triggerGyroBinding();
  }
  else if (b == 'm' || b == 'M') {
    swarmSyncEnabled = !swarmSyncEnabled;
    logMsg(String("SWARM_SYNC:") + (swarmSyncEnabled ? "ENABLED" : "DISABLED"));
  }
  else if (b == 'p' || b == 'P') {
    bool slaveActive = peerOnline && (millis() - lastPeerRxTime < 2000);
    String stat = "STATUS:NODE=MASTER,WIFI=" + String(WiFi.status() == WL_CONNECTED ? "CONNECTED" : "DISCONNECTED") +
                  ",RSSI=" + String(WiFi.RSSI()) +
                  ",BT=" + String(btConnected ? "1" : "0") +
                  ",IMU=" + String(mpu6050Ready ? "READY" : "OFFLINE") +
                  ",SLAVE_LINK=" + String(slaveActive ? "ONLINE" : "OFFLINE") +
                  ",SWARM_SYNC=" + String(swarmSyncEnabled ? "ON" : "OFF");
    logMsg(stat);
  }
  else if (b == 'i' || b == 'I') {
    initImuSensors();
  }
}

// ==================== SETUP & LOOP ====================
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  esp_task_wdt_config_t twdt_cfg = { .timeout_ms = 30000, .idle_core_mask = 0, .trigger_panic = false };
  esp_task_wdt_reconfigure(&twdt_cfg);

  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase(); nvs_flash_init();
  }

  Serial.println("\n==========================================");
  Serial.println("   AERO-LINK SWARM MASTER (ESP32_Drone)   ");
  Serial.println("==========================================");

  initImuSensors();
  WiFi.persistent(false);
  connectToDroneWifi();

  SerialBT.register_callback(btCallback);
  if (SerialBT.begin(BT_DEVICE_NAME, false, true)) {
    SerialBT.setPin(BT_PAIRING_PIN, 4);
    Serial.printf("[BT] Master Bluetooth Ready: '%s' (PIN %s)\n", BT_DEVICE_NAME, BT_PAIRING_PIN);
  }
}

void loop() {
  unsigned long now = millis();

  if (now - lastWifiCheck > 15000) {
    lastWifiCheck = now;
    if (WiFi.status() != WL_CONNECTED) {
      digitalWrite(LED_PIN, LOW);
      droneAssociated = false;
      connectToDroneWifi();
    } else {
      droneAssociated = true;
      digitalWrite(LED_PIN, HIGH);
    }
  }

  while (Serial.available() > 0) processIncomingByte(Serial.read(), Serial);
  while (SerialBT.available() > 0) processIncomingByte(SerialBT.read(), SerialBT);

  if (now - lastHeartbeat >= 1000) { lastHeartbeat = now; sendHeartbeat(); }

  if (now - lastFlightPacket >= 40) {
    lastFlightPacket = now;
    if (droneAssociated) {
      sendControlPacket(curRoll, curPitch, curThrottle, curYaw, curCmd);
      if (curCmd != 0x00) curCmd = 0x00;
    }
  }

  serviceVideoRelay();
  serviceImuTelemetry();
  vTaskDelay(pdMS_TO_TICKS(2));
}
