#pragma once
#include <Wire.h>

// Motion samples are independent of camera and drone Wi-Fi status.
class Motion {
  uint8_t address = 0, chip = 0;
  uint32_t retryAt = 0, previous = 0;
  float bias[3] = {}, roll = 0, pitch = 0, yaw = 0;
  int still = 0;
  bool magReady = false;
  float magScale[3];
  uint32_t magAt = 0;
  char mag[56] = "null";
  bool read(uint8_t reg, uint8_t *buf, size_t n, uint8_t device=0) {
    uint8_t addr = device ? device : address;
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) || Wire.requestFrom(addr, n) != n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
  }
  bool write(uint8_t reg, uint8_t value, uint8_t device=0) {
    Wire.beginTransmission(device ? device : address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
  }
  bool startMag() {
    uint8_t id, asa[3];
    if (!write(0x6A,0) || !write(0x37,2)) return false; // I2C bypass
    delay(10);
    if (!read(0,&id,1,0x0C) || id!=0x48 || !write(0x0A,0,0x0C)) return false;
    delay(10);
    if (!write(0x0A,0x0F,0x0C)) return false;
    delay(10);
    if (!read(0x10,asa,3,0x0C) || !write(0x0A,0,0x0C)) return false;
    delay(10);
    for (int i=0;i<3;i++) magScale[i]=0.15f*(1+(asa[i]-128)/256.f);
    return write(0x0A,0x16,0x0C); // AK8963, 16-bit continuous
  }
  void sampleMag() {
    uint8_t b[8];
    if (magReady && read(2,b,8,0x0C) && (b[0]&1) && !(b[7]&8)) {
      float m[3];
      for (int i=0;i<3;i++) m[i]=(int16_t)((b[2*i+2]<<8)|b[2*i+1])*magScale[i];
      snprintf(mag,sizeof mag,"[%.2f,%.2f,%.2f]",m[0],m[1],m[2]);
      magAt=millis();
    } else if (millis()-magAt>100) strcpy(mag,"null");
  }
  void detect() {
    for (address = 0x68; address <= 0x69; address++) {
      if (!read(0x75, &chip, 1) || (chip != 0x70 && chip != 0x71)) continue;
      if (!write(0x6B, 1)) continue;
      delay(100);
      if (write(0x6C, 0) && write(0x1A, 3) && write(0x1B, 0) &&
          write(0x1C, 0) && write(0x1D, 3)) {
        previous = 0;
        still = 0;
        yaw = 0;
        memset(bias, 0, sizeof bias);
        strcpy(mag,"null");
        magReady=chip==0x71 && startMag();
        return;
      }
    }
    address = 0;
  }
public:
  char json[384] = "null";
  void sample() {
    if (!address) {
      strcpy(json, "null");
      if ((int32_t)(millis() - retryAt) < 0) return;
      retryAt = millis() + 2000;
      detect();
      return;
    }
    uint8_t raw[14];
    if (!read(0x3B, raw, 14)) {
      address = 0;
      strcpy(json, "null");
      return;
    }
    auto wordAt = [&](int i) { return (int16_t)((raw[i] << 8) | raw[i+1]); };
    float ax = wordAt(0)/16384.f, ay = wordAt(2)/16384.f, az = wordAt(4)/16384.f;
    float t = wordAt(6)/333.87f + 21;
    float g[] = {wordAt(8)/131.f, wordAt(10)/131.f, wordAt(12)/131.f};
    float norm = sqrtf(ax*ax + ay*ay + az*az);
    if (still < 200) {
      if (fabsf(norm-1) < .06f && fabsf(g[0])+fabsf(g[1])+fabsf(g[2]) < 5) {
        ++still;
        for (int i=0;i<3;i++) bias[i] += (g[i]-bias[i])/still;
      } else still = 0;
    }
    float gx = g[0]-bias[0], gy = g[1]-bias[1], gz = g[2]-bias[2];
    uint32_t now = micros();
    float dt = (now-previous)*1e-6f;
    float ar = atan2f(ay, az)*RAD_TO_DEG, ap = atan2f(-ax, hypotf(ay,az))*RAD_TO_DEG;
    if (!previous || still < 200 || dt > .15f) {
      roll = ar; pitch = ap; yaw = 0;
    } else {
      float k = dt/(.5f+dt);
      roll += gx*dt;
      roll += k*remainderf(ar-roll, 360);
      roll = remainderf(roll,360);
      pitch += gy*dt;
      pitch += k*(ap-pitch);
      yaw = remainderf(yaw+gz*dt,360);
    }
    previous = now;
    sampleMag();
    snprintf(json, sizeof json,
      "{\"model\":%d,\"address\":%u,\"cal\":%s,\"accel\":[%.4f,%.4f,%.4f],"
      "\"gyro\":[%.3f,%.3f,%.3f],\"bias\":[%.3f,%.3f,%.3f],\"temp\":%.2f,\"angles\":[%.2f,%.2f,%.2f],\"mag\":%s}",
      chip == 0x70 ? 6500 : 9250, address, still == 200 ? "true":"false",
      ax,ay,az,g[0],g[1],g[2],bias[0],bias[1],bias[2],t,roll,pitch,yaw,mag);
  }
};
