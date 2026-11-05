// SWAMP ESP-NOW v2. Compile once per board with npm run board -- <target>.
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "Motion.h"

struct Peer { uint8_t id, mac[6], key[16]; };
#if __has_include("Board.h")
#include "Board.h"
#endif
#ifndef CONFIGURED_BOARD
constexpr uint8_t ID=0, CHANNEL=1, OWN[6]={}, PMK[16]={};
constexpr uint8_t MPU_SDA=32, MPU_SCL=33;
constexpr char SSID[]="", PASSWORD[]="";
constexpr Peer peers[]={{}};
#endif

// Little endian. A message is never larger than a v2 ESP-NOW packet.
struct __attribute__((packed)) Packet {
  uint8_t kind, id, lens, token;
  uint16_t seq, offset, total;
  uint8_t data[1300];
};
constexpr int HEADER = offsetof(Packet,data);
enum { STATUS=1, JPEG=2, RTP_JPEG=3, AVC=4, VIEW=5 };
struct Event { Packet pkt; int len; };
QueueHandle_t inbox;
SemaphoreHandle_t txFree;
volatile uint16_t requested=0;
volatile uint32_t lastRequest=0;
volatile uint8_t cameraState=0;
volatile uint32_t dropped=0;
Motion imu;
WiFiUDP control;
uint16_t sequence=0;
uint32_t lastStatus=0, lastPing=0;
uint8_t feedback[7]={};
uint32_t feedbackTime=0;
bool online=false;
bool ready=false;

void received(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len<HEADER || len>sizeof(Packet)) return;
  Event e{};
  memcpy(&e.pkt,data,len);
  e.len=len;
  if (ID && (e.pkt.kind!=VIEW || e.pkt.id!=ID || e.pkt.lens>2 || len!=HEADER)) return;
  if (!ID && (e.pkt.kind<STATUS || e.pkt.kind>AVC)) return;
  for (const auto &p: peers) {
    if (memcmp(info->src_addr,p.mac,6)==0 && (ID || p.id==e.pkt.id)) {
      xQueueSend(inbox,&e,0);
      return;
    }
  }
}

bool radioSend(const Peer &peer, Packet &pkt, int size) {
  if (xSemaphoreTake(txFree,pdMS_TO_TICKS(30))!=pdTRUE) return false;
  if (esp_now_send(peer.mac,(uint8_t*)&pkt,size)!=ESP_OK) {
    xSemaphoreGive(txFree);
    return false;
  }
  return true;
}

void writeSerial(const Packet &p, uint16_t len) {
  Serial.write((const uint8_t*)"SWMP",4);
  Serial.write((uint8_t*)&len,2);
  Serial.write((const uint8_t*)&p,len);
}

void hubLoop() {
  static char line[48];
  static size_t n=0;
  while (Serial.available()) {
    char c=Serial.read();
    if (c=='\n') {
      line[n]=0;
      int id,lens,token;
      if (sscanf(line,"V %d %d %d",&id,&lens,&token)==3 && lens>=0 && lens<=2 && token>=0 && token<=255) {
        for (const auto &p: peers) if (p.id==id) {
          Packet cmd{VIEW,p.id,(uint8_t)lens,(uint8_t)token};
          radioSend(p,cmd,HEADER);
        }
      }
      n=0;
    } else if (n<sizeof(line)-1) line[n++]=c;
  }
  Event event;
  if (xQueueReceive(inbox,&event,pdMS_TO_TICKS(2))) writeSerial(event.pkt,event.len);
  if (millis()-lastStatus>1000) {
    Packet hello{};
    hello.total=snprintf((char*)hello.data,sizeof hello.data,"{\"hub\":\"%s\",\"channel\":%d}",WiFi.macAddress().c_str(),CHANNEL);
    writeSerial(hello,HEADER+hello.total);
    lastStatus=millis();
  }
}

void udpPair(uint8_t a,uint8_t b) {
  uint8_t bytes[]={a,b};
  control.beginPacket(WiFi.gatewayIP(),7099);
  control.write(bytes,2);
  control.endPacket();
}

#include "Camera.h"

void droneLoop() {
  static uint32_t lastSample=0, lastWifi=0;
  if (millis()-lastSample>=10) {
    lastSample=millis();
    imu.sample();
  }
  bool linked = WiFi.status()==WL_CONNECTED && WiFi.channel()==CHANNEL &&
                WiFi.SSID()==SSID && WiFi.gatewayIP()!=IPAddress(0,0,0,0);
  if (linked!=online) {
    online=linked;
    requested=0;
    feedbackTime=0;
    control.stop();
    if (online) control.begin(7099);
  }
  if (!online && millis()-lastWifi>=10000) {
    lastWifi=millis();
    esp_wifi_set_channel(CHANNEL,WIFI_SECOND_CHAN_NONE);
    WiFi.reconnect();
  }
  if (online && millis()-lastPing>=1000) {
    lastPing=millis();
    udpPair(1,1);
  }
  if (online && control.parsePacket()>0) {
    if (control.remoteIP()==WiFi.gatewayIP() && control.read(feedback,7)==7) feedbackTime=millis();
    control.clear();
  }
  Event event;
  while (xQueueReceive(inbox,&event,0)) {
    Packet &p=event.pkt;
    uint16_t next=online && p.lens ? (p.token<<8)|p.lens : 0;
    lastRequest=millis();
    if (requested!=next) {
      requested=0;
      if (next) {
        for (int i=0;i<3;i++) udpPair(6,p.lens);
        requested=next;
      }
    }
  }
  if (millis()-lastRequest>3500) requested=0;
  if (millis()-lastStatus>=100) {
    lastStatus=millis();
    Packet p{STATUS,ID,(uint8_t)requested,(uint8_t)(requested>>8),++sequence};
    char rx[40]="null";
    if (feedbackTime && millis()-feedbackTime<3000)
      snprintf(rx,sizeof rx,"[%u,%u,%u,%u,%u,%u,%u]",feedback[0],feedback[1],feedback[2],feedback[3],feedback[4],feedback[5],feedback[6]);
    p.total=snprintf((char*)p.data,sizeof p.data,
      "{\"ms\":%lu,\"wifi\":%s,\"channel\":%d,\"ip\":\"%s\",\"rssi\":%d,\"camera\":%u,\"drops\":%lu,\"feedback\":%s,\"imu\":%s}",
      millis(),online?"true":"false",CHANNEL,WiFi.gatewayIP().toString().c_str(),online?WiFi.RSSI():0,cameraState,(unsigned long)dropped,rx,imu.json);
    if (p.total<sizeof p.data) radioSend(peers[0],p,HEADER+p.total);
  }
  delay(1);
}

void setup() {
  Serial.begin(921600);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  uint8_t mac[6];
  WiFi.macAddress(mac);
  if (memcmp(mac,OWN,6)) return;
  inbox=xQueueCreate(ID?3:18,sizeof(Event));
  txFree=xSemaphoreCreateBinary();
  if (!inbox || !txFree) return;
  xSemaphoreGive(txFree);
  ESP_ERROR_CHECK(esp_wifi_set_channel(CHANNEL,WIFI_SECOND_CHAN_NONE));
  ESP_ERROR_CHECK(esp_now_init());
  ESP_ERROR_CHECK(esp_now_set_pmk(PMK));
  for (const auto &p: peers) {
    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr,p.mac,6);
    memcpy(peer.lmk,p.key,16);
    peer.channel=CHANNEL;
    peer.ifidx=WIFI_IF_STA;
    peer.encrypt=true;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
  }
  ESP_ERROR_CHECK(esp_now_register_recv_cb(received));
  ESP_ERROR_CHECK(esp_now_register_send_cb([](const esp_now_send_info_t*,esp_now_send_status_t state){
    if (state!=ESP_NOW_SEND_SUCCESS) dropped++;
    xSemaphoreGive(txFree);
  }));
  if (ID) {
    Wire.begin(MPU_SDA,MPU_SCL,MPU_SDA==32?50000:100000);
    WiFi.setAutoReconnect(false);
    WiFi.begin(SSID,*PASSWORD ? PASSWORD : nullptr,CHANNEL);
    if (xTaskCreate(cameraTask,"camera",10240,nullptr,1,nullptr)!=pdPASS) cameraState=6;
  }
  ready=true;
}

void loop() {
  if (!ready) {
    Serial.printf("SWAMP station MAC %s | configure this board before use\n",WiFi.macAddress().c_str());
    delay(2000);
  } else if (ID) droneLoop();
  else hubLoop();
}
