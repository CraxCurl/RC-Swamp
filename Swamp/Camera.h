#pragma once
// On-demand, bandwidth-limited preview. Never block IMU sampling on a camera socket.
namespace camera {
constexpr size_t LIMIT=60000;
uint8_t *frame;
uint16_t active, frameNo;
uint32_t lastFrame;
bool current() { return requested==active && WiFi.status()==WL_CONNECTED; }

void deliver(uint8_t kind, size_t length) {
  if (!current() || !length || length>LIMIT) return;
  lastFrame=millis();
  cameraState=kind;
  Packet p{kind,ID,(uint8_t)active,(uint8_t)(active>>8),++frameNo,0,(uint16_t)length};
  for (size_t i=0; i<length && current(); i+=sizeof p.data) {
    p.offset=i;
    size_t n=std::min(length-i,sizeof p.data);
    memcpy(p.data,frame+i,n);
    if (!radioSend(peers[0],p,HEADER+n)) { dropped++; break; }
    delay(2);
  }
}

bool request(WiFiClient &tcp, String method, String url, int seq, String extra, String &headers, String &body) {
  tcp.printf("%s %s RTSP/1.0\r\nCSeq: %d\r\n%s\r\n",method.c_str(),url.c_str(),seq,extra.c_str());
  headers=body="";
  uint32_t start=millis();
  while (current() && millis()-start<2300 && headers.length()<3072) {
    if (!tcp.available()) { delay(3); continue; }
    headers+=(char)tcp.read();
    if (headers.endsWith("\r\n\r\n")) break;
  }
  String original=headers;
  headers.toLowerCase();
  if (!headers.startsWith("rtsp/1.0 200") || !headers.endsWith("\r\n\r\n")) return false;
  int index=headers.indexOf("content-length:");
  int n=index<0 ? 0 : headers.substring(index+15).toInt();
  if (n>4096 || n<0) return false;
  while (body.length()<n && current() && millis()-start<3000) {
    if (tcp.available()) body+=(char)tcp.read(); else delay(2);
  }
  int sid=headers.indexOf("session:");
  if (sid>=0) headers=headers.substring(0,sid+8)+original.substring(sid+8);
  return body.length()==n;
}

String field(const String &s,const String &name) {
  int a=s.indexOf(name);
  if (a<0) return "";
  a+=name.length();
  String v=s.substring(a,s.indexOf('\n',a));
  v.trim();
  return v;
}

// RTP/JPEG types 0/1 and H.264 single NAL or FU-A IDR pictures.
void rtsp() {
  WiFiClient tcp;
  WiFiUDP udp;
  IPAddress ip=WiFi.gatewayIP();
  String root="rtsp://"+ip.toString()+":7070/webcam";
  if (!tcp.connect(ip,7070,900) || !udp.begin(5004)) return;
  String h,sdp;
  if (!request(tcp,"DESCRIBE",root,1,"Accept: application/sdp\r\n",h,sdp)) return;
  int v=sdp.indexOf("m=video");
  if (v<0) return;
  String video=sdp.substring(v,sdp.indexOf("\nm=",v));
  bool avc=video.indexOf("H264")>=0 || video.indexOf("h264")>=0;
  String track=field(video,"a=control:");
  if (!track.startsWith("rtsp://")) track=root+"/"+track;
  if (!request(tcp,"SETUP",track,2,"Transport: RTP/AVP;unicast;client_port=5004-5005\r\n",h,sdp)) return;
  // Session values can be case-sensitive. request() preserves them separately.
  String session=field(h,"session:");
  session=session.substring(0,session.indexOf(';'));
  if (!session.length() || !request(tcp,"PLAY",root,3,"Session: "+session+"\r\n",h,sdp)) return;
  uint8_t pkt[1600], params[1024];
  size_t n=0, head=0, config=0;
  uint16_t next=0;
  uint32_t stamp=0;
  lastFrame=millis();
  while (current() && millis()-lastFrame<6000) {
    int size=udp.parsePacket();
    if (!size) { delay(1); continue; }
    if (udp.remoteIP()!=ip || size>sizeof pkt || size<14) { udp.clear(); continue; }
    if (udp.read(pkt,size)!=size || (pkt[0]>>6)!=2) continue;
    int pos=12+4*(pkt[0]&15);
    if (pkt[0]&16) {
      if (pos+4>size) continue;
      pos+=4+4*(pkt[pos+2]*256+pkt[pos+3]);
    }
    if (pkt[0]&32) size-=pkt[size-1];
    if (pos+2>size) continue;
    uint8_t *b=pkt+pos;
    size_t len=size-pos;
    uint16_t seq=pkt[2]*256+pkt[3];
    uint32_t ts;
    memcpy(&ts,pkt+4,4);
    if (ts!=stamp || seq!=next) n=0;
    stamp=ts; next=seq+1;
    if (!avc) {
      if (len<8 || b[4]>1) continue;
      size_t offset=b[1]*65536+b[2]*256+b[3];
      if (!offset) {
        n=0;
        head=8;
        if (b[5]>=128) {
          if (len<12 || b[9] || b[10] || b[11]!=128) continue;
          head+=132;
        }
        if (len<head) continue;
      } else {
        if (!n || offset+head!=n) { n=0; continue; }
        b+=8; len-=8;
      }
    } else {
      uint8_t type=b[0]&31;
      static const uint8_t prefix[]={0,0,0,1};
      if (type==7 || type==8) {
        if (type==7) config=0;
        if (config+len+4<=sizeof params) {
          memcpy(params+config,prefix,4);
          memcpy(params+config+4,b,len);
          config+=4+len;
        }
        continue;
      }
      if (type!=5 && !(type==28 && (b[1]&31)==5)) continue;
      if (type==5 || (b[1]&128)) {
        memcpy(frame,params,config);
        memcpy(frame+config,prefix,4);
        n=config+4;
        if (type==28) frame[n++]=(b[0]&224)|5;
      } else if (!n) continue;
      if (type==28) { b+=2; len-=2; }
    }
    if (n+len>LIMIT) { n=0; cameraState=5; continue; }
    memcpy(frame+n,b,len); n+=len;
    if (pkt[1]&128) {
      if (millis()-lastFrame>=400) deliver(avc?AVC:RTP_JPEG,n);
      n=0;
    }
  }
}

void http(uint16_t port, bool snapshot) {
  WiFiClient tcp;
  IPAddress ip=WiFi.gatewayIP();
  if (!tcp.connect(ip,port,600)) return;
  tcp.printf("GET /?action=%s HTTP/1.0\r\nHost: %s:%u\r\n\r\n",snapshot?"snapshot":"stream",ip.toString().c_str(),port);
  size_t n=0;
  int prev=-1;
  lastFrame=millis();
  uint8_t bytes[1024];
  while (current() && millis()-lastFrame<3000 && (tcp.connected() || tcp.available())) {
    int count=tcp.read(bytes,sizeof bytes);
    if (count<1) { delay(3); continue; }
    for (int i=0;i<count;i++) {
      int c=bytes[i];
      if (!n && prev==255 && c==216) frame[n++]=255;
      if (n) {
        if (n>=LIMIT) { n=0; cameraState=5; }
        else frame[n++]=c;
        if (prev==255 && c==217) {
          if (n>100 && (snapshot || millis()-lastFrame>=400)) deliver(JPEG,n);
          n=0;
        }
      }
      prev=c;
    }
  }
}
} // namespace camera

void cameraTask(void *) {
  using namespace camera;
  frame=(uint8_t*)malloc(LIMIT);
  if (!frame) { cameraState=6; vTaskDelete(nullptr); return; }
  while (true) {
    active=requested;
    if (!active) { cameraState=0; delay(80); continue; }
    cameraState=1;
    delay(300);
    if (current()) rtsp();
    for (bool snapshot: {false,true}) for (uint16_t port: {8080,80}) {
      do {
        if (!current()) break;
        uint16_t before=frameNo;
        http(port,snapshot);
        if (before==frameNo) break;
        delay(400);
      } while (current());
    }
    delay(200);
  }
}
