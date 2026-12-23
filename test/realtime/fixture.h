// Host fixtures for the actual realtime ingress functions, without an ESP SDK.
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <deque>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#include <arpa/inet.h>
#include <cstring>
using byte=uint8_t;
#define F(s) s
#define PSTR(s) s
#define BLACK 0
#define DEBUG_PRINTLN(...)
#define DEBUG_PRINTF_P(...)
#define VERSION 2607201
#define JSON_LOCK_SERIAL 1
#define ERR_NOBUF 3
#define UDP_IN_MAXSIZE 1472
#define PRESUMED_NETWORK_DELAY 3
#define TOKI_TS_UDP 10
#define TOKI_TS_UDP_SEC 20
#define TOKI_TS_SEC 25
#define TOKI_TS_UDP_NTP 110
#define RGBW32(r,g,b,w) ((uint32_t(w)<<24)|(uint32_t(r)<<16)|(uint32_t(g)<<8)|uint32_t(b))
inline uint8_t R(uint32_t c) { return c >> 16; }
inline uint8_t G(uint32_t c) { return c >> 8; }
inline uint8_t B(uint32_t c) { return c; }
inline uint8_t W(uint32_t c) { return c >> 24; }
/* CONSTANTS */
void recordDdpPresentation();
bool deferDdpRepeat(uint32_t now);
uint32_t fakeTime=100;
uint32_t millis() { return fakeTime; }
void yield() {}
bool serialCanRX=true, serialCanTX=true, useMainSegmentOnly=false, realtimeRespectLedMaps=true, realtimeHasWhite=false;
bool e131SkipOutOfSequence=true, arlsForceMaxBri=false, e131NewData=false, e131NewDataPushed=false;
byte realtimeOverride=0, realtimeMode=0, bri=77, briT=77, briLast=77;
uint16_t briT16=77<<8, briOld16=77<<8; // Q8.8 transition brightness used by realtimeLock()
uint16_t transitionDelay=0;
uint32_t transitionStartTime=0;
bool transitionActive=false;
bool arlsDisableGammaCorrection=true;
float gammaCorrectVal=2.2f;
uint32_t notificationSentTime=0;
byte receiveGroups=1;
bool receiveNotificationBrightness=true, receiveNotificationColor=true, receiveNotificationEffects=true, receiveNotificationPalette=true;
bool receiveSegmentOptions=true, receiveSegmentBounds=true;
bool jsonTransitionOnce=false, stateChanged=false, nightlightActive=false;
byte nightlightDelayMins=0;
int16_t currentPlaylist=-1;
unsigned stateUpdatedCalls=0;
byte lastStateUpdatedCallMode=0;
void unloadPlaylist() { currentPlaylist=-1; }
void stateUpdated(byte callMode) { stateUpdatedCalls++; lastStateUpdatedCallMode=callMode; }
struct Toki {
  struct Time { uint32_t sec=0; uint16_t ms=0; };
  uint8_t timeSource=0;
  Time now{};
  uint8_t getTimeSource() const { return timeSource; }
  void adjust(Time&, uint32_t) {}
  void setTime(const Time& t, uint8_t ts) { now=t; timeSource=ts; }
  Time getTime() const { return now; }
  uint32_t msDifference(const Time&, const Time&) const { return 0; }
  bool isLater(const Time&, const Time&) const { return false; }
} toki;
namespace BusManager {
  bool busesReady=true;
  bool ditherRefreshNeeded=false;
  bool lastDitherSubLsb=false;
  bool canAllShow() { return busesReady; }
  bool needsRealtimeDitherRefresh(bool hasSubLsbInput = false) { lastDitherSubLsb=hasSubLsbInput; return ditherRefreshNeeded; }
  void updateGammaUse(bool = false) {}
}
uint32_t realtimeTimeout=0, realtimeTimeoutMs=2500;
struct {
  byte address[4]{};
  byte& operator[](size_t i) { return address[i]; }
  void operator=(uint32_t ip) { memcpy(address, &ip, 4); }
} realtimeIP;
struct e131_packet_t;
static void handleDDPPacket(e131_packet_t*, size_t, uint32_t sender = 0);
byte interfaceUpdateCallMode=CALL_MODE_INIT;
void updateInterfaces(byte) {}
int arlsOffset=0;
uint16_t DMXAddress=1;
byte e131LastSequenceNumber[16]={};
byte errorFlag=0;
bool failSerialAllocation=false;
unsigned serialAllocations=0, serialFrees=0;
size_t lastSerialAllocationSize=0;
void* allocate_buffer(size_t size, uint32_t) {
  serialAllocations++; lastSerialAllocationSize=size;
  return failSerialAllocation ? nullptr : std::malloc(size);
}
void p_free(void* p) { if (p) { serialFrees++; std::free(p); } }

struct Segment {
  size_t count=8;
  bool freeze=false;
  bool storageAvailable=true;
  bool selected=true;
  uint16_t start=0, stop=8, offset=0, startY=0, stopY=1, options=0;
  uint8_t grouping=1, spacing=0, map1D2D=0, opacity=255, mode=0, speed=128, intensity=128, palette=0;
  uint8_t custom1=0, custom2=0, custom3=0, check1=0, check2=0, check3=0;
  uint16_t cct=0;
  uint32_t segColors[3]={0,0,0};
  mutable std::vector<uint32_t> colors=std::vector<uint32_t>(8,0);
  unsigned length() const { return count; }
  bool isActive() const { return count>0 && storageAvailable; }
  bool isSelected() const { return selected; }
  void deactivate() { count=0; }
  void clear() { std::fill(colors.begin(),colors.end(),0); }
  void setColor(uint8_t slot, uint32_t c) { if (slot<3) segColors[slot]=c; }
  void setOpacity(uint8_t o) { opacity=o; }
  void setMode(uint8_t m) { mode=m; }
  void setPalette(uint8_t p) { palette=p; }
  void setCCT(uint16_t c) { cct=c; }
  void setGeometry(uint16_t s, uint16_t e, uint8_t g, uint8_t sp, uint16_t o, uint16_t sy, uint16_t ey, uint8_t m) {
    start=s; stop=e; grouping=g; spacing=sp; offset=o; startY=sy; stopY=ey; map1D2D=m; count=(e>s)?(e-s):0;
  }
  void setPixelColorRaw(unsigned n, uint32_t c) const { colors.at(n)=c; }
  uint32_t getPixelColorRaw(unsigned n) const { return n<colors.size() ? colors[n] : 0; }
};
struct WS2812FX {
  static constexpr unsigned getMaxSegments() { return 16; }
  std::vector<uint32_t> colors=std::vector<uint32_t>(8,0), shown=colors;
  uint32_t* _pixels=colors.data();
  uint16_t* _realtimeRgb16=nullptr;
  uint16_t _realtimeRgb16Len=0;
  uint16_t customMappingSize=0;
  uint16_t* customMappingTable=nullptr;
  Segment main;
  std::vector<Segment> extraSegments;
  byte mainSegmentId=0;
  unsigned segmentCount=1;
  unsigned shows=0;
  uint32_t lastShow=0;
  uint16_t frameTime=23;
  uint16_t lastTransition=0;
  uint16_t lastCCT=0;
  uint32_t timebase=0;
  uint16_t getFrameTime() const { return frameTime; }
  unsigned getLengthTotal() const { return colors.size(); }
  Segment& getMainSegment() { return main; }
  const Segment& getMainSegment() const { return main; }
  byte getMainSegmentId() const { return mainSegmentId; }
  unsigned getSegmentsNum() const { return segmentCount; }
  unsigned getActiveSegmentsNum() const {
    unsigned n = main.isActive() ? 1 : 0;
    for (size_t i = 0; i + 1 < segmentCount && i < extraSegments.size(); i++) if (extraSegments[i].isActive()) n++;
    return n;
  }
  Segment& getSegment(unsigned idx) {
    if (idx == 0) return main;
    if (idx - 1 >= extraSegments.size()) extraSegments.resize(idx);
    return extraSegments[idx - 1];
  }
  void appendSegment() {
    if (segmentCount < getMaxSegments()) {
      extraSegments.resize(segmentCount);
      segmentCount++;
    }
  }
  void suspend() {}
  void resume() {}
  void setTransition(uint16_t t) { lastTransition=t; }
  void setCCT(uint16_t c) { lastCCT=c; }
  void fill(uint32_t c) const;
  void resizePixels(size_t count) { colors.resize(count); shown.resize(count); _pixels=colors.data(); }
  void setPixelColor(unsigned n, uint32_t c) const;
  uint16_t getMappedPixelIndex(uint16_t index) const;
  uint16_t lastBri16=0;
  void setBrightness(uint8_t b, bool) { lastBri16=uint16_t(b)<<8; }
  void setBrightness16(uint16_t b, bool=false) { lastBri16=b; }
  uint16_t getTransition() const { return transitionDelay; }
  void trigger() {}
  void setRealtimePixelColor(unsigned i, uint32_t c);
  void setRealtimePixelColorQ8(unsigned i, uint16_t rQ8, uint16_t gQ8, uint16_t bQ8, uint16_t wQ8 = 0);
  void clearRealtimeRgb16();
  bool hasRealtimeRgb16() const { return _realtimeRgb16 != nullptr; }
  uint16_t brightestShow=0;
  void show() { brightestShow=std::max(brightestShow,lastBri16); if (realtimeMode==REALTIME_MODE_DDP) recordDdpPresentation(); shown=useMainSegmentOnly ? main.colors : colors; shows++; lastShow=fakeTime; }
  uint32_t getLastShow() const { return lastShow; }
  uint32_t getPixelColor(unsigned n) const;
  uint32_t getPixelColorNoMap(unsigned n) const;
  uint32_t getRealtimePixelColor(unsigned n) const;
} strip;
using Strip=WS2812FX;

struct e131_packet_t {
  uint8_t flags=DDP_FLAGS_VER1, sequenceNum=0, dataType=DDP_TYPE_RGB24, destination=DDP_ID_DISPLAY;
  uint32_t channelOffset=0;
  uint16_t dataLen=0;
  uint8_t data[1500]={};
};

struct FakeSerial {
  std::deque<byte> input;
  std::vector<byte> output;
  bool connected=true;
  unsigned printCalls=0, printfCalls=0;
  explicit operator bool() const { return connected; }
  unsigned available() const { return input.size(); }
  byte peek() const { return input.front(); }
  byte read() { byte b=input.front(); input.pop_front(); return b; }
  void write(byte b) { output.push_back(b); }
  template<class T> void print(const T&) { printCalls++; }
  template<class T> void println(const T&) { printCalls++; }
  void println() { printCalls++; }
  template<class... T> void printf_P(const char*, T...) { printfCalls++; }
  void setTimeout(unsigned) {}
} Serial;

struct JsonObject {};
struct Document {
  void clear() {}
  template<class T> T as() { return {}; }
  JsonObject createNestedObject(const char*) { return {}; }
} doc;
Document* pDoc=&doc;
struct DeserializationError { explicit operator bool() const { return true; } };
bool jsonLockAvailable=true;
bool requestJSONBufferLock(byte) { return jsonLockAvailable; }
void releaseJSONBufferLock() {}
bool deserializeState(JsonObject) { return false; }
DeserializationError deserializeJson(Document&, FakeSerial&) { return {}; }
void serializeState(JsonObject) {}
void serializeInfo(JsonObject) {}
void serializeJson(Document&, FakeSerial&) {}
void handleImprovPacket() {}
void updateBaudRate(uint32_t) {}
static void sendJSON() {}
static void sendBytes();

inline byte highByte(unsigned value) { return value >> 8; }
inline byte lowByte(unsigned value) { return value; }
inline byte qadd8(byte a, byte b) { return std::min(unsigned(a)+b,255u); }
