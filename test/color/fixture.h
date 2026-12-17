// Host fixtures for the production WLED color pipeline (colors.cpp + bus_manager.cpp + WLEDpixelBus.h).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using byte = uint8_t;
#define RGBW32(r,g,b,w) (uint32_t((uint32_t(byte(w)) << 24) | (uint32_t(byte(r)) << 16) | (uint32_t(byte(g)) << 8) | uint32_t(byte(b))))
#define R(c) (byte((c) >> 16))
#define G(c) (byte((c) >> 8))
#define B(c) (byte(c))
#define W(c) (byte((c) >> 24))

template<typename T, typename A, typename B_t>
inline T constrain(T x, A lo, B_t hi) { return x < (T)lo ? (T)lo : (x > (T)hi ? (T)hi : x); }

/* CONSTANTS */

uint32_t fakeMicros = 0;
inline uint32_t micros() { return fakeMicros; }

bool applyGamma = false;
float gammaCorrectVal = 2.2f;
byte realtimeMode = REALTIME_MODE_INACTIVE;
byte realtimeOverride = REALTIME_OVERRIDE_NONE;
bool realtimeHasWhite = false;

struct CctPixel {
  union {
    uint16_t wwcw;
    struct {
      uint8_t ww;
      uint8_t cw;
    };
  };
};

struct CRGBW {
  union {
    uint32_t color32;
    struct { uint8_t b, g, r, w; };
  };
  CRGBW() : color32(0) {}
  CRGBW(uint32_t c) : color32(c) {}
  operator uint32_t() const { return color32; }
};

class WLEDGamma {
public:
  static void calcGammaTable(float gamma);
  static inline uint8_t rawGamma8(uint8_t val) { return gammaT[val]; }
  static inline uint16_t rawGamma16(uint8_t val) { return gammaT16[val]; }
  static inline uint8_t rawInverseGamma8(uint8_t val) { return gammaT_inv[val]; }
  static uint8_t gammaT[256];
  static uint8_t gammaT_inv[256];
  static uint16_t gammaT16[256];
};
#define gamma8(c) WLEDGamma::rawGamma8(c)
#define gamma16(c) WLEDGamma::rawGamma16(c)

void colorKtoRGB(uint16_t kelvin, byte* rgb);
uint32_t colorBalanceFromKelvin(uint16_t kelvin, uint32_t rgb);
void getKelvinBalanceLinearQ16(uint16_t kelvin, uint16_t gains[3]);
uint16_t approximateKelvinFromRGB(uint32_t rgb);

namespace BusManager {
  bool _useABL = false;
}

struct ColorOrderMap {
  uint8_t getPixelColorOrder(uint16_t, uint8_t def) const { return def; }
} _colorOrderMap;

inline void translateLegacyColorOrder(uint32_t &, CctPixel &, uint8_t, uint8_t, uint8_t, uint8_t) {}

struct FakePixelBus {
  uint8_t _busBri = 255;
  std::vector<uint32_t> pixels = std::vector<uint32_t>(32, 0);
  std::vector<uint16_t> wwcw = std::vector<uint16_t>(32, 0);
  unsigned shows = 0;
  uint8_t lastScale = 255;
  void scaleEncodeBuffer(uint8_t scale) { lastScale = scale; }
  uint8_t getBusBri() const { return _busBri; }
  void setPixelColor(unsigned pix, uint32_t c, uint16_t cct) {
    if (pix < pixels.size()) { pixels[pix] = c; wwcw[pix] = cct; }
  }
  void show() { shows++; }
};

struct Bus {
  static inline uint8_t _gAWM = AW_GLOBAL_DISABLED;
  static inline int16_t _cct = -1;
  static inline bool adaptiveWhite = false;
  static inline int8_t _cctBlend = 0;

  uint8_t _type = TYPE_SK6812_RGBW;
  uint16_t _bri16 = 255U << 8;
  uint8_t _totalBusBri = 255;
  uint8_t _autoWhiteMode = RGBW_MODE_AUTO_ACCURATE;
  uint16_t _start = 0;
  uint16_t _len = 32;
  bool _reversed = false;
  bool _valid = true;
  bool _hasRgb = true;
  bool _hasWhite = true;
  bool _hasCCT = false;

  bool hasWhite() const { return _hasWhite; }
  bool hasCCT() const { return _hasCCT; }
  bool is16bit() const { return false; }

  static void calculateCCTQ8(uint16_t wQ8, uint32_t rgbForKelvin, int16_t cctValue, uint16_t &wwQ8, uint16_t &cwQ8);
  static CctPixel calculateCCT(uint32_t c, int16_t cctValue);
  uint32_t autoWhiteCalc(uint32_t c, CctPixel &cctResult, int16_t cctValue, uint32_t cctRgb = 0) const;
  void autoWhiteCalcQ8(uint16_t &r, uint16_t &g, uint16_t &b, uint16_t &w, uint16_t &ww, uint16_t &cw, int16_t cctValue, uint32_t cctRgb = 0) const;
};

struct BusDigital : public Bus {
  uint8_t _skip = 0;
  uint8_t _colorOrder = 0;
  uint8_t _protocolType = TYPE_SK6812_RGBW;
  bool _hasColorOrderMap = false;
  bool _isSoftwareDimmed = true;
  static inline uint8_t _ditherBits = 0;
  static inline uint8_t _slowFrameCount = 0;
  static inline uint8_t _ditherPhase = 0;
  static inline uint32_t _lastShowUs = 0;
  uint32_t _frameTimeUs = 7880; // ~200 SK6812 LEDs
  uint8_t _milliAmpsPerLed = 55;
  uint32_t _colorSum = 0;
  uint32_t _milliAmpsTotal = 0;
  uint16_t _milliAmpsLimit = 0;
  uint16_t getLength() const { return _len; }
  void estimateCurrent();
  void applyBriLimit(uint8_t newBri);
  FakePixelBus _fakeBus;
  FakePixelBus* _busPtr = &_fakeBus;

  bool needsRealtimeDitherRefresh(bool hasSubLsbInput = false) const;
  static void resetDitherClock();
  static void advanceDitherClock();
  void show();
  void encodePixelQ8(unsigned pix, unsigned globalPix, uint16_t rQ8, uint16_t gQ8, uint16_t bQ8, uint16_t wQ8, uint32_t cRaw);
  void setPixelColor(unsigned pix, uint32_t c);
  void setPixelColorQ8(unsigned pix, uint16_t rQ8, uint16_t gQ8, uint16_t bQ8, uint16_t wQ8 = 0);
};
