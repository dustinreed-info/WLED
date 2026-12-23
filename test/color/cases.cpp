#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while(0)

static void resetColorState(BusDigital &bus) {
  bus = BusDigital{};
  bus._busPtr = &bus._fakeBus;
  BusDigital::resetDitherClock();
  Bus::_gAWM = AW_GLOBAL_DISABLED;
  Bus::_cct = -1;
  Bus::_cctBlend = 0;
  Bus::adaptiveWhite = false;
  BusManager::_useABL = false;
  applyGamma = false;
  gammaCorrectVal = 2.2f;
  realtimeMode = REALTIME_MODE_INACTIVE;
  realtimeOverride = REALTIME_OVERRIDE_NONE;
  realtimeHasWhite = false;
  fakeMicros = 100000U;
  WLEDGamma::calcGammaTable(2.2f);
}

int main() {
  std::cout << std::unitbuf;
  std::vector<std::pair<std::string, std::function<void()>>> cases;

  cases.push_back({"WLEDGamma::gammaT16 has exact endpoints, monotonicity, and sub-LSB dark resolution", [] {
    WLEDGamma::calcGammaTable(2.2f);
    CHECK(WLEDGamma::rawGamma16(0) == 0);
    CHECK(WLEDGamma::rawGamma16(255) == 255U * 256U);
    for (int i = 1; i < 256; i++) {
      CHECK(WLEDGamma::rawGamma16(i) >= WLEDGamma::rawGamma16(i - 1));
    }
    // Dark toe values 1..10 have distinct non-zero Q8.8 steps instead of collapsing to 0
    CHECK(WLEDGamma::rawGamma16(5) > 0 && WLEDGamma::rawGamma16(5) < 256);
    CHECK(WLEDGamma::rawGamma16(10) > WLEDGamma::rawGamma16(5));
  }});

  cases.push_back({"dimmed non-dithered shadows round to nearest instead of crushing dark hues", [] {
    BusDigital bus; resetColorState(bus);
    bus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;
    bus._bri16 = 128U << 8; // ~50.2%
    bus._ditherBits = 0;
    // Warm dark shadow (3,2,1): old truncating color_fade gave yellow (1,1,0); Q8.8 rounding preserves warm (2,1,1)
    bus.setPixelColor(0, RGBW32(3, 2, 1, 0));
    const uint32_t out = bus._fakeBus.pixels[0];
    CHECK(R(out) == 2 && G(out) == 1 && B(out) == 1 && W(out) == 0);
  }});

  cases.push_back({"3-bit and 2-bit ordered dithering have zero DC bias and no near-black flash", [] {
    BusDigital bus; resetColorState(bus);
    bus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;

    // 3-bit dither across all 8 phases for exact fractional steps (0/8..8/8) and near-black frac=1
    bus._ditherBits = 3;
    // frac = 1/256 (q8 = 1): old uncentered {0,128,...} flashed 1/8 = 12.5%; centered {16,...} stays 0!
    unsigned sumNearBlack = 0;
    for (int f = 0; f < 8; f++) {
      bus._ditherPhase = f;
      bus.setPixelColorQ8(0, 1, 0, 0, 0);
      sumNearBlack += R(bus._fakeBus.pixels[0]);
    }
    CHECK(sumNearBlack == 0);

    // Exact 50% (q8 = 128) -> 4 of 8 frames = 0.500
    unsigned sumHalf = 0;
    for (int f = 0; f < 8; f++) {
      bus._ditherPhase = f;
      bus.setPixelColorQ8(0, 128, 0, 0, 0);
      sumHalf += R(bus._fakeBus.pixels[0]);
    }
    CHECK(sumHalf == 4);

    // Average error across all 256 fractional values (0..255) must be near zero (< 0.005 LSB)
    double signedErrSum = 0.0;
    for (uint16_t frac = 0; frac < 256; frac++) {
      unsigned hits = 0;
      for (int f = 0; f < 8; f++) {
        bus._ditherPhase = f;
        bus.setPixelColorQ8(0, frac, 0, 0, 0);
        hits += R(bus._fakeBus.pixels[0]);
      }
      signedErrSum += (hits / 8.0) - (frac / 256.0);
    }
    CHECK(std::fabs(signedErrSum / 256.0) < 0.005);

    // 2-bit dither (4 phases): exact 25%, 50%, 75%
    bus._ditherBits = 2;
    for (int target : {1, 2, 3}) {
      unsigned hits = 0;
      for (int f = 0; f < 4; f++) {
        bus._ditherPhase = f;
        bus.setPixelColorQ8(0, target * 64, 0, 0, 0);
        hits += R(bus._fakeBus.pixels[0]);
      }
      CHECK((int)hits == target);
    }
  }});

  cases.push_back({"SK6812 AUTO_ACCURATE runs in Q8.8 before dithering with exact average and no W/RGB flicker", [] {
    BusDigital bus; resetColorState(bus);
    bus._autoWhiteMode = RGBW_MODE_AUTO_ACCURATE;
    bus._bri16 = 64U << 8; // 25.1%
    bus._ditherBits = 3;
    // Slightly warm dark gray (12, 11, 10) at 25% -> linear Q8.8 ≈ (3.01, 2.76, 2.51)
    // Pre-dither Q8.8 auto-white -> W ≈ 2.51, residual R ≈ 0.50, G ≈ 0.25, B = 0
    double avgR = 0, avgG = 0, avgB = 0, avgW = 0;
    for (int f = 0; f < 8; f++) {
      bus._ditherPhase = f;
      bus.setPixelColor(0, RGBW32(12, 11, 10, 0));
      const uint32_t out = bus._fakeBus.pixels[0];
      CHECK(B(out) == 0); // residual B stays cleanly 0 on every frame
      CHECK(W(out) == 2 || W(out) == 3); // W never drops below 2
      avgR += R(out); avgG += G(out); avgB += B(out); avgW += W(out);
    }
    avgR /= 8.0; avgG /= 8.0; avgB /= 8.0; avgW /= 8.0;
    // Total emitted light (RGB + W) matches exact dimmed (12,11,10) * 64/255 = (3.01, 2.76, 2.51)
    CHECK(std::fabs((avgR + avgW) - 3.01) < 0.15);
    CHECK(std::fabs((avgG + avgW) - 2.76) < 0.15);
    CHECK(std::fabs((avgB + avgW) - 2.51) < 0.15);
  }});

  cases.push_back({"4-channel realtime RGBW stream bypasses autoWhiteCalc even when bus is AUTO_ACCURATE", [] {
    BusDigital bus; resetColorState(bus);
    bus._autoWhiteMode = RGBW_MODE_AUTO_ACCURATE;
    realtimeMode = REALTIME_MODE_DDP;
    realtimeHasWhite = true;
    // HyperHDR ICE RGBW calibrated pixel (R=10, G=12, B=8, W=40) must pass through untouched at bri=255
    bus.setPixelColor(0, RGBW32(10, 12, 8, 40));
    CHECK(bus._fakeBus.pixels[0] == RGBW32(10, 12, 8, 40));
    // When dimmed to 50%, still preserves all 4 channels proportionally without re-extracting W
    bus._bri16 = 128U << 8;
    bus._ditherBits = 0;
    bus.setPixelColor(0, RGBW32(10, 12, 8, 40));
    const uint32_t dim = bus._fakeBus.pixels[0];
    CHECK(R(dim) == 5 && G(dim) == 6 && B(dim) == 4 && W(dim) == 20);
    // Switching back to 3ch RGB re-enables AUTO_ACCURATE
    realtimeHasWhite = false;
    bus._bri16 = 255U << 8;
    bus.setPixelColor(0, RGBW32(10, 12, 8, 0));
    CHECK(bus._fakeBus.pixels[0] == RGBW32(2, 4, 0, 8));
  }});

  cases.push_back({"linear Kelvin WB applies identical physical tint whether applyGamma is ON or OFF", [] {
    BusDigital bus; resetColorState(bus);
    bus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;
    Bus::_cct = 3500; // warm 3500K white balance
    bus._ditherBits = 0;

    // Linear input (HyperHDR arlsDisableGammaCorrection ON -> applyGamma=false)
    applyGamma = false;
    bus.setPixelColor(0, RGBW32(255, 255, 255, 0));
    const uint32_t linOut = bus._fakeBus.pixels[0];

    // sRGB input (standalone WLED -> applyGamma=true)
    applyGamma = true;
    bus.setPixelColor(0, RGBW32(255, 255, 255, 0));
    const uint32_t gamOut = bus._fakeBus.pixels[0];

    CHECK(linOut == gamOut);
    // At 3500K, linear blue must be much lower than sRGB blue (~0.35 * 255 ≈ 88, not ~157)
    CHECK(R(linOut) == 255 && B(linOut) < 110);
  }});

  cases.push_back({"applyGamma + dimming scales linearly in Q8.8 without toe distortion", [] {
    BusDigital bus; resetColorState(bus);
    bus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;
    applyGamma = true;
    bus._ditherBits = 3;
    bus._bri16 = 128U << 8; // 50.2%
    // sRGB 128 at gamma 2.2 -> linear ~55.5 -> dimmed 50.2% -> ~27.8
    double avg = 0;
    for (int f = 0; f < 8; f++) {
      bus._ditherPhase = f;
      bus.setPixelColor(0, RGBW32(128, 128, 128, 0));
      avg += R(bus._fakeBus.pixels[0]);
    }
    avg /= 8.0;
    const double expected = (WLEDGamma::rawGamma16(128) / 256.0) * (128.0 / 255.0);
    CHECK(std::fabs(avg - expected) < 0.2);
  }});

  cases.push_back({"WS2805 CCT Q8.8 split preserves ww+cw <= w rounding invariant", [] {
    BusDigital bus; resetColorState(bus);
    bus._type = TYPE_WS2805;
    bus._hasCCT = true;
    bus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;
    Bus::_cct = 127; // 50:50 split
    bus._ditherBits = 0;
    for (int w : {1, 2, 3, 13, 128, 255}) {
      uint16_t wwQ8 = 0, cwQ8 = 0;
      Bus::calculateCCTQ8((uint16_t)w << 8, 0, 127, wwQ8, cwQ8);
      CctPixel c = Bus::calculateCCT(RGBW32(0, 0, 0, w), 127);
      CHECK(c.ww + c.cw == w);
    }
  }});

  cases.push_back({"adaptive _ditherBits switches cleanly across 3-bit, 2-bit, and hysteresis-guarded off", [] {
    BusDigital bus; resetColorState(bus);
    BusDigital::_lastShowUs = 100000U;
    fakeMicros = 108600U; BusDigital::advanceDitherClock(); CHECK(BusDigital::_ditherBits == 3); // 8.6ms (~116 FPS) -> 3-bit
    fakeMicros = 117900U; BusDigital::advanceDitherClock(); CHECK(BusDigital::_ditherBits == 3); // 9.3ms (~108 FPS) -> stays cleanly in 3-bit
    fakeMicros = 128400U; BusDigital::advanceDitherClock(); CHECK(BusDigital::_ditherBits == 3); // single 10.5ms WiFi jitter spike -> holds 3-bit
    fakeMicros = 139400U; BusDigital::advanceDitherClock(); CHECK(BusDigital::_ditherBits == 2); // 2nd consecutive 11.0ms (~91 FPS) -> cleanly 2-bit
    fakeMicros = 159400U; BusDigital::advanceDitherClock(); CHECK(BusDigital::_ditherBits == 2); // single 20ms spike -> hysteresis holds 2-bit
    fakeMicros = 179400U; BusDigital::advanceDitherClock(); CHECK(BusDigital::_ditherBits == 0); // 2nd consecutive slow frame -> cleanly off
    fakeMicros = 187400U; BusDigital::advanceDitherClock(); CHECK(BusDigital::_ditherBits == 3); // recovers immediately at 8.0ms
  }});

  cases.push_back({"needsRealtimeDitherRefresh respects wire-time budget and fractional work", [] {
    BusDigital bus; resetColorState(bus);
    bus._frameTimeUs = 7880; // ~200 SK6812 LEDs
    CHECK(!bus.needsRealtimeDitherRefresh(false)); // bri=255, !gamma, !WB, 8-bit -> no extra refreshes
    CHECK(bus.needsRealtimeDitherRefresh(true));   // 16-bit RGB48 input -> needs dither refresh
    bus._bri16 = 128U << 8;
    CHECK(bus.needsRealtimeDitherRefresh(false));  // dimmed -> needs dither refresh
    bus._frameTimeUs = 14000; // ~360 SK6812 LEDs (too slow for flicker-free dither)
    CHECK(!bus.needsRealtimeDitherRefresh(true));
  }});

  cases.push_back({"ABL scalePixel8Bit rounds instead of crushing dark shadows", [] {
    TestColorEncoder enc;
    uint8_t px[4] = {1, 2, 3, 0};
    enc.scalePixel8Bit(px, 129); // ~50% ABL (newBri=128 -> scale=129)
    // Old truncating gave {0, 1, 1, 0}; rounded gives {1, 1, 2, 0} and keeps 0 exact
    CHECK(px[0] == 1 && px[1] == 1 && px[2] == 2 && px[3] == 0);
    uint8_t zero[4] = {255, 128, 1, 64};
    enc.scalePixel8Bit(zero, 0);
    CHECK(zero[0] == 0 && zero[1] == 0 && zero[2] == 0 && zero[3] == 0);
    uint8_t maxv[4] = {255, 255, 255, 255};
    enc.scalePixel8Bit(maxv, 255); // newBri=254 -> scale=255, must not overflow uint8_t
    CHECK(maxv[0] == 254 && maxv[1] == 254 && maxv[2] == 254 && maxv[3] == 254);
  }});

  cases.push_back({"XOR spatial + inter-channel anti-phase dithering eliminates traveling waves and cuts luminance flicker", [] {
    BusDigital bus; resetColorState(bus);
    bus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;
    realtimeMode = REALTIME_MODE_DDP;
    realtimeHasWhite = true;

    for (uint8_t bits : {uint8_t(3), uint8_t(2)}) {
      bus._ditherBits = bits;
      const int phases = (bits == 3) ? 8 : 4;
      // 1. Exact temporal mean = 0.500 on every channel (R, G, B, W) for every pixel index 0..7
      for (unsigned pix = 0; pix < 8; pix++) {
        unsigned sumR = 0, sumG = 0, sumB = 0, sumW = 0;
        for (int f = 0; f < phases; f++) {
          bus._ditherPhase = f;
          bus.setPixelColorQ8(pix, 128, 128, 128, 128);
          const uint32_t out = bus._fakeBus.pixels[pix];
          // Inter-channel anti-phase: R and G are strictly opposite at 50% (never both 0 or both 1 -> never blinks black<->white)
          CHECK(R(out) != G(out));
          CHECK(B(out) != W(out));
          sumR += R(out); sumG += G(out); sumB += B(out); sumW += W(out);
        }
        CHECK((int)sumR == phases / 2 && (int)sumG == phases / 2 && (int)sumB == phases / 2 && (int)sumW == phases / 2);
      }
      // 2. Spatial anti-phase: every consecutive pair (2k, 2k+1) has exact constant sum = 1 on EVERY frame (zero traveling wave!)
      for (int f = 0; f < phases; f++) {
        bus._ditherPhase = f;
        for (unsigned pix = 0; pix < 8; pix++) bus.setPixelColorQ8(pix, 128, 128, 128, 128);
        for (unsigned pair = 0; pair < 8; pair += 2) {
          const uint32_t a = bus._fakeBus.pixels[pair];
          const uint32_t b = bus._fakeBus.pixels[pair + 1];
          CHECK(R(a) + R(b) == 1 && G(a) + G(b) == 1 && B(a) + B(b) == 1 && W(a) + W(b) == 1);
        }
      }
    }
  }});

  cases.push_back({"16-bit DDP RGBW64 passes through setPixelColorQ8 with dimming and anti-phase W dithering", [] {
    BusDigital bus; resetColorState(bus);
    bus._autoWhiteMode = RGBW_MODE_AUTO_ACCURATE;
    realtimeMode = REALTIME_MODE_DDP;
    realtimeHasWhite = true;
    bus._bri16 = 128U << 8; // ~50.2%
    bus._ditherBits = 3;
    // Input Q8.8: R=10.5 (2688), G=12.25 (3136), B=8.75 (2240), W=40.5 (10368)
    // Must bypass AUTO_ACCURATE and preserve exact dimmed ratios across all 4 channels
    double sumR = 0, sumG = 0, sumB = 0, sumW = 0;
    for (int f = 0; f < 8; f++) {
      bus._ditherPhase = f;
      bus.setPixelColorQ8(0, 2688, 3136, 2240, 10368);
      const uint32_t out = bus._fakeBus.pixels[0];
      sumR += R(out); sumG += G(out); sumB += B(out); sumW += W(out);
    }
    const double scale = ((128U << 8) + 128U) / 65536.0;
    CHECK(std::fabs(sumR / 8.0 - 10.5 * scale) < 0.15);
    CHECK(std::fabs(sumG / 8.0 - 12.25 * scale) < 0.15);
    CHECK(std::fabs(sumB / 8.0 - 8.75 * scale) < 0.15);
    CHECK(std::fabs(sumW / 8.0 - 40.5 * scale) < 0.15);
  }});

  cases.push_back({"Independent current estimates reset on limited and exempt outputs", [] {
    BusDigital limited, exempt;
    resetColorState(limited); resetColorState(exempt);
    limited._milliAmpsLimit = 900;
    limited._colorSum = exempt._colorSum = 32U * 4U * 255U;
    limited.estimateCurrent();
    exempt.estimateCurrent();
    limited.applyBriLimit(0);
    exempt.applyBriLimit(0);
    CHECK(limited._colorSum == 0 && exempt._colorSum == 0);
    CHECK(limited._milliAmpsTotal == 900 && exempt._milliAmpsTotal == 1792);
    CHECK(limited._fakeBus.lastScale == 129 && exempt._fakeBus.lastScale == 255);
    exempt.estimateCurrent();
    CHECK(exempt._milliAmpsTotal == 32);
    CHECK(limited._milliAmpsTotal == 900);
  }});

  cases.push_back({"Large WS2805 estimates remain above 65535 mA before limiting", [] {
    BusDigital bus; resetColorState(bus);
    bus._type = TYPE_WS2805;
    bus._hasCCT = true;
    bus._len = 1200;
    bus._milliAmpsLimit = 8000;
    bus._colorSum = uint32_t(bus._len) * 5U * 255U;
    bus.estimateCurrent();
    CHECK(bus._milliAmpsTotal == 67200U);
    bus.applyBriLimit(0);
    CHECK(bus._fakeBus.lastScale == 31 && bus._milliAmpsTotal == 8000U);
    CHECK(bus._colorSum == 0);
  }});

  cases.push_back({"Strip monitor samples only on demand, handles contention, rollover and reconfiguration", [] {
    StripMonitor monitor;
    StripFrame view{};
    unsigned calls = 0;
    auto fill = [&](StripFrame& frame) {
      ++calls;
      CHECK(!monitor.request(view)); // a busy writer never exposes a partial sample
      frame.count = 1;
      frame.outputs[0].sums[3] = calls;
    };
    monitor.onShow(100, fill);
    CHECK(calls == 0 && !monitor.request(view));
    monitor.onShow(UINT32_MAX - 100U, fill);
    CHECK(calls == 1 && monitor.request(view));
    CHECK(view.shows == 2 && view.outputs[0].sums[3] == 1);
    monitor.onShow(148, fill); // 249 ms later
    CHECK(calls == 1);
    monitor.onShow(149, fill);
    CHECK(calls == 2 && monitor.request(view));
    CHECK(view.shows == 4 && view.outputs[0].sums[3] == 2);
    monitor.invalidate();
    CHECK(!monitor.request(view));
    monitor.onShow(150, [](StripFrame& frame) { CHECK(!frame.more && frame.count == 0); });
    CHECK(monitor.request(view) && view.count == 0 && view.shows == 5);
    monitor.onShow(450, [](StripFrame&) {});
    monitor.onShow(800, fill);
    CHECK(calls == 2);
  }});

  cases.push_back({"Channel totals follow wire order, omit skipped LEDs and preserve both white channels", [] {
    TestOutput output;
    uint32_t sum[5]{};
    uint8_t pixels[]{255,255,255,255,255, 2,1,3,5,4, 7,6,8,10,9};
    output._numPixels = 3;
    output._pixelData = pixels;
    output._encoder._pixelFormat = output._encoder._bytesPerPixel = 5;
    output._encoder._idxW = 4;
    output._encoder._idxCW = 3;
    CHECK(output.sumWhiteChannels(1, 2, 5, sum));
    CHECK(sum[0] == 7 && sum[1] == 9 && sum[2] == 11 && sum[3] == 13 && sum[4] == 15);
    CHECK(!output.sumWhiteChannels(2, 2, 5, sum));
    CHECK(!output.sumWhiteChannels(3, 1, 5, sum));
    CHECK(!output.sumWhiteChannels(1, 1, 4, sum));
    output._encoder._pixelFormat = 0x45; // custom mapping
    CHECK(!output.sumWhiteChannels(0, 3, 5, sum));
    output._encoder._pixelFormat = output._encoder._bytesPerPixel = 4;
    output._encoder._idxW = 3;
    output._encoder._invertMask = 1;
    CHECK(!output.sumWhiteChannels(0, 3, 4, sum));
    output._encoder._invertMask = 0;
    output._pixelData = pixels + 5;
    output._numPixels = 1;
    uint32_t rgbw[5]{};
    CHECK(output.sumWhiteChannels(0, 1, 4, rgbw));
    CHECK(rgbw[0] == 1 && rgbw[1] == 2 && rgbw[2] == 3 && rgbw[3] == 5 && !rgbw[4]);
    output._pixelData = nullptr;
    CHECK(!output.sumWhiteChannels(0, 1, 4, rgbw));
  }});

  cases.push_back({"WS2805 adaptive white honors neutral, calibration, noise floor and overrides", [] {
    BusDigital bus; resetColorState(bus);
    bus._type = TYPE_WS2805;
    bus._hasCCT = true;
    bus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;
    Bus::_cct = 102;
    realtimeMode = REALTIME_MODE_DDP;
    realtimeHasWhite = true;
    auto encoded = [&](unsigned r, unsigned b) {
      bus.setPixelColorQ8(0, r << 8, 0, b << 8, 100U << 8);
      CctPixel out{};
      out.wwcw = bus._fakeBus.wwcw[0];
      return out;
    };
    const auto fixed = encoded(255, 0);
    CHECK(fixed.ww == 60 && fixed.cw == 40);
    Bus::adaptiveWhite = true;
    CHECK(encoded(255, 255).wwcw == fixed.wwcw && encoded(2, 0).wwcw == fixed.wwcw);
    const auto red = encoded(255, 0), blue = encoded(0, 255);
    CHECK(red.ww > fixed.ww && blue.ww < fixed.ww);
    CHECK(red.ww + red.cw == 100 && blue.ww + blue.cw == 100);
    realtimeHasWhite = false;
    CHECK(encoded(255, 0).wwcw == fixed.wwcw);
    realtimeHasWhite = true;
    realtimeOverride = REALTIME_OVERRIDE_ONCE;
    CHECK(encoded(255, 0).wwcw == fixed.wwcw);
    realtimeOverride = REALTIME_OVERRIDE_NONE;
    for (int blend : {-80, 80}) {
      Bus::_cctBlend = blend;
      CHECK(encoded(255, 0).wwcw == encoded(0, 255).wwcw);
    }
    Bus::_cctBlend = 0;
    for (int cct : {0, 255}) {
      Bus::_cct = cct;
      CHECK(encoded(255, 0).wwcw == encoded(0, 255).wwcw);
    }
  }});

  cases.push_back({"WS2805 complementary ranks keep separate warm and cool means and bound the combined swing", [] {
    BusDigital bus; resetColorState(bus);
    bus._type = TYPE_WS2805;
    bus._hasCCT = true;
    bus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;
    for (unsigned bits : {2U, 3U}) for (int blend : {-85, 0, 85}) {
      bus._ditherBits = bits;
      const unsigned step = 256U >> bits;
      Bus::_cctBlend = blend;
      for (int cct = 0; cct < 256; ++cct) {
        Bus::_cct = cct;
        for (unsigned w : {1U, 16U, 17U, 127U, 128U, 239U, 240U, 241U, 256U, 2559U, 65280U}) {
          uint16_t ww, cw;
          Bus::calculateCCTQ8(w, 0, cct, ww, cw);
          unsigned warm = 0, cool = 0, lo = 510, hi = 0;
          for (unsigned phase = 0; phase < (1U << bits); ++phase) {
            bus._ditherPhase = phase;
            bus.setPixelColorQ8(9, 0, 0, 0, w);
            CctPixel out{};
            out.wwcw = bus._fakeBus.wwcw[9];
            warm += out.ww;
            cool += out.cw;
            const unsigned combined = out.ww + out.cw;
            lo = std::min(lo, combined);
            hi = std::max(hi, combined);
          }
          CHECK(hi - lo <= 1);
          CHECK(warm == (ww + step / 2U - 1U) / step && cool == (cw + step / 2U - 1U) / step);
        }
      }
    }
  }});

  cases.push_back({"Uniform RGBW and RGBCCT fields balance odd and even LEDs over each 16-pixel span", [] {
    BusDigital bus; resetColorState(bus);
    bus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;
    bus._ditherBits = 3;
    Bus::_cct = 105;
    for (unsigned bits : {2U, 3U}) for (const auto type : {TYPE_WS2805, TYPE_SK6812_RGBW}) {
      bus._ditherBits = bits;
      bus._type = type;
      bus._hasCCT = type == TYPE_WS2805;
      for (unsigned q = 0; q <= 255; ++q) {
        for (unsigned phase = 0; phase < 8; ++phase) {
          bus._ditherPhase = phase;
          int delta[5]{};
          for (unsigned i = 0; i < 16; ++i) {
            bus.setPixelColorQ8(i, q, 255 - q, 3 * q, 7 * q);
            const uint32_t c = bus._fakeBus.pixels[i];
            CctPixel out{};
            out.wwcw = bus._fakeBus.wwcw[i];
            const int sign = i % 2 ? 1 : -1;
            delta[0] += sign * R(c);
            delta[1] += sign * G(c);
            delta[2] += sign * B(c);
            delta[3] += sign * (bus._hasCCT ? out.ww : W(c));
            delta[4] += sign * out.cw;
          }
          for (int d : delta) CHECK(d == 0);
        }
      }
    }
  }});

  cases.push_back({"SK6812 eight-phase whites complement red thresholds and keep the nearest duty", [] {
    BusDigital bus; resetColorState(bus);
    bus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;
    bus._ditherBits = 3;
    for (unsigned q = 0; q <= 255; ++q) {
      unsigned white = 0;
      for (unsigned phase = 0; phase < 8; ++phase) {
        bus._ditherPhase = phase;
        bus.setPixelColorQ8(3, 257 - q, 0, 0, q);
        const uint32_t c = bus._fakeBus.pixels[3];
        white += W(c);
        CHECK(R(c) + W(c) == 1);
      }
      CHECK(white == (q + 15U) / 32U);
    }
  }});

  cases.push_back({"Multi-bus split, reversed, and skipped outputs match single-strip globalPix dithering and stay phase-locked", [] {
    BusDigital single, busA, busB, hwBus;
    resetColorState(single);
    busA = BusDigital{}; busA._busPtr = &busA._fakeBus;
    busB = BusDigital{}; busB._busPtr = &busB._fakeBus;
    hwBus = BusDigital{}; hwBus._busPtr = &hwBus._fakeBus;
    single._autoWhiteMode = busA._autoWhiteMode = busB._autoWhiteMode = hwBus._autoWhiteMode = RGBW_MODE_MANUAL_ONLY;
    realtimeMode = REALTIME_MODE_DDP;
    realtimeHasWhite = true;

    single._start = 0; single._len = 16;
    busA._start = 0;   busA._len = 7;
    busB._start = 7;   busB._len = 9; busB._reversed = true; busB._skip = 2;
    hwBus._isSoftwareDimmed = false;

    // Showing multiple buses in one presentation frame must not advance or desync the shared dither phase.
    BusDigital::_lastShowUs = 100000U;
    fakeMicros = 108000U;
    const uint8_t phaseBefore = BusDigital::_ditherPhase;
    busA.show();
    busB.show();
    CHECK(BusDigital::_ditherPhase == phaseBefore);
    BusDigital::advanceDitherClock();
    CHECK(BusDigital::_ditherBits == 3 && BusDigital::_ditherPhase == ((phaseBefore + 1U) & 7U));

    for (uint8_t bits : {uint8_t(3), uint8_t(2)}) {
      BusDigital::_ditherBits = bits;
      for (unsigned phase = 0; phase < 8; ++phase) {
        BusDigital::_ditherPhase = phase;
        for (unsigned g = 0; g < 16; ++g) {
          single.setPixelColorQ8(g, 128, 64, 192, 96);
          if (g < 7) busA.setPixelColorQ8(g, 128, 64, 192, 96);
          else       busB.setPixelColorQ8(g - 7, 128, 64, 192, 96);
        }
        // Every logical pixel must match single-strip dithering bit-for-bit across the bus seam.
        for (unsigned g = 0; g < 16; ++g) {
          uint32_t splitOut = 0;
          if (g < 7) {
            splitOut = busA._fakeBus.pixels[g];
          } else {
            const unsigned wireIdx = (busB._len - (g - 7) - 1) + busB._skip;
            splitOut = busB._fakeBus.pixels[wireIdx];
          }
          CHECK(splitOut == single._fakeBus.pixels[g]);
        }
        // Non-software-dimmed bus must still bypass dithering (exact round-to-nearest) even when shared clock is active.
        hwBus.setPixelColorQ8(0, 128, 127, 255, 0);
        const uint32_t hwOut = hwBus._fakeBus.pixels[0];
        CHECK(R(hwOut) == 1 && G(hwOut) == 0 && B(hwOut) == 1 && W(hwOut) == 0);
      }
    }

    BusDigital::resetDitherClock();
    CHECK(BusDigital::_ditherBits == 0 && BusDigital::_ditherPhase == 0 && BusDigital::_lastShowUs == 0);
  }});

  unsigned failures = 0;
  for (const auto& entry : cases) {
    try {
      entry.second();
      std::cout << "PASS " << entry.first << '\n';
    } catch (const std::exception& e) {
      failures++;
      std::cout << "FAIL " << entry.first << ": " << e.what() << '\n';
    }
  }
  std::cout << (cases.size() - failures) << '/' << cases.size() << " color cases passed\n";
  return failures ? 1 : 0;
}
