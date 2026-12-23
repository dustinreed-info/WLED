#include "wled.h"
#ifdef ARDUINO_ARCH_ESP32
#include <atomic>
#endif

#define MAX_3_CH_LEDS_PER_UNIVERSE 170
#define MAX_4_CH_LEDS_PER_UNIVERSE 128
#define MAX_CHANNELS_PER_UNIVERSE 512

// forward declarations
static void handleDDPPacket(e131_packet_t* p, size_t packetLen, uint32_t sender);
static void handleArtnetPollReply(IPAddress ipAddress);
static void prepareArtnetPollReply(ArtPollReply *reply);
static void sendArtnetPollReply(ArtPollReply *reply, IPAddress ipAddress, uint16_t portAddress);

// Runtime state private to this file - previously WLED_GLOBAL, a leftover from
// when all state lived in one big extern block regardless of who used it.
static E131Priority highPriority(3);                              // E1.31 highest priority tracking, init = timeout in seconds
static byte e131LastSequenceNumber[E131_MAX_UNIVERSE_COUNT];       // to detect packet loss
static uint16_t pollReplyCount = 0;                                // count number of replies for ArtPoll node report
static uint32_t ddpPacketsRx = 0;
static uint32_t ddpDroppedSeq = 0;
static uint32_t ddpMaxGapMs = 0;
static uint32_t ddpLastRxMs = 0;

static uint32_t ddpPushCount = 0, ddpLastPushMs = 0;
static byte ddpBits = 0;
static bool ddpRgbw = false;
static uint32_t ddpSender, ddpDiscards, ddpGaps, ddpLastGapMs, ddpLongestGapMs;
#ifdef ARDUINO_ARCH_ESP32
static std::atomic<uint32_t> ddpLockMisses{0};
#endif

// Six ten-second buckets keep recent counts bounded without logging every frame.
struct DdpGaps {
  struct Counts { uint16_t shortGap = 0, mediumGap = 0, longGap = 0; };
  Counts buckets[6];
  uint32_t start = 0;
  byte index = 0;

  void advance(uint32_t now) {
    const uint32_t steps = (now - start) / 10000;
    start += steps * 10000;
    for (unsigned i = 0; i < steps && i < 6; ++i) {
      index = (index + 1) % 6;
      buckets[index] = {};
    }
  }

  void record(uint32_t now, uint32_t gap) {
    if (gap <= 50) return;
    advance(now);
    ++ddpGaps;
    ddpLastGapMs = gap;
    ddpLongestGapMs = std::max(ddpLongestGapMs, gap);
    ++buckets[index].shortGap;
    if (gap > 250) ++buckets[index].mediumGap;
    if (gap > 1000) ++buckets[index].longGap;
  }

  Counts recent(uint32_t now) {
    advance(now);
    Counts sum;
    for (const auto& bucket : buckets) {
      sum.shortGap += bucket.shortGap;
      sum.mediumGap += bucket.mediumGap;
      sum.longGap += bucket.longGap;
    }
    return sum;
  }
};
static DdpGaps ddpRecent;

// Fixed upper bounds in ms. The last bin holds intervals above one second.
static constexpr uint16_t DDP_BOUNDS[] = {0, 1, 2, 4, 6, 8, 10, 12, 16, 20, 25, 33, 50, 75, 100, 125, 150, 200, 250, 500, 1000};
static constexpr size_t DDP_BOUND_COUNT = sizeof(DDP_BOUNDS) / sizeof(*DDP_BOUNDS);

struct DdpTiming {
  uint32_t bins[DDP_BOUND_COUNT + 1] = {};
  uint32_t count = 0, previous = 0, longest = 0, longestAt = 0;
  uint32_t over250 = 0, over1000 = 0, bursts = 0;
  bool started = false, afterPause = false;
  struct Peak { uint32_t gap = 0, at = 0; };
  Peak peaks[4];

  // The first tightly spaced pair following a pause counts as one burst.
  void record(uint32_t now) {
    const uint32_t gap = now - previous;
    previous = now;
    if (!started) { started = true; return; }
    size_t bin = 0;
    while (bin < DDP_BOUND_COUNT && gap > DDP_BOUNDS[bin]) ++bin;
    ++bins[bin];
    ++count;
    if (gap > longest) { longest = gap; longestAt = now; }
    if (afterPause && gap <= 2) ++bursts;
    afterPause = gap > 50;
    if (!afterPause) return;
    if (gap > 250) ++over250;
    if (gap > 1000) ++over1000;
    // Retain a peak across several one-second polls, even when a smaller
    // interval follows it before the dashboard requests the next sample.
    Peak& peak = peaks[(now / 1000) % 4];
    if (now / 1000 != peak.at / 1000 || gap >= peak.gap) peak = {gap, now};
  }

  Peak recentPeak(uint32_t now) const {
    Peak best;
    for (const auto& p : peaks)
      if (now - p.at < 3000 && (p.gap > best.gap || (p.gap == best.gap && now - p.at < now - best.at))) best = p;
    return best;
  }

  uint32_t percentile(unsigned percent) const {
    uint32_t rank = count - uint32_t(uint64_t(count) * (100 - percent) / 100);
    for (size_t i = 0; i < DDP_BOUND_COUNT; ++i) {
      if (rank <= bins[i]) return DDP_BOUNDS[i];
      rank -= bins[i];
    }
    return longest;
  }
};

static DdpTiming ddpEntry, ddpLocked, ddpPresent;
// Count display-ready updates separately from datagrams and dither refreshes.
// Partial updates can accumulate into one presentation, so coalescing is not loss.
struct DdpDelivery {
  // The first repeat may wait up to four milliseconds past the usual
  // 8 ms tick. Keep it inside the four-phase dither period (12.5 ms).
  static constexpr uint32_t firstRepeatMs = 12;
  uint32_t ready = 0, coalesced = 0, cleared = 0, shown = 0;
  uint32_t arrivedAt = 0, lastAge = 0, maxAge = 0;
  uint32_t ageBins[DDP_BOUND_COUNT + 1] = {};
  uint32_t rapidReplacements = 0, heldRepeats = 0, pushAfterHold = 0;
  uint32_t windowStart = 0;
  uint8_t intervals = 0;
  bool pending = false, fastStream = false, holding = false;

  void queue(uint32_t arrival) {
    ++ready;
    if (pending) {
      ++coalesced;
      if (arrival - arrivedAt <= 2) ++rapidReplacements;
    }
    if (holding && arrival - arrivedAt <= firstRepeatMs) ++pushAfterHold;
    holding = false;

    // Measure complete frames, not datagrams. Bursts need to refill the
    // window after idle. A slow source keeps the normal dither cadence.
    if (!intervals || arrival - arrivedAt > 250) {
      windowStart = arrival;
      intervals = 1;
      fastStream = false;
    } else if (++intervals == 33) {
      const uint32_t elapsed = arrival - windowStart;
      fastStream = elapsed >= 32 * 5 && elapsed <= 32 * 10;
      windowStart = arrival;
      intervals = 1;
    }
    pending = true;
    arrivedAt = arrival;
  }

  void clear() {
    intervals = 0;
    holding = fastStream = false;
    if (pending) ++cleared;
    pending = false;
  }

  // Measure the latest contributing callback through submission to the buses.
  void present(uint32_t now) {
    pending = false;
    ++shown;
    lastAge = now - arrivedAt;
    maxAge = std::max(maxAge, lastAge);
    size_t bin = 0;
    while (bin < DDP_BOUND_COUNT && lastAge > DDP_BOUNDS[bin]) ++bin;
    ++ageBins[bin];
  }
};
static DdpDelivery ddpDelivery;
static uint32_t ddpWaitMaxMs;
#ifdef ARDUINO_ARCH_ESP32
// WebSocket and UDP can call the same decoder. Do not make either wait
// for a statistics reader or include realtime mutex waits in callback time.
static std::atomic_flag ddpEntryBusy = ATOMIC_FLAG_INIT;
static std::atomic<uint32_t> ddpEntryMisses{0};
#endif

static void recordDdpEntry(uint32_t now) {
#ifdef ARDUINO_ARCH_ESP32
  if (ddpEntryBusy.test_and_set(std::memory_order_acquire)) {
    ddpEntryMisses.fetch_add(1, std::memory_order_relaxed);
    return;
  }
#endif
  ddpEntry.record(now);
#ifdef ARDUINO_ARCH_ESP32
  ddpEntryBusy.clear(std::memory_order_release);
#endif
}

// Only defer a cached dither repeat. An incoming PUSH always takes the
// normal path. The upper bound is measured from arrival so a frame that
// already waited for a busy strip gets no additional scheduling delay.
bool deferDdpRepeat(uint32_t now) {
  if (!ddpDelivery.fastStream || ddpDelivery.pending || ddpBits != 16
      || now - ddpDelivery.arrivedAt >= DdpDelivery::firstRepeatMs) {
    ddpDelivery.holding = false;
    return false;
  }
  if (!ddpDelivery.holding) ++ddpDelivery.heldRepeats;
  ddpDelivery.holding = true;
  return true;
}

// Called under the frame guard immediately before handing pixels to the buses.
// Dither repeats, brightness ramps and packets replaced before show do not count.
void recordDdpPresentation() {
  if (!ddpDelivery.pending) return;
  const uint32_t now = millis();
  ddpDelivery.present(now);
  ddpPresent.record(now);
}

// HyperHDR uses one sequence per frame and full 1440-byte chunks. Learn that
// convention only after a complete frame. Sequence-per-packet and unnumbered
// senders keep the sparse channel update rules. A dedicated receiver can set
// WLED_DDP_FULL_FRAMES to 1 (strict from startup) or 0 (always sparse).
struct DdpStream {
  bool seenPush = false;
  byte fullFormat = 0, sequence = 0, format = 0;
  uint32_t covered = 0;

  bool strict(byte type, byte sn, uint32_t frameBytes) const {
#ifdef WLED_DDP_FULL_FRAMES
    return WLED_DDP_FULL_FRAMES && sn && frameBytes > 1440;
#else
    return sn && frameBytes > 1440 && fullFormat && fullFormat == type;
#endif
  }

  bool track(byte type, byte sn, uint32_t offset, uint16_t len, bool push, uint32_t frameBytes) {
    const bool requireFrame = strict(type, sn, frameBytes);
    if (!offset && len) {
      covered = 0;
      sequence = sn;
      format = type;
    }
    const bool contiguous = sn && sn == sequence && type == format &&
      (!len || offset == covered) && covered <= frameBytes && len <= frameBytes - covered;
    if (contiguous) covered += len;
    if (push) {
      const bool complete = contiguous && covered == frameBytes;
      if (complete && frameBytes > 1440) fullFormat = type;
      sequence = 0;
      return !requireFrame || complete;
    }
    // Only learn from the fork's chunk size. In strict mode any contiguous
    // partition is valid, including a separate empty PUSH at the end.
    if (!contiguous || (!requireFrame && len != 1440)) sequence = 0;
    return !requireFrame || contiguous;
  }
};
static DdpStream ddpStream;

// Keep the last displayed buffer immutable between datagrams. Record offsets as
// well as bytes because a sender may update just part of an RGBW pixel.
struct DdpPending {
  uint8_t *bytes = nullptr;
  size_t capacity = 0, used = 0;
  byte format = 0;
  bool failed = false;

  void discard(bool applied = false) {
    if (!applied && (used || failed)) ++ddpDiscards;
    used = 0;
    failed = false;
  }

  void append(uint32_t offset, const uint8_t *data, uint16_t len, byte type) {
    if (failed || !len) return;
    format = type;
    if (!bytes) {
      // One RGBW64 frame plus space for sparse datagram headers.
      capacity = size_t(strip.getLengthTotal()) * 9U + 64U;
      bytes = static_cast<uint8_t*>(allocate_buffer(capacity, BFRALLOC_PREFER_PSRAM));
    }
    if (!bytes || capacity - used < size_t(len) + sizeof(offset) + sizeof(len)) {
      failed = true;
      return;
    }
    memcpy(bytes + used, &offset, sizeof(offset));
    used += sizeof(offset);
    memcpy(bytes + used, &len, sizeof(len));
    used += sizeof(len);
    memcpy(bytes + used, data, len);
    used += len;
  }
};
static DdpPending ddpPending;

void clearDdpPending() {
  ddpDelivery.clear();
  ddpPending.discard();
  ddpStream = DdpStream{};
  p_free(ddpPending.bytes);
  ddpPending = DdpPending{};
}

void serializeDdpStats(JsonObject root, bool compact, bool bins) {
  // All callers own the shared JSON buffer. Cache only plain data here.
  // Never allocate, calculate percentiles or serialize while holding the guard.
  struct Snapshot {
    uint32_t at, rx, drop, maxGap, push, lastPush, discard, gaps, lastGap, longestGap;
    uint32_t lockMiss, entryMiss, waitMax;
    bool active, rgbw, fallback;
    byte bits;
    DdpGaps::Counts recent;
    DdpTiming entry, locked, present;
    DdpDelivery delivery;
  };
  static Snapshot sample{};
  static bool available = false;
  if (!available || millis() - sample.at >= 100) {
    auto capture = [&]() {
#ifdef ARDUINO_ARCH_ESP32
      RealtimeBufferGuard guard;
      if (!guard.locked || ddpEntryBusy.test_and_set(std::memory_order_acquire)) return;
#endif
      sample.entry = ddpEntry;
#ifdef ARDUINO_ARCH_ESP32
      ddpEntryBusy.clear(std::memory_order_release);
      sample.lockMiss = ddpLockMisses.load(std::memory_order_relaxed);
      sample.entryMiss = ddpEntryMisses.load(std::memory_order_relaxed);
#endif
      sample.at = millis();
      sample.locked = ddpLocked;
      sample.present = ddpPresent;
      sample.delivery = ddpDelivery;
      sample.waitMax = ddpWaitMaxMs;
      sample.rx = ddpPacketsRx;
      sample.drop = ddpDroppedSeq;
      sample.maxGap = ddpMaxGapMs;
      sample.push = ddpPushCount;
      sample.lastPush = ddpLastPushMs;
      sample.discard = ddpDiscards;
      sample.gaps = ddpGaps;
      sample.lastGap = ddpLastGapMs;
      sample.longestGap = ddpLongestGapMs;
      sample.recent = ddpRecent.recent(sample.at);
      sample.active = realtimeMode == REALTIME_MODE_DDP;
      sample.bits = ddpBits;
      sample.rgbw = ddpRgbw;
      sample.fallback = ddpBits == 16 && !strip.hasRealtimeRgb16();
      available = true;
    };
    capture();
  }
  if (compact) {
    root[F("uptime")] = millis()/1000 + getRolloverMillis()*4294967;
    root[F("live")] = sample.active;
    root[F("lm")] = sample.active ? F("DDP") : F("");
    root.createNestedObject(F("leds"))[F("fps")] = strip.getFps();
    if (available) root[F("cacheAge")] = uint32_t(millis() - sample.at);
  }
  if (!available || (!sample.rx && !sample.lockMiss)) return;
  JsonObject info = root.createNestedObject(F("ddp"));
  info[F("rx")] = sample.rx;
  info[F("drop")] = sample.drop;
  info[F("maxgap")] = sample.maxGap;
  info[F("push")] = sample.push;
#ifdef ARDUINO_ARCH_ESP32
  info[F("lockMiss")] = sample.lockMiss;
#endif
  info[F("discard")] = sample.discard;
  info[F("gaps")] = sample.gaps;
  info[F("lastGap")] = sample.lastGap;
  info[F("longestGap")] = sample.longestGap;
  info[F("recent50")] = sample.recent.shortGap;
  info[F("recent250")] = sample.recent.mediumGap;
  info[F("recent1000")] = sample.recent.longGap;
  if (sample.push) info[F("age")] = uint32_t(sample.at - sample.lastPush);
  if (sample.active && sample.bits) {
    info[F("format")] = sample.rgbw ? (sample.bits == 16 ? F("RGBW64") : F("RGBW32")) : (sample.bits == 16 ? F("RGB48") : F("RGB24"));
    info[F("fallback")] = sample.fallback;
  }
  if (!compact) return;

  info[F("entryMiss")] = sample.entryMiss;
  info[F("waitMax")] = sample.waitMax;
  info[F("bursts")] = sample.entry.bursts;
  if (bins) {
    JsonArray bounds = info.createNestedArray(F("bounds"));
    for (auto limit : DDP_BOUNDS) bounds.add(limit);
    // Keep the normal dashboard and /json/info response sizes unchanged.
    const DdpDelivery& d = sample.delivery;
    JsonObject delivery = info.createNestedObject(F("delivery"));
    delivery[F("ready")] = d.ready;
    delivery[F("coalesced")] = d.coalesced;
    delivery[F("rapidReplacements")] = d.rapidReplacements;
    delivery[F("heldRepeats")] = d.heldRepeats;
    delivery[F("pushAfterHold")] = d.pushAfterHold;
    delivery[F("cleared")] = d.cleared;
    delivery[F("shown")] = d.shown;
    delivery[F("pending")] = d.pending;
    if (d.pending) delivery[F("pendingAge")] = uint32_t(sample.at - d.arrivedAt);
    if (d.shown) {
      delivery[F("lastAge")] = d.lastAge;
      delivery[F("maxAge")] = d.maxAge;
    }
    JsonArray ageBins = delivery.createNestedArray(F("ageBins"));
    for (auto value : d.ageBins) ageBins.add(value);
  }
  auto timing = [&](JsonObject out, const DdpTiming& t) {
    out[F("n")] = t.count;
    out[F("over250")] = t.over250;
    out[F("over1000")] = t.over1000;
    if (t.count) {
      out[F("p95")] = t.percentile(95);
      out[F("p99")] = t.percentile(99);
      out[F("max")] = t.longest;
      out[F("maxAge")] = uint32_t(sample.at - t.longestAt);
      const auto peak = t.recentPeak(sample.at);
      if (peak.gap) {
        out[F("peak")] = peak.gap;
        out[F("peakAge")] = uint32_t(sample.at - peak.at);
      }
    }
    if (bins) {
      JsonArray histogram = out.createNestedArray(F("bins"));
      for (auto value : t.bins) histogram.add(value);
    }
  };
  timing(info.createNestedObject(F("callback")), sample.entry);
  timing(info.createNestedObject(F("locked")), sample.locked);
  timing(info.createNestedObject(F("present")), sample.present);
}

/*
 * E1.31 handler
 */

//DDP protocol support, called by handleE131Packet
//handles RGB and RGBW data, including byte offsets inside a pixel
static void handleDDPPacket(e131_packet_t* p, size_t packetLen, uint32_t sender) {
  const uint32_t arrival = millis();
  if (packetLen < DDP_HEADER_LEN) return; // too short to safely read any DDP header fields

  // reject control, status and config packets (not implemented)
  if (p->destination == DDP_ID_CONTROL || p->destination == DDP_ID_STATUS || p->destination == DDP_ID_CONFIG) return;

  // reject query and response packets (not implemented)
  if (p->flags & (DDP_FLAGS_QUERY | DDP_FLAGS_REPLY)) return;

  bool push = p->flags & DDP_FLAGS_PUSH; // push flag means "render now"
  if (!push && (p->flags & DDP_FLAGS_STORAGE)) return; // reject "from storage" flag but still let the push flag pass if set along with it

  const uint32_t channelOffset = ntohl(p->channelOffset);
  const uint16_t dataLen = ntohs(p->dataLen);
  uint8_t* data = p->data;
  unsigned c = 0;
  if (p->flags & DDP_FLAGS_TIME) c = 4; //packet has timecode flag, we do not support it, but data starts 4 bytes later

  // ensure the received packet is at least as long as the header claims
  if (packetLen < DDP_HEADER_LEN + c + dataLen) {
    DEBUG_PRINTLN("DDP packet incomplete");
    return;
  }

  recordDdpEntry(arrival);
#ifdef ARDUINO_ARCH_ESP32
  RealtimeBufferGuard rtGuard(5);
  if (!rtGuard.locked) {
    ddpLockMisses.fetch_add(1, std::memory_order_relaxed);
    return;
  }
#endif
  const uint32_t ddpNowMs = millis();
  ddpLocked.record(ddpNowMs);
  ddpWaitMaxMs = std::max(ddpWaitMaxMs, uint32_t(ddpNowMs - arrival));

  // Expire sequence history independently of the display's indefinite live hold.
  // Invalid or rejected datagrams must not postpone a sender restart.
  const uint32_t gapMs = ddpNowMs - ddpLastRxMs;
  const bool sameSender = ddpPacketsRx && ddpSender == sender;
  constexpr uint16_t indefiniteHold = 65000, defaultExpiryMs = 2500;
  const uint32_t expiry = realtimeTimeoutMs == indefiniteHold ? defaultExpiryMs : realtimeTimeoutMs;
  const bool active = sameSender && realtimeMode == REALTIME_MODE_DDP;
  if (!active || gapMs >= expiry) {
    // Keep the learned packet convention for a returning sender while held.
    const byte fullFormat = active ? ddpStream.fullFormat : 0;
    clearDdpPending();
    ddpStream.fullFormat = fullFormat;
    ddpBits = 0;
    e131LastSequenceNumber[0] = 0;
  }
  const byte sn = p->sequenceNum & 0x0F;
  const byte last = e131LastSequenceNumber[0];
  if (e131SkipOutOfSequence && last && sn) {
    // Sequence 0 disables ordering. The other values wrap from 15 to 1.
    const byte behind = (last + 15 - sn) % 15;
    if (behind && behind <= 4) { ++ddpDroppedSeq; return; }
  }
  const byte format = (!dataLen && push && ddpPending.used) ? ddpPending.format : p->dataType & 0x3F;
  const bool ddpIs16BitRgbw = format == 0x1C;
  const bool ddpIs16Bit = ddpIs16BitRgbw || format == 0x0C;
  const unsigned ddpChannelsPerLed = (format & 0x38) == 0x18 ? 4 : 3;
  const unsigned ddpBytesPerLed = ddpIs16Bit ? ddpChannelsPerLed * 2U : ddpChannelsPerLed;
  const uint32_t frameBytes = strip.getLengthTotal() * ddpBytesPerLed;

  const bool strict = ddpStream.strict(format, sn, frameBytes);
  if (strict && sn == last && e131SkipOutOfSequence) {
    ++ddpDroppedSeq;
    return;
  }
  if (sameSender) ddpRecent.record(ddpNowMs, gapMs);
  if (active && gapMs <= realtimeTimeoutMs && gapMs > ddpMaxGapMs) ddpMaxGapMs = gapMs;
  realtimeIP = sender;
  ddpSender = sender;
  ddpLastRxMs = ddpNowMs;
  ++ddpPacketsRx;
  realtimeLock(realtimeTimeoutMs, REALTIME_MODE_DDP);

  if (realtimeOverride || (dataLen && (!channelOffset || ddpPending.format != format))) ddpPending.discard();
  const bool valid = frameBytes <= 1440 || ddpStream.track(format, sn, channelOffset, dataLen, push, frameBytes);
  if (!push && !realtimeOverride && (ddpStream.seenPush || strict)) {
    if (!valid) ddpPending.failed = true;
    ddpPending.append(channelOffset, data + c, dataLen, format);
    return;
  }
  if (push) {
    ++ddpPushCount;
    ddpLastPushMs = ddpNowMs;
  }
  if (!valid || ddpPending.failed) {
    ddpPending.failed = true;
    ddpPending.discard();
    return;
  }
  auto apply = [&](uint32_t channelOffset, const uint8_t *data, uint16_t dataLen) {
    uint32_t start = channelOffset / ddpBytesPerLed + DMXAddress / ddpChannelsPerLed;
    unsigned c = 0;
    if (ddpIs16Bit) {
      unsigned remaining = dataLen;
      unsigned lead = channelOffset % ddpBytesPerLed;
      if (lead > 0) {
        unsigned skip = std::min(ddpBytesPerLed - lead, remaining);
        c += skip;
        remaining -= skip;
        start++;
      }
      auto toQ8 = [](uint16_t v16) -> uint16_t {
        // Q8.8 = round(v * 256 / 257) = v - floor((v + 128) / 257).
        // For t = 257*q + r here, q <= 255 and 0 <= r <= 256. Subtracting
        // t >> 8 leaves 256*q plus a remainder in [0,255], even at r = 256.
        const uint32_t t = uint32_t(v16) + 128U;
        return uint16_t(v16 - ((t - (t >> 8)) >> 8));
      };
      if (ddpIs16BitRgbw) {
        for (uint32_t i = start; remaining >= 8U; i++, c += 8U, remaining -= 8U) {
          const uint16_t r16 = ((uint16_t)data[c]   << 8) | data[c+1];
          const uint16_t g16 = ((uint16_t)data[c+2] << 8) | data[c+3];
          const uint16_t b16 = ((uint16_t)data[c+4] << 8) | data[c+5];
          const uint16_t w16 = ((uint16_t)data[c+6] << 8) | data[c+7];
          setRealtimePixel16(i, toQ8(r16), toQ8(g16), toQ8(b16), toQ8(w16));
        }
      } else {
        for (uint32_t i = start; remaining >= 6U; i++, c += 6U, remaining -= 6U) {
          const uint16_t r16 = ((uint16_t)data[c]   << 8) | data[c+1];
          const uint16_t g16 = ((uint16_t)data[c+2] << 8) | data[c+3];
          const uint16_t b16 = ((uint16_t)data[c+4] << 8) | data[c+5];
          setRealtimePixel16(i, toQ8(r16), toQ8(g16), toQ8(b16), 0);
        }
      }
    } else {
      strip.clearRealtimeRgb16();
      unsigned channel = channelOffset % ddpChannelsPerLed;
      unsigned remaining = dataLen;
      for (uint32_t i = start; remaining > 0; i++) {
        if (channel == 0 && remaining >= ddpChannelsPerLed) {
          // Preserve the complete-pixel fast path used by normal Ambilight senders.
          setRealtimePixel(i, data[c], data[c+1], data[c+2], ddpChannelsPerLed > 3 ? data[c+3] : 0);
          c += ddpChannelsPerLed;
          remaining -= ddpChannelsPerLed;
        } else {
          uint32_t previous = getRealtimePixel(i);
          uint8_t color[4] = {R(previous), G(previous), B(previous), ddpChannelsPerLed > 3 ? W(previous) : uint8_t(0)};
          unsigned take = std::min(ddpChannelsPerLed - channel, remaining);
          for (unsigned k = 0; k < take; k++) color[channel+k] = data[c++];
          setRealtimePixel(i, color[0], color[1], color[2], color[3]);
          remaining -= take;
          channel = 0;
        }
      }
    }
  };

  const bool updated = !realtimeOverride && (dataLen || ddpPending.used);
  if (!realtimeOverride) {
    if (updated) {
      realtimeHasWhite = ddpChannelsPerLed == 4;
      ddpBits = ddpIs16Bit ? 16 : 8;
      ddpRgbw = realtimeHasWhite;
    }
    for (size_t pos = 0; pos < ddpPending.used;) {
      uint32_t offset;
      uint16_t len;
      memcpy(&offset, ddpPending.bytes + pos, sizeof(offset));
      pos += sizeof(offset);
      memcpy(&len, ddpPending.bytes + pos, sizeof(len));
      pos += sizeof(len);
      apply(offset, ddpPending.bytes + pos, len);
      pos += len;
    }
    ddpPending.discard(true);
    if (dataLen) apply(channelOffset, data + c, dataLen);
  }

  ddpStream.seenPush |= push;
  if (!ddpStream.seenPush || push) { // if we've never seen a push, or this is one, render display
    if (updated) ddpDelivery.queue(arrival);
    e131NewDataPushed = push;
    e131NewData = true;
    e131LastSequenceNumber[0] = sn;
  }
}

//E1.31 and Art-Net protocol support
void handleE131Packet(e131_packet_t* p, IPAddress clientIP, byte protocol, size_t packetLen){

  int uni = 0, dmxChannels = 0;
  uint8_t* e131_data = nullptr;
  int seq = 0, mde = REALTIME_MODE_E131;

  if (protocol == P_ARTNET)
  {
    if (packetLen < 10) return; // need at least art_opcode (offset 8, 2 bytes)
    if (p->art_opcode == ARTNET_OPCODE_OPPOLL) {
      handleArtnetPollReply(clientIP);
      return;
    }
    if (packetLen < 18) return; // need art_length (offset 16, 2 bytes) for DMX data
    uni = p->art_universe;
    dmxChannels = htons(p->art_length);
    const int artNetMaxData = (packetLen >= 18) ? (int)(packetLen - 18) : 0; // art_data at offset 18; clamp so e131_data[dmxChannels] stays in bounds
    if (dmxChannels > artNetMaxData) dmxChannels = artNetMaxData;
    if (dmxChannels > MAX_CHANNELS_PER_UNIVERSE) dmxChannels = MAX_CHANNELS_PER_UNIVERSE;
    e131_data = p->art_data;
    seq = p->art_sequence_number;
    mde = REALTIME_MODE_ARTNET;
  } else if (protocol == P_E131) {
    if (packetLen < 126) return; // need up to property_values[0] (offset 125) and property_value_count (offset 123)
    // Ignore PREVIEW data (E1.31: 6.2.6)
    if ((p->options & 0x80) != 0) return;
    dmxChannels = htons(p->property_value_count) - 1; // on malformed packets, this can become negative, checked below
    // DMX level data is zero start code. Ignore everything else. (E1.11: 8.5)
    if (dmxChannels <= 0 || p->property_values[0] != 0) return;
    uni = htons(p->universe);
    e131_data = p->property_values;
    seq = p->sequence_number;
    const int e131MaxData = (packetLen > 126) ? (int)(packetLen - 126) : 0; // property_values at offset 125; clamp so e131_data[dmxChannels] stays in bounds
    if (dmxChannels > e131MaxData) dmxChannels = e131MaxData;
    if (dmxChannels > MAX_CHANNELS_PER_UNIVERSE) dmxChannels = MAX_CHANNELS_PER_UNIVERSE;
    if (e131Priority != 0) {
      if (p->priority < e131Priority ) return;
      // track highest priority & skip all lower priorities
      if (p->priority >= highPriority.get()) highPriority.set(p->priority);
      if (p->priority < highPriority.get()) return;
    }
  } else { //DDP
    handleDDPPacket(p, packetLen, uint32_t(clientIP));
    return;
  }

  #ifdef WLED_ENABLE_DMX
  // does not act on out-of-order packets yet
  if (e131ProxyUniverse > 0 && uni == e131ProxyUniverse) {
    // Art-Net: art_data is 0-indexed (channel 1 at index 0)
    // E1.31: property_values[0] is start code, (channel 1 at index 1)
    for (uint16_t i = 1; i <= dmxChannels; i++)
      dmx.write(i, mde == REALTIME_MODE_ARTNET ? e131_data[i-1] : e131_data[i]);
    dmx.update();
  }
  #endif

  // only listen for universes we're handling & allocated memory
  if (uni < e131Universe || uni >= (e131Universe + E131_MAX_UNIVERSE_COUNT)) return;

  unsigned previousUniverses = uni - e131Universe;

  if (e131SkipOutOfSequence)
    if (seq < e131LastSequenceNumber[previousUniverses] && seq > 20 && e131LastSequenceNumber[previousUniverses] < 250){  // ToDO: fix the code. Currently we have unsequenced "holes" at both ends
      DEBUG_PRINTF_P("skipping E1.31 frame (last seq=%d, current seq=%d, universe=%d)\n", e131LastSequenceNumber[previousUniverses], seq, uni);
      return;
    }
  e131LastSequenceNumber[previousUniverses] = seq;

  // update status info
  realtimeIP = clientIP;

  handleDMXData(uni, dmxChannels, e131_data, mde, previousUniverses);
}

void handleDMXData(uint16_t uni, uint16_t dmxChannels, uint8_t* e131_data, uint8_t mde, uint8_t previousUniverses) {
  byte wChannel = 0;
  unsigned totalLen = strip.getLengthTotal();
  unsigned availDMXLen = 0;
  unsigned dataOffset = DMXAddress;

  // For legacy DMX start address 0 the available DMX length offset is 0
  const unsigned dmxLenOffset = (DMXAddress == 0) ? 0 : 1;

  // Check if DMX start address fits in available channels
  if (dmxChannels >= DMXAddress) {
    availDMXLen = (dmxChannels - DMXAddress) + dmxLenOffset;
  }

  // DMX data in Art-Net packet starts at index 0, for E1.31 at index 1
  if (mde == REALTIME_MODE_ARTNET && dataOffset > 0) {
    dataOffset--;
  }

  switch (DMXMode) {
    case DMX_MODE_DISABLED:
      return;  // nothing to do
      break;

    case DMX_MODE_SINGLE_RGB:   // 3 channel: [R,G,B]
      if (uni != e131Universe) return;
      if (availDMXLen < 3) return;

      realtimeLock(realtimeTimeoutMs, mde);
      realtimeHasWhite = (availDMXLen > 3);
      strip.clearRealtimeRgb16();

      if (realtimeOverride) return;

      wChannel = (availDMXLen > 3) ? e131_data[dataOffset+3] : 0;
      for (unsigned i = 0; i < totalLen; i++)
        setRealtimePixel(i, e131_data[dataOffset+0], e131_data[dataOffset+1], e131_data[dataOffset+2], wChannel);
      break;

    case DMX_MODE_SINGLE_DRGB:  // 4 channel: [Dimmer,R,G,B]
      if (uni != e131Universe) return;
      if (availDMXLen < 4) return;

      realtimeLock(realtimeTimeoutMs, mde);
      realtimeHasWhite = (availDMXLen > 4);
      strip.clearRealtimeRgb16();
      if (realtimeOverride) return;
      wChannel = (availDMXLen > 4) ? e131_data[dataOffset+4] : 0;

      if (bri != e131_data[dataOffset+0]) {
        bri = e131_data[dataOffset+0];
        strip.setBrightness(bri, true);
      }

      for (unsigned i = 0; i < totalLen; i++)
        setRealtimePixel(i, e131_data[dataOffset+1], e131_data[dataOffset+2], e131_data[dataOffset+3], wChannel);
      break;

    case DMX_MODE_PRESET:       // 2 channel: [Dimmer,Preset]
      {
        if (uni != e131Universe || availDMXLen < 2) return;

        // limit max. selectable preset to 250, even though DMX max. val is 255
        int dmxValPreset = (e131_data[dataOffset+1] > 250 ? 250 : e131_data[dataOffset+1]);
        
        // only apply preset if value changed 
        if (dmxValPreset != 0 && dmxValPreset != currentPreset &&  
            // only apply preset if not in playlist, or playlist changed
            (currentPlaylist < 0 || dmxValPreset != currentPlaylist)) { 
          presetCycCurr = dmxValPreset;
          applyPreset(dmxValPreset, CALL_MODE_NOTIFICATION);
        }

        // only change brightness if value changed
        if (bri != e131_data[dataOffset]) {                                        
          bri = e131_data[dataOffset];
          strip.setBrightness(bri, false);
          stateUpdated(CALL_MODE_WS_SEND);
        }
        return;
        break;
      }

    case DMX_MODE_EFFECT:           // 15 channels [bri,effectCurrent,effectSpeed,effectIntensity,effectPalette,effectOption,R,G,B,R2,G2,B2,R3,G3,B3]
    case DMX_MODE_EFFECT_W:         // 18 channels, same as above but with extra +3 white channels [..,W,W2,W3]
    case DMX_MODE_EFFECT_SEGMENT:   // 15 channels per segment;
    case DMX_MODE_EFFECT_SEGMENT_W: // 18 Channels per segment;
      {
        if (uni != e131Universe) return;
        bool isSegmentMode = DMXMode == DMX_MODE_EFFECT_SEGMENT || DMXMode == DMX_MODE_EFFECT_SEGMENT_W;
        unsigned dmxEffectChannels = (DMXMode == DMX_MODE_EFFECT || DMXMode == DMX_MODE_EFFECT_SEGMENT) ? 15 : 18;
        for (unsigned id = 0; id < strip.getSegmentsNum(); id++) {
          Segment& seg = strip.getSegment(id);
          if (isSegmentMode)
            dataOffset = DMXAddress + id * (dmxEffectChannels + DMXSegmentSpacing);
          else
            dataOffset = DMXAddress;
          // Modify address for Art-Net data
          if (mde == REALTIME_MODE_ARTNET && dataOffset > 0)
            dataOffset--;
          // Skip out of universe addresses
          if (dataOffset > dmxChannels - dmxEffectChannels + 1)
            return;

          if (e131_data[dataOffset+1] < strip.getModeCount())
            if (e131_data[dataOffset+1] != seg.mode)      seg.setMode(   e131_data[dataOffset+1]);
          if (e131_data[dataOffset+2]   != seg.speed)     seg.speed     = e131_data[dataOffset+2];      
          if (e131_data[dataOffset+3]   != seg.intensity) seg.intensity = e131_data[dataOffset+3];
          if (e131_data[dataOffset+4]   != seg.palette)   seg.setPalette(e131_data[dataOffset+4]);

          if (bool(e131_data[dataOffset+5] & 0b00000010) != seg.reverse_y) { seg.reverse_y = bool(e131_data[dataOffset+5] & 0b00000010); }
          if (bool(e131_data[dataOffset+5] & 0b00000100) != seg.mirror_y)  { seg.mirror_y  = bool(e131_data[dataOffset+5] & 0b00000100); }
          if (bool(e131_data[dataOffset+5] & 0b00001000) != seg.transpose) { seg.transpose = bool(e131_data[dataOffset+5] & 0b00001000); }
          if ((e131_data[dataOffset+5] & 0b00110000) >> 4 != seg.map1D2D) {
            seg.map1D2D = (e131_data[dataOffset+5] & 0b00110000) >> 4;
          }
          // To maintain backwards compatibility with prior e1.31 values, reverse is fixed to mask 0x01000000
          if ((e131_data[dataOffset+5] & 0b01000000) != seg.reverse) { seg.reverse = bool(e131_data[dataOffset+5] & 0b01000000); }
          // To maintain backwards compatibility with prior e1.31 values, mirror is fixed to mask 0x10000000
          if ((e131_data[dataOffset+5] & 0b10000000) != seg.mirror) { seg.mirror = bool(e131_data[dataOffset+5] & 0b10000000); }

          uint32_t colors[3];
          byte whites[3] = {0,0,0};
          if (dmxEffectChannels == 18) {
            whites[0] = e131_data[dataOffset+15];
            whites[1] = e131_data[dataOffset+16];
            whites[2] = e131_data[dataOffset+17];
          }
          colors[0] = RGBW32(e131_data[dataOffset+ 6], e131_data[dataOffset+ 7], e131_data[dataOffset+ 8], whites[0]);
          colors[1] = RGBW32(e131_data[dataOffset+ 9], e131_data[dataOffset+10], e131_data[dataOffset+11], whites[1]);
          colors[2] = RGBW32(e131_data[dataOffset+12], e131_data[dataOffset+13], e131_data[dataOffset+14], whites[2]);
          if (colors[0] != seg.colors[0]) seg.setColor(0, colors[0]);
          if (colors[1] != seg.colors[1]) seg.setColor(1, colors[1]);
          if (colors[2] != seg.colors[2]) seg.setColor(2, colors[2]);

          // Set segment opacity or global brightness
          if (isSegmentMode) {
            if (e131_data[dataOffset] != seg.opacity) seg.setOpacity(e131_data[dataOffset]);
          } else if ( id == strip.getSegmentsNum()-1U ) {
            if (bri != e131_data[dataOffset]) {
              bri = e131_data[dataOffset];
              strip.setBrightness(bri, true);
            }
          }
        }
        return;
        break;
      }
      
    case DMX_MODE_MULTIPLE_DRGB:
    case DMX_MODE_MULTIPLE_RGB:
    case DMX_MODE_MULTIPLE_RGBW:
      {
        const bool is4Chan = (DMXMode == DMX_MODE_MULTIPLE_RGBW);
        const unsigned dmxChannelsPerLed = is4Chan ? 4 : 3;
        const unsigned ledsPerUniverse = is4Chan ? MAX_4_CH_LEDS_PER_UNIVERSE : MAX_3_CH_LEDS_PER_UNIVERSE;
        uint8_t stripBrightness = bri;
        unsigned previousLeds, dmxOffset, ledsTotal;

        if (previousUniverses == 0) {
          if (availDMXLen < 1) return;
          dmxOffset = dataOffset;
          previousLeds = 0;
          // First DMX address is dimmer in DMX_MODE_MULTIPLE_DRGB mode.
          if (DMXMode == DMX_MODE_MULTIPLE_DRGB) {
            stripBrightness = e131_data[dmxOffset++];
            ledsTotal = (availDMXLen - 1) / dmxChannelsPerLed;
          } else {
            ledsTotal = availDMXLen / dmxChannelsPerLed;
          }
        } else {
          // All subsequent universes start at the first channel.
          dmxOffset = (mde == REALTIME_MODE_ARTNET) ? 0 : 1;
          const unsigned dimmerOffset = (DMXMode == DMX_MODE_MULTIPLE_DRGB) ? 1 : 0;
          unsigned ledsInFirstUniverse = (((MAX_CHANNELS_PER_UNIVERSE - DMXAddress) + dmxLenOffset) - dimmerOffset) / dmxChannelsPerLed;
          previousLeds = ledsInFirstUniverse + (previousUniverses - 1) * ledsPerUniverse;
          ledsTotal = previousLeds + (dmxChannels / dmxChannelsPerLed);
        }

        // All LEDs already have values
        if (previousLeds >= totalLen) {
          return;
        }

        realtimeLock(realtimeTimeoutMs, mde);
        realtimeHasWhite = is4Chan;
        strip.clearRealtimeRgb16();
        if (realtimeOverride) return;

        if (ledsTotal > totalLen) {
          ledsTotal = totalLen;
        }

        if (DMXMode == DMX_MODE_MULTIPLE_DRGB && previousUniverses == 0) {
          if (bri != stripBrightness) {
            bri = stripBrightness;
            strip.setBrightness(bri, true);
          }
        }

        for (unsigned i = previousLeds; i < ledsTotal; i++) {
          setRealtimePixel(i, e131_data[dmxOffset], e131_data[dmxOffset+1], e131_data[dmxOffset+2], is4Chan ? e131_data[dmxOffset+3] : 0);
          dmxOffset += dmxChannelsPerLed;
        }
        break;
      }
    default:
      DEBUG_PRINTLN("unknown E1.31 DMX mode");
      return;  // nothing to do
      break;
  }

  e131NewDataPushed = false;
  e131NewData = true;
}

static void handleArtnetPollReply(IPAddress ipAddress) {
  ArtPollReply artnetPollReply;
  memset(&artnetPollReply, 0, sizeof(ArtPollReply)); // zero the reply initially so it does not contain trailing junk.
  prepareArtnetPollReply(&artnetPollReply);

  unsigned startUniverse = e131Universe;
  unsigned endUniverse = e131Universe;

  switch (DMXMode) {
    case DMX_MODE_DISABLED:
      break;

    case DMX_MODE_SINGLE_RGB:
    case DMX_MODE_SINGLE_DRGB:
    case DMX_MODE_PRESET:
    case DMX_MODE_EFFECT:
    case DMX_MODE_EFFECT_W:
    case DMX_MODE_EFFECT_SEGMENT:
    case DMX_MODE_EFFECT_SEGMENT_W:
      break;  // 1 universe is enough

    case DMX_MODE_MULTIPLE_DRGB:
    case DMX_MODE_MULTIPLE_RGB:
    case DMX_MODE_MULTIPLE_RGBW:
      {
        bool is4Chan = (DMXMode == DMX_MODE_MULTIPLE_RGBW);
        const unsigned dmxChannelsPerLed = is4Chan ? 4 : 3;
        const unsigned dimmerOffset = (DMXMode == DMX_MODE_MULTIPLE_DRGB) ? 1 : 0;
        const unsigned dmxLenOffset = (DMXAddress == 0) ? 0 : 1; // For legacy DMX start address 0
        const unsigned ledsInFirstUniverse = (((MAX_CHANNELS_PER_UNIVERSE - DMXAddress) + dmxLenOffset) - dimmerOffset) / dmxChannelsPerLed;
        const unsigned totalLen = strip.getLengthTotal();

        if (totalLen > ledsInFirstUniverse) {
          const unsigned ledsPerUniverse = is4Chan ? MAX_4_CH_LEDS_PER_UNIVERSE : MAX_3_CH_LEDS_PER_UNIVERSE;
          const unsigned remainLED = totalLen - ledsInFirstUniverse;

          endUniverse += (remainLED / ledsPerUniverse);

          if ((remainLED % ledsPerUniverse) > 0) {
            endUniverse++;
          }

          if ((endUniverse - startUniverse) > E131_MAX_UNIVERSE_COUNT) {
            endUniverse = startUniverse + E131_MAX_UNIVERSE_COUNT - 1;
          }
        }
        break;
      }
    default:
      DEBUG_PRINTLN("unknown E1.31 DMX mode");
      return;  // nothing to do
      break;
  }

  if (DMXMode != DMX_MODE_DISABLED) {
    for (unsigned i = startUniverse; i <= endUniverse; ++i) {
      sendArtnetPollReply(&artnetPollReply, ipAddress, i);
    }
  }

  #ifdef WLED_ENABLE_DMX
    if (e131ProxyUniverse > 0 && (DMXMode == DMX_MODE_DISABLED || (e131ProxyUniverse < startUniverse || e131ProxyUniverse > endUniverse))) {
      sendArtnetPollReply(&artnetPollReply, ipAddress, e131ProxyUniverse);
    }
  #endif
}

static void prepareArtnetPollReply(ArtPollReply *reply) {
  // Art-Net
  reply->reply_id[0] = 0x41;
  reply->reply_id[1] = 0x72;
  reply->reply_id[2] = 0x74;
  reply->reply_id[3] = 0x2d;
  reply->reply_id[4] = 0x4e;
  reply->reply_id[5] = 0x65;
  reply->reply_id[6] = 0x74;
  reply->reply_id[7] = 0x00;

  reply->reply_opcode = ARTNET_OPCODE_OPPOLLREPLY;

  IPAddress localIP = WLEDNetwork.localIP();
  for (unsigned i = 0; i < 4; i++) {
    reply->reply_ip[i] = localIP[i];
  }

  reply->reply_port = ARTNET_DEFAULT_PORT;

  char * numberEnd = (char*) versionString; // strtol promises not to try to edit this.
  reply->reply_version_h = (uint8_t)strtol(numberEnd, &numberEnd, 10);
  numberEnd++;
  reply->reply_version_l = (uint8_t)strtol(numberEnd, &numberEnd, 10);

  // Switch values depend on universe, set before sending
  reply->reply_net_sw = 0x00;
  reply->reply_sub_sw = 0x00;

  reply->reply_oem_h = 0x00; // TODO add assigned oem code
  reply->reply_oem_l = 0x00;

  reply->reply_ubea_ver = 0x00;

  // Indicators in Normal Mode
  // All or part of Port-Address programmed by network or Web browser
  reply->reply_status_1 = 0xE0;

  reply->reply_esta_man = 0x0000;

  strlcpy((char *)(reply->reply_short_name), serverDescription, 18);
  strlcpy((char *)(reply->reply_long_name), serverDescription, 64);

  reply->reply_node_report[0] = '\0';

  reply->reply_num_ports_h = 0x00;
  reply->reply_num_ports_l = 0x01; // One output port

  reply->reply_port_types[0] = 0x80; // Output DMX data
  reply->reply_port_types[1] = 0x00;
  reply->reply_port_types[2] = 0x00;
  reply->reply_port_types[3] = 0x00;

  // No inputs
  reply->reply_good_input[0] = 0x00;
  reply->reply_good_input[1] = 0x00;
  reply->reply_good_input[2] = 0x00;
  reply->reply_good_input[3] = 0x00;

  // One output
  reply->reply_good_output_a[0] = 0x80; // Data is being transmitted
  reply->reply_good_output_a[1] = 0x00;
  reply->reply_good_output_a[2] = 0x00;
  reply->reply_good_output_a[3] = 0x00;

  // Values depend on universe, set before sending
  reply->reply_sw_in[0] = 0x00;
  reply->reply_sw_in[1] = 0x00;
  reply->reply_sw_in[2] = 0x00;
  reply->reply_sw_in[3] = 0x00;

  // Values depend on universe, set before sending
  reply->reply_sw_out[0] = 0x00;
  reply->reply_sw_out[1] = 0x00;
  reply->reply_sw_out[2] = 0x00;
  reply->reply_sw_out[3] = 0x00;

  reply->reply_sw_video = 0x00;
  reply->reply_sw_macro = 0x00;
  reply->reply_sw_remote = 0x00;

  reply->reply_spare[0] = 0x00;
  reply->reply_spare[1] = 0x00;
  reply->reply_spare[2] = 0x00;

  // A DMX to / from Art-Net device
  reply->reply_style = 0x00;

  WLEDNetwork.localMAC(reply->reply_mac);

  for (unsigned i = 0; i < 4; i++) {
    reply->reply_bind_ip[i] = localIP[i];
  }

  reply->reply_bind_index = 1;

  // Product supports web browser configuration
  // Node’s IP is DHCP or manually configured
  // Node is DHCP capable
  // Node supports 15 bit Port-Address (Art-Net 3 or 4)
  // Node is able to switch between ArtNet and sACN
  reply->reply_status_2 = (multiWiFi[0].staticIP[0] == 0) ? 0x1F : 0x1D;

  // RDM is disabled
  // Output style is continuous
  reply->reply_good_output_b[0] = 0xC0;
  reply->reply_good_output_b[1] = 0xC0;
  reply->reply_good_output_b[2] = 0xC0;
  reply->reply_good_output_b[3] = 0xC0;

  // Fail-over state: Hold last state
  // Node does not support fail-over
  reply->reply_status_3 = 0x00;

  for (unsigned i = 0; i < 21; i++) {
    reply->reply_filler[i] = 0x00;
  }
}

static void sendArtnetPollReply(ArtPollReply *reply, IPAddress ipAddress, uint16_t portAddress) {
  reply->reply_net_sw = (uint8_t)((portAddress >> 8) & 0x007F);
  reply->reply_sub_sw = (uint8_t)((portAddress >> 4) & 0x000F);
  reply->reply_sw_out[0] = (uint8_t)(portAddress & 0x000F);

  snprintf_P((char *)reply->reply_node_report, sizeof(reply->reply_node_report)-1, "#0001 [%04u] OK - WLED v%s", pollReplyCount, versionString);

  if (pollReplyCount < 9999) {
    pollReplyCount++;
  } else {
    pollReplyCount = 0;
  }

  notifierUdp.beginPacket(ipAddress, ARTNET_DEFAULT_PORT);
  notifierUdp.write(reply->raw, sizeof(ArtPollReply));
  notifierUdp.endPacket();

  reply->reply_bind_index++;
}
