#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while(0)
static void reset() {
  clearDdpPending();
  serialFrame.clear();
  failSerialAllocation=false; serialAllocations=0; serialFrees=0; lastSerialAllocationSize=0; errorFlag=0;
  serialCanRX=true; serialCanTX=true; Serial.connected=true;
  Serial.printCalls=0; Serial.printfCalls=0; jsonLockAvailable=true;
  strip.clearRealtimeRgb16();
  strip=Strip{}; Serial.input.clear(); Serial.output.clear(); realtimeRespectLedMaps=true; realtimeHasWhite=false; e131SkipOutOfSequence=true;
  realtimeOverride=0; realtimeMode=0; realtimeTimeout=0;
  realtimeFadeDir=RealtimeFadeDir::None; realtimeFadeStart=0; realtimeFadeDur=0;
  realtimeFadeFromBri16=0; realtimeFadeToBri16=0; realtimeFadeCurrBri16=0;
  lastRealtimePacketShowMs=0;
  ddpDelivery = DdpDelivery{};
  ddpEntry=DdpTiming{}; ddpLocked=DdpTiming{}; ddpPresent=DdpTiming{}; ddpWaitMaxMs=0;
  ddpRecent=DdpGaps{}; ddpDiscards=0; ddpGaps=0; ddpLastGapMs=0; ddpLongestGapMs=0;
  ddpPushCount=0; ddpLastPushMs=0; realtimeTimeoutMs=2500; fakeTime=100;
  ddpPacketsRx=0; ddpDroppedSeq=0; ddpMaxGapMs=0; ddpLastRxMs=0;
  bri=77; briT=77; briLast=77; briT16=77<<8; briOld16=77<<8;
  transitionDelay=0; transitionStartTime=0; transitionActive=false; arlsForceMaxBri=false;
  notificationSentTime=0; receiveGroups=1;
  receiveNotificationBrightness=true; receiveNotificationColor=true; receiveNotificationEffects=true; receiveNotificationPalette=true;
  receiveSegmentOptions=true; receiveSegmentBounds=true;
  jsonTransitionOnce=false; stateChanged=false; nightlightActive=false; nightlightDelayMins=0;
  currentPlaylist=-1; stateUpdatedCalls=0; lastStateUpdatedCallMode=0; toki=Toki{};
  useMainSegmentOnly=false; arlsOffset=0; DMXAddress=1;
  e131NewData=false; e131NewDataPushed=false; BusManager::busesReady=true; BusManager::ditherRefreshNeeded=false; BusManager::lastDitherSubLsb=false; interfaceUpdateCallMode=CALL_MODE_INIT; std::fill(std::begin(e131LastSequenceNumber),std::end(e131LastSequenceNumber),0);
}
static void feed(const std::vector<byte>& bytes) {
  Serial.input.insert(Serial.input.end(),bytes.begin(),bytes.end());
  handleSerial();
}
static e131_packet_t packet(uint32_t offset, bool white, const std::vector<byte>& bytes) {
  e131_packet_t p;
  p.flags|=DDP_FLAGS_PUSH;
  p.channelOffset=htonl(offset); p.dataType=white ? DDP_TYPE_RGBW32 : DDP_TYPE_RGB24;
  p.dataLen=htons(bytes.size()); std::copy(bytes.begin(),bytes.end(),p.data);
  return p;
}
int main() {
  std::cout<<std::unitbuf;
  std::vector<std::pair<std::string,std::function<void()>>> cases;
  cases.push_back({"16-bit DDP leaves the bus free for a late PUSH, then resumes dithering", [] {
    strip.frameTime=2;
    BusManager::ditherRefreshNeeded=true;
    auto p=packet(0,true,{0,0,0,0,0,0,0,0});
    p.dataType=0x1c;
    for (unsigned n=0; n<33; ++n) {
      fakeTime+=8; handleDDPPacket(&p,18); checkRealtimeMaintenance();
    }
    const auto shows=strip.shows;
    CHECK(ddpDelivery.fastStream && ddpBits==16);
    fakeTime+=8; checkRealtimeMaintenance(); checkRealtimeMaintenance();
    CHECK(strip.shows==shows && ddpDelivery.heldRepeats==1);
    fakeTime+=1; handleDDPPacket(&p,18); checkRealtimeMaintenance();
    CHECK(strip.shows==shows+1 && ddpDelivery.pushAfterHold==1 && !ddpDelivery.pending);
    const auto deadline=realtimeTimeout;
    fakeTime+=8; checkRealtimeMaintenance();
    CHECK(strip.shows==shows+1);
    fakeTime+=3; checkRealtimeMaintenance(); CHECK(strip.shows==shows+1);
    fakeTime+=1; checkRealtimeMaintenance();
    CHECK(strip.shows==shows+2 && !ddpDelivery.holding && realtimeTimeout==deadline);
    fakeTime+=8; checkRealtimeMaintenance();
    CHECK(strip.shows==shows+3 && ddpDelivery.heldRepeats==2);
  }});
  cases.push_back({"DDP cadence excludes slow, sparse, idle and partial windows across rollover", [] {
    ddpBits=16;
    uint32_t start=UINT32_MAX-258;
    for (unsigned i=0;i<=32;++i) {
      ddpDelivery.queue(start+8*i);
      ddpDelivery.present(start+8*i);
    }
    CHECK(deferDdpRepeat(start+264) && !deferDdpRepeat(start+268));
    ddpBits=8;
    CHECK(!deferDdpRepeat(start+265));
    ddpBits=16;
    ddpDelivery.queue(300); ddpDelivery.present(300);
    CHECK(!deferDdpRepeat(308));
    for (unsigned i=1;i<=32;++i) {
      ddpDelivery.queue(300+i*16); ddpDelivery.present(300+i*16);
    }
    CHECK(!deferDdpRepeat(820));
    ddpDelivery.clear();
    CHECK(!ddpDelivery.fastStream && !ddpDelivery.intervals);
  }});
  cases.push_back({"rapid replacements count only superseded ready updates within two milliseconds", [] {
    for (uint32_t t : {UINT32_MAX-1, 0U, 3U, 4U}) ddpDelivery.queue(t);
    CHECK(ddpDelivery.coalesced==3 && ddpDelivery.rapidReplacements==2);
    ddpDelivery.present(5);
    ddpDelivery.queue(6);
    CHECK(ddpDelivery.rapidReplacements==2 && ddpDelivery.shown==1);
  }});
  cases.push_back({"DDP steady 125 Hz has independent callback and presentation intervals", [] {
    strip.frameTime=8;
    auto p=packet(0,false,{10,20,30});
    for (unsigned n=0; n<=100; ++n) {
      handleDDPPacket(&p,13); checkRealtimeMaintenance();
      fakeTime+=8;
    }
    CHECK(ddpEntry.count==100 && ddpLocked.count==100 && ddpPresent.count==100);
    CHECK(ddpEntry.percentile(95)==8 && ddpPresent.percentile(99)==8 && ddpPresent.longest==8);
    CHECK(!ddpEntry.bursts && !ddpPresent.over250);
  }});
  cases.push_back({"a burst after a pause shows the latest frame and excludes dither repeats", [] {
    strip.frameTime=8; BusManager::ditherRefreshNeeded=true;
    auto p=packet(0,false,{10,20,30});
    handleDDPPacket(&p,13); checkRealtimeMaintenance();
    fakeTime+=8; checkRealtimeMaintenance();
    CHECK(strip.shows==2 && ddpPresent.count==0);
    fakeTime+=2492;
    for (byte n=1; n<=5; ++n) {
      p.sequenceNum=n; p.data[0]=n;
      handleDDPPacket(&p,13);
    }
    checkRealtimeMaintenance();
    CHECK(R(strip.shown[0])==5 && ddpPresent.count==1 && ddpEntry.bursts==1);
    CHECK(ddpEntry.over250==1 && ddpPresent.over1000==1 && ddpLocked.longest==2500);
    fakeTime+=66; handleDDPPacket(&p,13); checkRealtimeMaintenance();
    CHECK(ddpLastGapMs==66 && ddpEntry.recentPeak(fakeTime).gap==2500);
    CHECK(ddpPresent.recentPeak(fakeTime).at==fakeTime-66 && !ddpPresent.recentPeak(fakeTime+3000).gap);
    auto empty=packet(0,false,{});
    fakeTime+=16; handleDDPPacket(&empty,10); checkRealtimeMaintenance();
    CHECK(ddpPresent.count==2 && ddpEntry.count==7);
  }});
  cases.push_back({"histogram ranks, threshold boundaries and millis wrap", [] {
    DdpTiming timing;
    uint32_t now=UINT32_MAX-100;
    timing.record(now);
    for (unsigned i=0; i<100; ++i) {
      now+=i<95 ? 8 : i<99 ? 250 : 1000;
      timing.record(now);
    }
    CHECK(timing.percentile(95)==8 && timing.percentile(99)==250);
    CHECK(timing.over250==1 && !timing.over1000 && timing.longest==1000);
    timing.record(now+1001);
    CHECK(timing.over1000==1 && timing.over250==2);
    CHECK(timing.recentPeak(now+1001).gap==1001);
    CHECK(timing.percentile(100)==1001);
  }});
  cases.push_back({"truncation is excluded while late packets still reach the guard", [] {
    auto p=packet(0,false,{10,20,30});
    p.sequenceNum=5; handleDDPPacket(&p,13);
    fakeTime+=15; handleDDPPacket(&p,12);
    fakeTime+=35; p.sequenceNum=3; handleDDPPacket(&p,13);
    CHECK(ddpEntry.count==1 && ddpEntry.longest==50 && ddpLocked.count==1);
    CHECK(ddpDroppedSeq==1 && ddpPacketsRx==1);
  }});
  cases.push_back({"a held stream accepts the first frame after a pause and records the whole gap", [] {
    realtimeLock(65000,REALTIME_MODE_GENERIC);
    auto p=packet(0,true,{10,11,12,13});
    p.sequenceNum=6; handleDDPPacket(&p,14,1);
    fakeTime+=2400; p.sequenceNum=3; p.data[0]=60;
    handleDDPPacket(&p,14,1);
    CHECK(ddpDroppedSeq==1 && R(strip.colors[0])==10);
    fakeTime+=2600; handleDDPPacket(&p,14,1);
    CHECK(ddpPacketsRx==2 && R(strip.colors[0])==60 && ddpLastGapMs==5000 && ddpMaxGapMs==0);
    CHECK(ddpRecent.recent(fakeTime).longGap==1);
    exitRealtime(); fakeTime+=6000; p.sequenceNum=1; handleDDPPacket(&p,14,1);
    CHECK(ddpGaps==2 && ddpLongestGapMs==6000 && ddpPacketsRx==3);
    CHECK(!ddpRecent.recent(fakeTime+60000).shortGap);
  }});
  cases.push_back({"DDP wrap, sender changes, sequence zero and malformed packets", [] {
    auto p=packet(0,false,{42,11,12});
    fakeTime=UINT32_MAX-70; p.sequenceNum=15; handleDDPPacket(&p,13,1);
    fakeTime+=80; p.sequenceNum=1; handleDDPPacket(&p,13,1);
    p.sequenceNum=15; handleDDPPacket(&p,12,2); handleDDPPacket(&p,13,1);
    CHECK(ddpDroppedSeq==1 && ddpPacketsRx==2 && ddpLastGapMs==80);
    handleDDPPacket(&p,13,2); CHECK(ddpPacketsRx==3);
    p.sequenceNum=0; handleDDPPacket(&p,13,2);
    p.sequenceNum=14; handleDDPPacket(&p,13,2);
    CHECK(ddpPacketsRx==5);
    fakeTime+=251; handleDDPPacket(&p,13,2);
    auto counts=ddpRecent.recent(fakeTime);
    CHECK(counts.shortGap==2 && counts.mediumGap==1 && !counts.longGap);
  }});
  for (unsigned bytes : {6u,8u}) {
    cases.push_back({bytes==8 ? "RGBW64 frame integrity at 180/181 LEDs" : "RGB48 frame integrity at 240/241 LEDs", [bytes] {
      const unsigned boundary=1440/bytes;
      strip.resizePixels(boundary);
      auto first=packet(0,false,std::vector<byte>(1440,10));
      auto last=packet(1440,false,std::vector<byte>(bytes,11));
      first.dataType=last.dataType=bytes==8 ? 0x1C : 0x0C;
      first.sequenceNum=15; handleDDPPacket(&first,1450);
      CHECK(R(strip.colors[boundary-1])==10 && !ddpPending.used);
      exitRealtime(); strip.resizePixels(boundary+1);
      first.flags&=~DDP_FLAGS_PUSH;
      auto head=[&](byte seq, byte red) {
        first.sequenceNum=seq; first.data[0]=red; handleDDPPacket(&first,1450);
      };
      auto tail=[&](byte seq, byte red) {
        last.sequenceNum=seq; last.data[0]=red; handleDDPPacket(&last,10+bytes);
      };
      head(1,10); tail(1,11); head(2,50); tail(3,91);
      CHECK(R(strip.colors[0])==10 && R(strip.colors[boundary])==11 && ddpDiscards==1);
      head(4,120); tail(4,121); head(4,99); tail(4,99);
      CHECK(R(strip.colors[0])==120 && R(strip.colors[boundary])==121);
      tail(5,70); head(5,71); head(6,80);
      auto end=packet(0,false,{}); end.sequenceNum=6; handleDDPPacket(&end,10);
      CHECK(R(strip.colors[0])==120 && R(strip.colors[boundary])==121);
      head(7,90); last.flags&=~DDP_FLAGS_PUSH; tail(7,91);
      end.sequenceNum=7; handleDDPPacket(&end,10);
      CHECK(R(strip.colors[0])==90 && R(strip.colors[boundary])==91);
      last.flags|=DDP_FLAGS_PUSH;
      fakeTime+=5000; failSerialAllocation=true;
      head(3,10); tail(3,11); CHECK(R(strip.colors[0])==90 && R(strip.colors[boundary])==91);
      failSerialAllocation=false;
      head(4,20); tail(4,21); CHECK(R(strip.colors[0])==20 && R(strip.colors[boundary])==21);
    }});
  }
  cases.push_back({"sequence-per-packet senders retain sparse updates and source changes clear pending bytes", [] {
    strip.resizePixels(181);
    auto first=packet(0,true,std::vector<byte>(1440,10)); first.dataType=0x1C;
    auto last=packet(1440,true,std::vector<byte>(8,11)); last.dataType=0x1C;
    first.flags&=~DDP_FLAGS_PUSH;
    first.sequenceNum=1; last.sequenceNum=2;
    handleDDPPacket(&first,1450,1); handleDDPPacket(&last,18,1);
    last.sequenceNum=3; last.data[0]=19; handleDDPPacket(&last,18,1);
    CHECK(R(strip.colors[180])==19);
    first.sequenceNum=4; first.data[0]=50; handleDDPPacket(&first,1450,1);
    last.sequenceNum=1; last.data[0]=22; handleDDPPacket(&last,18,2);
    CHECK(R(strip.colors[0])==10 && R(strip.colors[180])==22);
  }});
  cases.push_back({"RGBW64 stays complete during dither refresh before PUSH", [] {
    strip.resizePixels(181); fakeTime=100; BusManager::ditherRefreshNeeded=true;
    auto first=packet(0,true,std::vector<byte>(1440,10)); first.dataType=0x1C;
    auto last=packet(1440,true,std::vector<byte>(8,11)); last.dataType=0x1C;
    first.flags &= ~DDP_FLAGS_PUSH;
    handleDDPPacket(&first,1450); handleDDPPacket(&last,18);
    checkRealtimeMaintenance();
    first.data[0]=50; last.data[0]=51; fakeTime=108;
    handleDDPPacket(&first,1450); checkRealtimeMaintenance();
    CHECK(R(strip.shown[0])==10 && R(strip.shown[180])==11);
    handleDDPPacket(&last,18); fakeTime=120; checkRealtimeMaintenance();
    CHECK(R(strip.shown[0])==50 && R(strip.shown[180])==51);
    first.data[0]=80; handleDDPPacket(&first,1450);
    first.data[0]=90; handleDDPPacket(&first,1450);
    auto end=packet(0,false,{}); handleDDPPacket(&end,10);
    CHECK(R(strip.colors[0])==90 && strip.hasRealtimeRgb16());
  }});
  cases.push_back({"failed staging leaves the previous frame intact", [] {
    auto first=packet(0,true,{11,22,33,44}); handleDDPPacket(&first,14);
    failSerialAllocation=true;
    first.flags &= ~DDP_FLAGS_PUSH; first.data[0]=88; handleDDPPacket(&first,14);
    auto last=packet(4,true,{55,66,77,88}); handleDDPPacket(&last,14);
    CHECK(R(strip.colors[0])==11 && !strip.colors[1]);
  }});
  cases.push_back({"low memory retries precision buffer only after stream reset", [] {
    strip.resizePixels(165); failSerialAllocation=true;
    auto p=packet(0,true,std::vector<byte>(1320,123)); p.dataType=0x1C;
    handleDDPPacket(&p,1330); handleDDPPacket(&p,1330);
    CHECK(serialAllocations==1 && !strip.hasRealtimeRgb16() && R(strip.colors[164])==123);
    exitRealtime(); failSerialAllocation=false;
    handleDDPPacket(&p,1330); CHECK(strip.hasRealtimeRgb16());
  }});
  cases.push_back({"one packet wake-in presents the final brightness after a busy bus", [] {
    fakeTime=100; bri=0; briT16=0; briLast=180; transitionDelay=700;
    auto p=packet(0,false,{80,40,20}); handleDDPPacket(&p,13);
    checkRealtimeMaintenance(); CHECK(strip.shows==1);
    auto deadline=realtimeTimeout; BusManager::busesReady=false;
    fakeTime=400; checkRealtimeMaintenance(); BusManager::busesReady=true;
    fakeTime=410; checkRealtimeMaintenance();
    CHECK(strip.shows==2 && strip.lastBri16==(180U<<8) && realtimeTimeout==deadline);
  }});
  cases.push_back({"ordinary DDP RGBW retains all four channels", [] {
    auto p=packet(0,true,{11,22,33,44,55,66,77,88});
    handleDDPPacket(&p,DDP_HEADER_LEN+8);
    CHECK(strip.colors[0]==RGBW32(11,22,33,44) && strip.colors[1]==RGBW32(55,66,77,88));
  }});
  cases.push_back({"DDP RGB clears white from a previous RGBW stream", [] {
    realtimeMode=REALTIME_MODE_DDP; strip.colors[0]=RGBW32(0,0,0,255);
    auto p=packet(0,false,{11,22,33}); handleDDPPacket(&p,DDP_HEADER_LEN+3);
    CHECK(strip.colors[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"DDP offsets beyond 65535 pixels do not wrap into the strip", [] {
    realtimeMode=REALTIME_MODE_DDP;
    auto p=packet(65536u*4,true,{11,22,33,44}); handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(strip.colors[0]==0);
  }});
  cases.push_back({"large realtime indices do not wrap when an offset is added", [] {
    arlsOffset=2; setRealtimePixel(UINT32_MAX-1,11,22,33,44);
    CHECK(strip.colors[0]==0);
  }});
  cases.push_back({"negative realtime offsets clip before the first pixel", [] {
    arlsOffset=-2; setRealtimePixel(1,11,22,33,44); CHECK(strip.colors[0]==0);
    setRealtimePixel(2,11,22,33,44); CHECK(strip.colors[0]==RGBW32(11,22,33,44));
  }});
  cases.push_back({"main-segment realtime offset respects segment length", [] {
    useMainSegmentOnly=true; strip.main.count=3; strip.main.colors.resize(3);
    setRealtimePixel(2,11,22,33,44); setRealtimePixel(3,99,99,99,99);
    CHECK(strip.main.colors[2]==RGBW32(11,22,33,44));
  }});
  cases.push_back({"first Adalight frame survives realtime takeover", [] {
    feed({'A','d','a',0,0,0x55,11,22,33});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"TPM2 byte length carries correctly across the high byte", [] {
    realtimeMode=REALTIME_MODE_ADALIGHT; strip.resizePixels(100);
    std::vector<byte> bytes={0xC9,0xDA,0x01,0x2C};
    for (unsigned i=0;i<100;i++) { bytes.push_back(i+1); bytes.push_back(22); bytes.push_back(33); }
    bytes.push_back(0x36); feed(bytes);
    CHECK(strip.shows==1 && strip.shown[99]==RGBW32(100,22,33,0));
  }});
  cases.push_back({"large realtime index plus positive offset never overflows", [] {
    arlsOffset=2; setRealtimePixel(UINT32_MAX,11,22,33,44);
    CHECK(strip.colors[1]==0);
  }});
  cases.push_back({"DDP RGB high offsets cannot alias an active LED", [] {
    realtimeMode=REALTIME_MODE_DDP;
    auto p=packet(65537u*3,false,{11,22,33}); handleDDPPacket(&p,DDP_HEADER_LEN+3);
    CHECK(strip.colors[1]==0);
  }});
  cases.push_back({"incomplete DDP payload does not acquire realtime mode", [] {
    auto p=packet(0,true,{11,22,33,44}); handleDDPPacket(&p,DDP_HEADER_LEN+3);
    CHECK(realtimeMode==0 && !e131NewData && strip.colors[0]==0);
  }});
  cases.push_back({"DDP timestamp bytes are skipped before RGBW payload", [] {
    auto p=packet(0,true,{11,22,33,44}); p.flags|=DDP_FLAGS_TIME;
    std::copy_backward(p.data,p.data+4,p.data+8);
    std::fill(p.data,p.data+4,255); handleDDPPacket(&p,DDP_HEADER_LEN+8);
    CHECK(strip.colors[0]==RGBW32(11,22,33,44));
  }});
  cases.push_back({"empty DDP push updates frame readiness without changing channels", [] {
    realtimeMode=REALTIME_MODE_DDP; strip.colors[0]=RGBW32(11,22,33,44);
    auto p=packet(0,true,{}); handleDDPPacket(&p,DDP_HEADER_LEN);
    CHECK(e131NewData && strip.colors[0]==RGBW32(11,22,33,44));
  }});
  cases.push_back({"fragmented Adalight input completes the original frame", [] {
    feed({'A','d'}); CHECK(strip.shows==0);
    feed({'a',0,1,0x54,11,22}); CHECK(strip.shows==0);
    feed({33,44,55,66});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0) && strip.shown[1]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"bad Adalight checksum cannot clear the current frame", [] {
    strip.colors[0]=RGBW32(11,22,33,44);
    feed({'A','d','a',0,0,0x00});
    CHECK(realtimeMode==0 && strip.colors[0]==RGBW32(11,22,33,44) && strip.shows==0);
  }});
  cases.push_back({"TPM2 empty or non-RGB lengths recover at the next header", [] {
    feed({0xC9,0xDA,0,0,0x36}); CHECK(strip.shows==0);
    feed({0xC9,0xDA,0,1,0x36}); CHECK(strip.shows==0);
    feed({'A','d','a',0,0,0x55,11,22,33});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"temporarily overridden serial pixels still consume their positions", [] {
    realtimeOverride=REALTIME_OVERRIDE_ALWAYS;
    feed({'A','d','a',0,1,0x54,11,22,33});
    realtimeOverride=REALTIME_OVERRIDE_NONE; feed({44,55,66});
    CHECK(strip.shown[0]==0 && strip.shown[1]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"Adalight maximum encoded count does not wrap to zero", [] {
    std::vector<byte> bytes={'A','d','a',255,255,0x55};
    for (unsigned i=0;i<65536;i++) { bytes.push_back(11); bytes.push_back(22); bytes.push_back(33); }
    feed(bytes); CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"DDP single white-byte update preserves existing RGB", [] {
    realtimeMode=REALTIME_MODE_DDP; strip.colors[0]=RGBW32(11,22,33,44);
    auto p=packet(3,true,{99}); handleDDPPacket(&p,DDP_HEADER_LEN+1);
    CHECK(strip.colors[0]==RGBW32(11,22,33,99));
  }});
  cases.push_back({"DDP split RGBW pixels reconstruct across datagrams", [] {
    auto first=packet(0,true,{11,22}); first.flags&=~DDP_FLAGS_PUSH;
    handleDDPPacket(&first,DDP_HEADER_LEN+2);
    auto second=packet(2,true,{33,44,55,66,77,88}); handleDDPPacket(&second,DDP_HEADER_LEN+6);
    CHECK(strip.colors[0]==RGBW32(11,22,33,44) && strip.colors[1]==RGBW32(55,66,77,88));
  }});
  cases.push_back({"DDP partial RGB update preserves other RGB channels and clears white", [] {
    realtimeMode=REALTIME_MODE_DDP; strip.colors[0]=RGBW32(11,22,33,44);
    auto p=packet(1,false,{99}); handleDDPPacket(&p,DDP_HEADER_LEN+1);
    CHECK(strip.colors[0]==RGBW32(11,99,33,0));
  }});
  cases.push_back({"serial partial header recovers after inactivity", [] {
    feed({'A','d'}); fakeTime+=1001;
    feed({'A','d','a',0,0,0x55,11,22,33});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"truncated serial frame recovers after inactivity", [] {
    feed({'A','d','a',0,1,0x54,11,22}); fakeTime+=1001;
    feed({'A','d','a',0,0,0x55,44,55,66});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"DDP reconstructs RGB and RGBW at every byte split boundary", [] {
    for (bool white : {false,true}) {
      unsigned channels=white ? 4 : 3;
      std::vector<byte> frame;
      for (unsigned i=0;i<8*channels;i++) frame.push_back(i+1);
      for (unsigned split=1;split<frame.size();split++) {
        strip=Strip{}; realtimeMode=0; e131LastSequenceNumber[0]=0;
        auto a=packet(0,white,std::vector<byte>(frame.begin(),frame.begin()+split)); a.flags&=~DDP_FLAGS_PUSH;
        auto b=packet(split,white,std::vector<byte>(frame.begin()+split,frame.end()));
        handleDDPPacket(&a,DDP_HEADER_LEN+split);
        handleDDPPacket(&b,DDP_HEADER_LEN+frame.size()-split);
        for (unsigned i=0;i<8;i++) CHECK(strip.colors[i]==RGBW32(frame[i*channels],frame[i*channels+1],frame[i*channels+2],white ? frame[i*channels+3] : 0));
      }
    }
  }});
  cases.push_back({"partial DDP update uses main-segment and negative-offset coordinates", [] {
    useMainSegmentOnly=true; arlsOffset=-1; realtimeMode=REALTIME_MODE_DDP;
    strip.main.colors[0]=RGBW32(11,22,33,44);
    auto p=packet(7,true,{99}); handleDDPPacket(&p,DDP_HEADER_LEN+1);
    CHECK(strip.main.colors[0]==RGBW32(11,22,33,99) && strip.colors[0]==0);
  }});
  cases.push_back({"DDP partial update at the final LED clips the following pixel", [] {
    realtimeMode=REALTIME_MODE_DDP; strip.colors[7]=RGBW32(11,22,33,44);
    auto p=packet(31,true,{99,1,2,3,4}); handleDDPPacket(&p,DDP_HEADER_LEN+5);
    CHECK(strip.colors[7]==RGBW32(11,22,33,99) && strip.colors[0]==0);
  }});
  cases.push_back({"serial frame duration may exceed the inactivity timeout", [] {
    feed({'A','d','a',0,1,0x54,11,22});
    fakeTime+=700; feed({33,44}); CHECK(strip.shows==0);
    fakeTime+=700; feed({55,66});
    CHECK(strip.shows==1 && strip.shown[1]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"serial inactivity recovery survives millis wrap", [] {
    fakeTime=UINT32_MAX-500; feed({'A','d'});
    fakeTime+=1001; feed({'A','d','a',0,0,0x55,44,55,66});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"raw realtime read handles absent storage and inactive main segment", [] {
    strip._pixels=nullptr; CHECK(getRealtimePixel(0)==0);
    useMainSegmentOnly=true; strip.main.count=0;
    CHECK(getRealtimePixel(0)==0 && strip.getRealtimePixelColor(0)==0);
  }});
  cases.push_back({"finite realtime timeout expires after its ordinary deadline", [] {
    fakeTime=100; realtimeLock(2500,REALTIME_MODE_DDP);
    fakeTime=2600; checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_DDP);
    fakeTime=2601; checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_INACTIVE);
  }});
  cases.push_back({"finite realtime deadline survives millis rollover", [] {
    fakeTime=UINT32_MAX-9; realtimeLock(25,REALTIME_MODE_DDP);
    checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_DDP);
    fakeTime=8; checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_DDP);
    fakeTime=16; checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_INACTIVE);
  }});
  cases.push_back({"finite timeout cannot collide with the forever sentinel", [] {
    fakeTime=UINT32_MAX-25; realtimeLock(25,REALTIME_MODE_DDP);
    CHECK(realtimeTimeout!=UINT32_MAX);
    checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_DDP);
    fakeTime=100; checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_INACTIVE);
  }});
  cases.push_back({"finite timeout cannot collide with the cancellation sentinel", [] {
    fakeTime=UINT32_MAX-24; realtimeLock(25,REALTIME_MODE_DDP);
    CHECK(realtimeTimeout!=0);
    checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_DDP);
    fakeTime=100; checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_INACTIVE);
  }});
  cases.push_back({"indefinite realtime holds remain indefinite across rollover", [] {
    for (uint32_t hold : {65000u,255001u}) {
      realtimeTimeout=0; fakeTime=UINT32_MAX-10; realtimeLock(hold,REALTIME_MODE_DDP);
      CHECK(realtimeTimeout==UINT32_MAX);
      checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_DDP);
      fakeTime=100; checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_DDP);
      realtimeLock(2500,REALTIME_MODE_DDP); CHECK(realtimeTimeout==UINT32_MAX);
    }
  }});
  cases.push_back({"explicit realtime cancellation works immediately around rollover", [] {
    for (uint32_t now : {UINT32_MAX-10,0u,100u}) {
      realtimeMode=REALTIME_MODE_DDP; realtimeTimeout=0; fakeTime=now;
      checkRealtimeMaintenance(); CHECK(realtimeMode==REALTIME_MODE_INACTIVE);
    }
  }});
  cases.push_back({"mapped pixel readback preserves logical coordinates and masking", [] {
    strip.colors[0]=RGBW32(11,22,33,44); strip.colors[1]=RGBW32(55,66,77,88);
    uint16_t mapping[]={7,UINT16_MAX};
    strip.customMappingSize=2; strip.customMappingTable=mapping;
    CHECK(strip.getPixelColor(0)==strip.colors[0] && strip.getPixelColor(1)==0);
    CHECK(strip.getPixelColorNoMap(1)==strip.colors[1]);
    realtimeMode=REALTIME_MODE_DDP; realtimeRespectLedMaps=false;
    CHECK(strip.getPixelColor(1)==strip.colors[1]);
  }});
  cases.push_back({"pixel readback clips before narrowing mapped indices", [] {
    CHECK(strip.getPixelColor(65536)==0 && strip.getPixelColor(UINT32_MAX)==0);
    CHECK(strip.getPixelColorNoMap(65536)==0);
  }});
  cases.push_back({"missing canvas storage cannot crash realtime takeover and writes", [] {
    std::cout<<"CHECK missing canvas storage\n";
    strip._pixels=nullptr;
    CHECK(strip.getPixelColor(0)==0 && strip.getPixelColorNoMap(0)==0);
    strip.fill(BLACK); setRealtimePixel(0,11,22,33,44);
    auto p=packet(0,true,{11,22,33,44}); handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(realtimeMode==REALTIME_MODE_DDP);
    p=packet(3,true,{99}); handleDDPPacket(&p,DDP_HEADER_LEN+1);
    CHECK(strip.colors[0]==0);
  }});
  cases.push_back({"DDP sequence numbers restart after leaving realtime mode", [] {
    auto p=packet(0,true,{11,22,33,44}); p.sequenceNum=4;
    handleDDPPacket(&p,DDP_HEADER_LEN+4); exitRealtime();
    p=packet(0,true,{55,66,77,88}); p.sequenceNum=1;
    handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(realtimeMode==REALTIME_MODE_DDP && strip.colors[0]==RGBW32(55,66,77,88));
    CHECK(e131LastSequenceNumber[0]==1);
  }});
  cases.push_back({"DDP does not inherit sequence numbers from another realtime protocol", [] {
    auto p=packet(0,true,{11,22,33,44}); p.sequenceNum=4;
    handleDDPPacket(&p,DDP_HEADER_LEN+4);
    realtimeLock(2500,REALTIME_MODE_ADALIGHT);
    p=packet(0,true,{55,66,77,88}); p.sequenceNum=1;
    handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(realtimeMode==REALTIME_MODE_DDP && strip.colors[0]==RGBW32(55,66,77,88));
  }});
  cases.push_back({"unsequenced first DDP packet clears the old stream's sequence", [] {
    auto p=packet(0,true,{11,22,33,44}); p.sequenceNum=4;
    handleDDPPacket(&p,DDP_HEADER_LEN+4); exitRealtime();
    p=packet(0,true,{55,66,77,88}); p.sequenceNum=0;
    handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(e131LastSequenceNumber[0]==0);
    p.sequenceNum=1; p.data[0]=99;
    handleDDPPacket(&p,DDP_HEADER_LEN+4); CHECK(R(strip.colors[0])==99);
  }});
  cases.push_back({"late DDP packets remain rejected within the same stream", [] {
    auto p=packet(0,true,{11,22,33,44}); p.sequenceNum=4;
    handleDDPPacket(&p,DDP_HEADER_LEN+4);
    p.sequenceNum=3; p.data[0]=99; e131NewData=false;
    handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(!e131NewData && R(strip.colors[0])==11 && e131LastSequenceNumber[0]==4);
  }});
  cases.push_back({"DDP sequence wrap accepts the new frame and rejects an old one", [] {
    auto p=packet(0,true,{11,22,33,44}); p.sequenceNum=15;
    handleDDPPacket(&p,DDP_HEADER_LEN+4);
    p.sequenceNum=1; p.data[0]=55; handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(R(strip.colors[0])==55 && e131LastSequenceNumber[0]==1);
    p.sequenceNum=15; p.data[0]=99; handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(R(strip.colors[0])==55 && e131LastSequenceNumber[0]==1);
  }});
  cases.push_back({"truncated DDP cannot reset sequence state before validation", [] {
    auto p=packet(0,true,{11,22,33,44}); p.sequenceNum=4;
    handleDDPPacket(&p,DDP_HEADER_LEN+4); exitRealtime(); e131NewData=false;
    p.sequenceNum=1; handleDDPPacket(&p,DDP_HEADER_LEN+3);
    CHECK(realtimeMode==REALTIME_MODE_INACTIVE && !e131NewData && e131LastSequenceNumber[0]==4);
  }});
  cases.push_back({"DDP late-packet skipping can still be explicitly disabled", [] {
    auto p=packet(0,true,{11,22,33,44}); p.sequenceNum=4;
    handleDDPPacket(&p,DDP_HEADER_LEN+4); e131SkipOutOfSequence=false;
    p.sequenceNum=3; p.data[0]=99; handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(R(strip.colors[0])==99 && e131LastSequenceNumber[0]==3);
  }});
  cases.push_back({"restarted legacy DDP streams do not inherit push gating", [] {
    auto p=packet(0,true,{11,22,33,44}); p.sequenceNum=4;
    handleDDPPacket(&p,DDP_HEADER_LEN+4); exitRealtime(); e131NewData=false;
    p.sequenceNum=1; p.flags&=~DDP_FLAGS_PUSH; p.data[0]=99;
    handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(e131NewData && R(strip.colors[0])==99);
  }});
  cases.push_back({"repeated Adalight first header byte recovers the overlapping prefix", [] {
    feed({'A','A','d','a',0,0,0x55,11,22,33});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"partial Adalight prefix can restart at its next first byte", [] {
    feed({'A','d','A','d','a',0,0,0x55,11,22,33});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"TPM2 can follow an interrupted Adalight prefix", [] {
    feed({'A',0xC9,0xDA,0,3,11,22,33,0x36});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"repeated TPM2 start bytes recover the overlapping prefix", [] {
    feed({0xC9,0xC9,0xDA,0,3,11,22,33,0x36});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"Adalight can follow an interrupted TPM2 prefix", [] {
    feed({0xC9,'A','d','a',0,0,0x55,11,22,33});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"failed Adalight checksum can contain the next valid frame prefix", [] {
    feed({'A','d','a',0,0,'A','d','a',0,0,0x55,11,22,33});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"valid Adalight checksum equal to A is still treated as a checksum", [] {
    std::vector<byte> bytes={'A','d','a',0,20,0x41};
    for (unsigned i=0;i<21;i++) bytes.insert(bytes.end(),{11,22,33});
    feed(bytes); CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"TPM2 ping acknowledgement remains intact during header recovery", [] {
    feed({0xC9,0xAA,0xC9,0xDA,0,3,11,22,33,0x36});
    CHECK(Serial.output==std::vector<byte>{0xAC});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"first main-segment serial frame preserves the previous scene until complete", [] {
    useMainSegmentOnly=true; std::fill(strip.main.colors.begin(),strip.main.colors.end(),RGBW32(100,100,0,0));
    auto before=strip.main.colors;
    feed({'A','d','a',0,1,0x54}); strip.show(); auto during=strip.shown;
    feed({11,22,33,44,55,66});
    CHECK(during==before);
    CHECK(strip.shown[0]==RGBW32(11,22,33,0) && strip.shown[1]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"ongoing main-segment serial frame cannot expose a partial update", [] {
    useMainSegmentOnly=true; realtimeMode=REALTIME_MODE_ADALIGHT; strip.main.freeze=true;
    std::fill(strip.main.colors.begin(),strip.main.colors.end(),RGBW32(100,100,0,0));
    auto before=strip.main.colors;
    feed({'A','d','a',0,1,0x54,11,22,33}); strip.show(); auto during=strip.shown;
    feed({44,55,66});
    CHECK(during==before);
    CHECK(strip.shown[0]==RGBW32(11,22,33,0) && strip.shown[1]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"long serial frames remain intact while realtime maintenance runs", [] {
    fakeTime=100; feed({'A','d','a',0,2,0x57,11});
    for (byte b : {22,33,44,55,66,77,88,99}) {
      fakeTime+=700; feed({b}); checkRealtimeMaintenance();
    }
    CHECK(strip.shown[0]==RGBW32(11,22,33,0) && strip.shown[2]==RGBW32(77,88,99,0));
  }});
  cases.push_back({"invalid TPM2 footer cannot publish its candidate RGB data", [] {
    realtimeMode=REALTIME_MODE_ADALIGHT; strip.colors[0]=RGBW32(100,100,0,0);
    feed({0xC9,0xDA,0,3,11,22,33,0x00});
    CHECK(strip.shows==0 && strip.colors[0]==RGBW32(100,100,0,0));
  }});
  cases.push_back({"serial candidate storage is bounded and reused across frames", [] {
    for (unsigned frame=0;frame<100;frame++) feed({'A','d','a',0,0,0x55,11,22,33});
    CHECK(serialAllocations==1 && serialFrees==0 && lastSerialAllocationSize==4);
    CHECK(strip.shows==100);
  }});
  cases.push_back({"maximum Adalight count allocates only the visible canvas", [] {
    std::vector<byte> bytes={'A','d','a',255,255,0x55};
    for (unsigned i=0;i<65536;i++) bytes.insert(bytes.end(),{11,22,33});
    feed(bytes); CHECK(lastSerialAllocationSize==8*sizeof(uint32_t) && serialAllocations==1);
    CHECK(strip.shows==1 && strip.shown[7]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"positive serial offset stages only its clipped visible span", [] {
    arlsOffset=7; feed({'A','d','a',0,1,0x54,11,22,33,44,55,66});
    CHECK(lastSerialAllocationSize==4 && strip.shown[7]==RGBW32(11,22,33,0));
    CHECK(strip.shown[0]==0);
  }});
  cases.push_back({"negative serial offset drops leading pixels before staging", [] {
    arlsOffset=-1; feed({'A','d','a',0,1,0x54,11,22,33,44,55,66});
    CHECK(lastSerialAllocationSize==4 && strip.shown[0]==RGBW32(44,55,66,0));
    CHECK(strip.shown[1]==0);
  }});
  cases.push_back({"fully clipped serial frames need no candidate allocation", [] {
    arlsOffset=-10; feed({'A','d','a',0,0,0x55,11,22,33});
    CHECK(serialAllocations==0 && strip.shows==1 && strip.shown[0]==0);
  }});
  cases.push_back({"serial allocation failure preserves the scene and recovers", [] {
    strip.colors[0]=RGBW32(100,100,0,0); failSerialAllocation=true;
    feed({'A','d','a',0,0,0x55,11,22,33});
    CHECK(errorFlag==ERR_NORAM_PX && strip.shows==0 && realtimeMode==REALTIME_MODE_INACTIVE);
    CHECK(strip.colors[0]==RGBW32(100,100,0,0));
    failSerialAllocation=false; feed({'A','d','a',0,0,0x55,44,55,66});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"idle serial input releases candidate storage without repainting", [] {
    feed({'A','d','a',0,0,0x55,11,22,33}); auto before=strip.shown;
    fakeTime+=1001; handleSerial();
    CHECK(serialFrees==1 && strip.shows==1 && strip.shown==before);
    feed({'A','d','a',0,0,0x55,44,55,66});
    CHECK(serialAllocations==2 && strip.shows==2);
  }});
  cases.push_back({"interrupted serial candidates abort without changing live pixels", [] {
    useMainSegmentOnly=true; realtimeMode=REALTIME_MODE_ADALIGHT; strip.main.colors[0]=RGBW32(100,100,0,0);
    feed({'A','d','a',0,1,0x54,11,22,33}); fakeTime+=1001; handleSerial();
    CHECK(serialFrees==1 && strip.main.colors[0]==RGBW32(100,100,0,0));
    feed({'A','d','a',0,0,0x55,44,55,66});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"USB serial disconnection aborts and frees a partial candidate", [] {
    strip.colors[0]=RGBW32(100,100,0,0); feed({'A','d','a',0,1,0x54,11,22,33});
    Serial.connected=false; handleSerial();
    CHECK(serialFrees==1 && strip.colors[0]==RGBW32(100,100,0,0));
    Serial.connected=true; feed({'A','d','a',0,0,0x55,44,55,66});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"serial disabled during a frame releases candidate storage", [] {
    feed({'A','d','a',0,1,0x54,11,22,33}); serialCanRX=false; handleSerial();
    CHECK(serialFrees==1 && strip.shows==0);
    serialCanRX=true; feed({'A','d','a',0,0,0x55,44,55,66});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"signed offset changes reject an in-progress serial candidate", [] {
    feed({'A','d','a',0,1,0x54,11,22,33}); arlsOffset=1; feed({44,55,66});
    CHECK(strip.shows==0 && realtimeMode==REALTIME_MODE_INACTIVE && strip.colors[1]==0);
    feed({'A','d','a',0,0,0x55,44,55,66}); CHECK(strip.shown[1]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"canvas changes reject an in-progress serial candidate", [] {
    feed({'A','d','a',0,1,0x54,11,22,33}); strip.resizePixels(4); feed({44,55,66});
    CHECK(strip.shows==0 && realtimeMode==REALTIME_MODE_INACTIVE);
    feed({'A','d','a',0,0,0x55,44,55,66}); CHECK(strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"changing the realtime target rejects an in-progress serial candidate", [] {
    feed({'A','d','a',0,1,0x54,11,22,33}); useMainSegmentOnly=true; feed({44,55,66});
    CHECK(strip.shows==0 && strip.main.colors[0]==0);
  }});
  cases.push_back({"changing the main segment rejects an in-progress serial candidate", [] {
    useMainSegmentOnly=true; feed({'A','d','a',0,1,0x54,11,22,33});
    strip.mainSegmentId=1; strip.segmentCount=2; feed({44,55,66});
    CHECK(strip.shows==0 && strip.main.colors[0]==0);
  }});
  cases.push_back({"an absent main segment cannot crash serial candidate setup", [] {
    useMainSegmentOnly=true; strip.segmentCount=0;
    feed({'A','d','a',0,0,0x55,11,22,33});
    CHECK(errorFlag==ERR_NORAM_PX && serialAllocations==0 && strip.shows==0);
  }});
  cases.push_back({"overridden pixels preserve full RGBW values across initial takeover", [] {
    strip.colors[0]=RGBW32(0,0,0,128); realtimeOverride=REALTIME_OVERRIDE_ALWAYS;
    feed({'A','d','a',0,1,0x54,11,22,33});
    realtimeOverride=REALTIME_OVERRIDE_NONE; feed({44,55,66});
    CHECK(strip.shown[0]==RGBW32(0,0,0,128) && strip.shown[1]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"override enabled before commit preserves the displayed scene", [] {
    strip.colors[0]=RGBW32(100,100,0,0); feed({'A','d','a',0,1,0x54,11,22,33});
    realtimeOverride=REALTIME_OVERRIDE_ALWAYS; feed({44,55,66});
    CHECK(strip.shows==0 && strip.colors[0]==RGBW32(100,100,0,0));
  }});
  cases.push_back({"TPM2 candidate waits for a separately received valid footer", [] {
    strip.colors[0]=RGBW32(100,100,0,0); feed({0xC9,0xDA,0,3,11,22,33});
    CHECK(strip.shows==0 && strip.colors[0]==RGBW32(100,100,0,0));
    feed({0x36}); CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0));
  }});
  cases.push_back({"TPM2 bad footer can be the next valid Adalight prefix", [] {
    feed({0xC9,0xDA,0,3,11,22,33,'A','d','a',0,0,0x55,44,55,66});
    CHECK(strip.shows==1 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"an existing serial stream remains active across a long candidate", [] {
    feed({'A','d','a',0,0,0x55,1,2,3});
    feed({'A','d','a',0,2,0x57,11});
    for (byte b : {22,33,44,55,66,77,88,99}) {
      fakeTime+=700; feed({b}); checkRealtimeMaintenance();
      CHECK(realtimeMode==REALTIME_MODE_ADALIGHT);
    }
    CHECK(strip.shown[0]==RGBW32(11,22,33,0) && strip.shown[2]==RGBW32(77,88,99,0));
  }});
  cases.push_back({"serial staging rejects unavailable main-segment pixel storage", [] {
    useMainSegmentOnly=true; strip.main.storageAvailable=false;
    feed({'A','d','a',0,0,0x55,11,22,33});
    CHECK(serialAllocations==0 && strip.shows==0 && realtimeMode==REALTIME_MODE_INACTIVE);
  }});
  cases.push_back({"main-segment storage loss cannot publish an in-progress candidate", [] {
    useMainSegmentOnly=true; feed({'A','d','a',0,1,0x54,11,22,33});
    strip.main.storageAvailable=false; feed({44,55,66});
    CHECK(strip.shows==0 && realtimeMode==REALTIME_MODE_INACTIVE && strip.main.colors[0]==0);
  }});
  cases.push_back({"serial staging grows when needed and reuses the larger allocation", [] {
    feed({'A','d','a',0,0,0x55,11,22,33});
    feed({'A','d','a',0,2,0x57,11,22,33,44,55,66,77,88,99});
    CHECK(serialAllocations==2 && serialFrees==1 && lastSerialAllocationSize==12);
    feed({'A','d','a',0,0,0x55,44,55,66});
    CHECK(serialAllocations==2 && serialFrees==1 && strip.shows==3);
  }});
  cases.push_back({"failed serial staging growth preserves a previously displayed frame", [] {
    feed({'A','d','a',0,0,0x55,11,22,33}); auto before=strip.shown;
    failSerialAllocation=true;
    feed({'A','d','a',0,2,0x57,44,55,66,77,88,99,100,110,120});
    CHECK(errorFlag==ERR_NORAM_PX && strip.shows==1 && strip.shown==before && strip.colors==before);
    failSerialAllocation=false; feed({'A','d','a',0,0,0x55,44,55,66});
    CHECK(strip.shows==2 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"serial frames remain atomic at every byte split boundary", [] {
    for (bool mainOnly : {false,true}) {
      for (const auto& frame : {std::vector<byte>{'A','d','a',0,1,0x54,11,22,33,44,55,66},
                              std::vector<byte>{0xC9,0xDA,0,6,11,22,33,44,55,66,0x36}}) {
        for (unsigned split=1;split<frame.size();split++) {
          reset(); useMainSegmentOnly=mainOnly;
          auto& target=mainOnly ? strip.main.colors : strip.colors;
          std::fill(target.begin(),target.end(),RGBW32(100,100,0,0)); auto before=target;
          feed(std::vector<byte>(frame.begin(),frame.begin()+split));
          CHECK(strip.shows==0 && target==before);
          feed(std::vector<byte>(frame.begin()+split,frame.end()));
          CHECK(strip.shows==1 && strip.shown[0]==RGBW32(11,22,33,0) && strip.shown[1]==RGBW32(44,55,66,0));
        }
      }
    }
  }});
  cases.push_back({"TPM2 output encodes its actual RGB payload and white addition", [] {
    strip.colors[0]=RGBW32(11,22,33,44); sendBytes();
    CHECK(Serial.output.size()==4+8*3+2);
    CHECK(Serial.output[0]==0xC9 && Serial.output[1]==0xDA && Serial.output[2]==0 && Serial.output[3]==24);
    CHECK(Serial.output[4]==55 && Serial.output[5]==66 && Serial.output[6]==77);
    CHECK(Serial.output[28]==0x36 && Serial.output[29]=='\n');
  }});
  cases.push_back({"TPM2 output at its maximum RGB length remains well framed", [] {
    strip.resizePixels(UINT16_MAX/3); sendBytes();
    unsigned payload=(unsigned(Serial.output[2])<<8)|Serial.output[3];
    CHECK(payload==UINT16_MAX && Serial.output.size()==payload+6);
    CHECK(Serial.output[4+payload]==0x36);
  }});
  cases.push_back({"TPM2 output beyond its 16-bit limit never advertises a shorter body", [] {
    strip.resizePixels(50000); sendBytes();
    unsigned payload=(unsigned(Serial.output[2])<<8)|Serial.output[3];
    CHECK(Serial.output.size()==payload+6 && payload%3==0);
    CHECK(Serial.output[4+payload]==0x36);
  }});
  cases.push_back({"TPM2 ping stays silent when the TX pin is unavailable", [] {
    serialCanTX=false; feed({0xC9,0xAA});
    CHECK(Serial.output.empty()); serialCanTX=true;
  }});
  cases.push_back({"version query stays silent when the TX pin is unavailable", [] {
    serialCanTX=false; feed({'v'});
    CHECK(Serial.output.empty() && Serial.printCalls==0); serialCanTX=true;
  }});
  cases.push_back({"serial JSON allocation errors stay silent without the TX pin", [] {
    serialCanTX=false; jsonLockAvailable=false; feed({'{'});
    CHECK(Serial.output.empty() && Serial.printfCalls==0);
  }});
  cases.push_back({"serial version and JSON error replies remain enabled with TX", [] {
    feed({'v'}); CHECK(Serial.printCalls==2 && Serial.output==std::vector<byte>{' '});
    jsonLockAvailable=false; feed({'{'}); CHECK(Serial.printfCalls==1);
  }});
  cases.push_back({"TPM2 output stays silent without the TX pin", [] {
    serialCanTX=false; sendBytes(); CHECK(Serial.output.empty());
  }});
  cases.push_back({"TPM2 readback saturates white addition instead of wrapping RGB", [] {
    strip.colors[0]=RGBW32(240,100,0,128); sendBytes();
    CHECK(Serial.output[4]==255 && Serial.output[5]==228 && Serial.output[6]==128);
  }});
  cases.push_back({"DDP PUSH frames follow target refresh rate below 16 ms", [] {
    strip.frameTime=11; fakeTime=100;
    auto p=packet(0,false,{11,22,33}); handleDDPPacket(&p,DDP_HEADER_LEN+3);
    checkRealtimeMaintenance(); CHECK(strip.shows==1 && strip.lastShow==100);
    auto p2=packet(0,false,{44,55,66}); handleDDPPacket(&p2,DDP_HEADER_LEN+3);
    fakeTime=110; checkRealtimeMaintenance(); CHECK(strip.shows==1);
    fakeTime=111; checkRealtimeMaintenance(); CHECK(strip.shows==2 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"non-PUSH DDP frames keep the 16 ms show cap", [] {
    strip.frameTime=5; fakeTime=100;
    auto p=packet(0,false,{11,22,33}); p.flags&=~DDP_FLAGS_PUSH;
    handleDDPPacket(&p,DDP_HEADER_LEN+3);
    checkRealtimeMaintenance(); CHECK(strip.shows==1 && strip.lastShow==100);
    auto p2=packet(0,false,{44,55,66}); p2.flags&=~DDP_FLAGS_PUSH;
    handleDDPPacket(&p2,DDP_HEADER_LEN+3);
    fakeTime=115; checkRealtimeMaintenance(); CHECK(strip.shows==1);
    fakeTime=116; checkRealtimeMaintenance(); CHECK(strip.shows==2 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"entering and exiting realtime schedule a WebSocket update", [] {
    auto p=packet(0,false,{11,22,33}); handleDDPPacket(&p,DDP_HEADER_LEN+3);
    CHECK(interfaceUpdateCallMode==CALL_MODE_WS_SEND);
    interfaceUpdateCallMode=CALL_MODE_INIT;
    handleDDPPacket(&p,DDP_HEADER_LEN+3);
    CHECK(interfaceUpdateCallMode==CALL_MODE_INIT); // already live: no spam per packet
    exitRealtime();
    CHECK(interfaceUpdateCallMode==CALL_MODE_WS_SEND);
  }});
  cases.push_back({"DDP show defers while buses are busy and renders the latest coalesced frame", [] {
    strip.frameTime=2; fakeTime=100; BusManager::busesReady=false;
    auto p1=packet(0,false,{11,22,33}); handleDDPPacket(&p1,DDP_HEADER_LEN+3);
    checkRealtimeMaintenance(); CHECK(strip.shows==0 && e131NewData);
    auto p2=packet(0,false,{44,55,66}); handleDDPPacket(&p2,DDP_HEADER_LEN+3);
    BusManager::busesReady=true; fakeTime=105;
    checkRealtimeMaintenance();
    CHECK(strip.shows==1 && !e131NewData && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"exitRealtime clears pending deferred realtime frame flags", [] {
    BusManager::busesReady=false;
    auto p=packet(0,false,{11,22,33}); handleDDPPacket(&p,DDP_HEADER_LEN+3);
    CHECK(e131NewData && e131NewDataPushed);
    exitRealtime();
    CHECK(!e131NewData && !e131NewDataPushed);
  }});
  cases.push_back({"DDP timeout smoothly fades out to off when transitions are enabled", [] {
    fakeTime=100; bri=0; briT16=0; arlsForceMaxBri=true; transitionDelay=700;
    auto p=packet(0,true,{80,40,20,10}); handleDDPPacket(&p,DDP_HEADER_LEN+4);
    CHECK(realtimeMode==REALTIME_MODE_DDP && realtimeFadeDir==RealtimeFadeDir::In && strip.lastBri16==0);
    fakeTime=250; checkRealtimeMaintenance(); // halfway through 300ms wake-in bloom
    CHECK(realtimeFadeDir==RealtimeFadeDir::In && strip.lastBri16>(100U<<8) && strip.lastBri16<(155U<<8));
    fakeTime=400; checkRealtimeMaintenance(); // bloom finished at full 255
    CHECK(realtimeFadeDir==RealtimeFadeDir::None && strip.lastBri16==(255U<<8));
    fakeTime=2601; checkRealtimeMaintenance();
    CHECK(realtimeMode==REALTIME_MODE_DDP && realtimeFadeDir==RealtimeFadeDir::Out && realtimeFadeDur==700);
    fakeTime=2951; checkRealtimeMaintenance(); // halfway through 700ms fade-out
    CHECK(realtimeMode==REALTIME_MODE_DDP && strip.lastBri16>(100U<<8) && strip.lastBri16<(155U<<8));
    fakeTime=3301; checkRealtimeMaintenance(); // fade completes -> exits realtime
    CHECK(realtimeMode==REALTIME_MODE_INACTIVE && realtimeFadeDir==RealtimeFadeDir::None && strip.lastBri16==0);
  }});
  cases.push_back({"new DDP packet mid-fade-out reverses cleanly into wake-in bloom", [] {
    fakeTime=100; bri=0; briT16=0; arlsForceMaxBri=true; transitionDelay=700;
    auto p=packet(0,true,{80,40,20,10}); handleDDPPacket(&p,DDP_HEADER_LEN+4);
    fakeTime=400; checkRealtimeMaintenance(); // finish initial wake-in
    fakeTime=2601; checkRealtimeMaintenance();
    fakeTime=2951; checkRealtimeMaintenance();
    CHECK(realtimeFadeDir==RealtimeFadeDir::Out && strip.lastBri16<(155U<<8));
    auto p2=packet(0,true,{90,50,30,15}); handleDDPPacket(&p2,DDP_HEADER_LEN+4);
    CHECK(realtimeMode==REALTIME_MODE_DDP && realtimeFadeDir==RealtimeFadeDir::In);
    fakeTime=3251; checkRealtimeMaintenance();
    CHECK(realtimeFadeDir==RealtimeFadeDir::None && strip.lastBri16==(255U<<8));
  }});
  cases.push_back({"DDP timeout dips to black then fades up into restored WLED brightness", [] {
    fakeTime=100; bri=128; briT16=128<<8; arlsForceMaxBri=true; transitionDelay=700;
    auto p=packet(0,true,{80,40,20,10}); handleDDPPacket(&p,DDP_HEADER_LEN+4);
    fakeTime=400; checkRealtimeMaintenance();
    fakeTime=2601; checkRealtimeMaintenance();
    CHECK(realtimeFadeDir==RealtimeFadeDir::Out && realtimeFadeDur==400);
    // The last picture is still in the buffer. It must not light up between the fade to black and the fade in.
    strip.brightestShow=0; const unsigned shows=strip.shows;
    fakeTime=3001; checkRealtimeMaintenance();
    CHECK(realtimeMode==REALTIME_MODE_INACTIVE && transitionActive && briT16==0 && briOld16==0);
    CHECK(strip.shows>shows && strip.brightestShow==0 && strip.lastBri16==0);
  }});
  cases.push_back({"DDP link-health telemetry tracks rx, late sequence drops, and max frame gap", [] {
    fakeTime=100;
    auto p1=packet(0,true,{11,22,33,44}); p1.sequenceNum=4; handleDDPPacket(&p1,DDP_HEADER_LEN+4);
    fakeTime=112;
    auto p2=packet(0,true,{55,66,77,88}); p2.sequenceNum=5; handleDDPPacket(&p2,DDP_HEADER_LEN+4);
    fakeTime=130;
    auto late=packet(0,true,{99,99,99,99}); late.sequenceNum=3; handleDDPPacket(&late,DDP_HEADER_LEN+4);
    CHECK(ddpPacketsRx==2 && ddpDroppedSeq==1 && ddpMaxGapMs==12);
  }});
  cases.push_back({"DDP tracks realtimeHasWhite across RGBW, RGB, and exitRealtime", [] {
    auto pw=packet(0,true,{11,22,33,44}); handleDDPPacket(&pw,DDP_HEADER_LEN+4);
    CHECK(realtimeHasWhite);
    auto p3=packet(0,false,{11,22,33}); handleDDPPacket(&p3,DDP_HEADER_LEN+3);
    CHECK(!realtimeHasWhite);
    handleDDPPacket(&pw,DDP_HEADER_LEN+4); CHECK(realtimeHasWhite);
    exitRealtime(); CHECK(!realtimeHasWhite);
  }});
  cases.push_back({"DDP 16-bit RGB48 preserves Q8.8 sub-LSB values and cleans up on 8-bit switch or exit", [] {
    e131_packet_t p;
    p.flags|=DDP_FLAGS_PUSH; p.dataType=0x0C; p.channelOffset=htonl(0); p.dataLen=htons(6);
    // R=0x0180 (384 -> ~1.50 LSB = 382 in Q8.8), G=0xFFFF (65280), B=0x0080 (128 -> ~0.50 LSB = 128 in Q8.8)
    const byte payload[6]={0x01,0x80,0xFF,0xFF,0x00,0x80};
    std::copy(payload,payload+6,p.data);
    handleDDPPacket(&p,DDP_HEADER_LEN+6);
    CHECK(!realtimeHasWhite && strip.hasRealtimeRgb16());
    CHECK(strip._realtimeRgb16[0]==383 && strip._realtimeRgb16[1]==65280 && strip._realtimeRgb16[2]==128);
    CHECK(strip.colors[0]==RGBW32(1,255,1,0));
    auto p8=packet(0,false,{10,20,30}); handleDDPPacket(&p8,DDP_HEADER_LEN+3);
    CHECK(!strip.hasRealtimeRgb16() && strip.colors[0]==RGBW32(10,20,30,0));
    handleDDPPacket(&p,DDP_HEADER_LEN+6); CHECK(strip.hasRealtimeRgb16());
    exitRealtime(); CHECK(!strip.hasRealtimeRgb16());
  }});
  cases.push_back({"DDP 16-bit RGBW64 preserves all four Q8.8 channels and realtimeHasWhite", [] {
    e131_packet_t p;
    p.flags|=DDP_FLAGS_PUSH; p.dataType=0x1C; p.channelOffset=htonl(0); p.dataLen=htons(16);
    // LED 0: R=0x0180 (383), G=0x8000 (32640), B=0x0080 (128), W=0xFFFF (65280)
    // LED 1: R=0x0040 (64),  G=0x0000 (0),     B=0x0100 (255), W=0x0280 (638)
    const byte payload[16]={
      0x01,0x80, 0x80,0x00, 0x00,0x80, 0xFF,0xFF,
      0x00,0x40, 0x00,0x00, 0x01,0x00, 0x02,0x80
    };
    std::copy(payload,payload+16,p.data);
    handleDDPPacket(&p,DDP_HEADER_LEN+16);
    CHECK(realtimeHasWhite && strip.hasRealtimeRgb16());
    CHECK(strip._realtimeRgb16[0]==383 && strip._realtimeRgb16[1]==32640 && strip._realtimeRgb16[2]==128 && strip._realtimeRgb16[3]==65280);
    CHECK(strip._realtimeRgb16[4]==64 && strip._realtimeRgb16[5]==0 && strip._realtimeRgb16[6]==255 && strip._realtimeRgb16[7]==638);
    CHECK(strip.colors[0]==RGBW32(1,128,1,255) && strip.colors[1]==RGBW32(0,0,1,2));
    // Switching to 16-bit RGB48 clears realtimeHasWhite and zeroes W
    e131_packet_t pRgb;
    pRgb.flags|=DDP_FLAGS_PUSH; pRgb.dataType=0x0C; pRgb.channelOffset=htonl(0); pRgb.dataLen=htons(6);
    const byte rgbPayload[6]={0x10,0x00,0x20,0x00,0x30,0x00};
    std::copy(rgbPayload,rgbPayload+6,pRgb.data);
    handleDDPPacket(&pRgb,DDP_HEADER_LEN+6);
    CHECK(!realtimeHasWhite && strip._realtimeRgb16[3]==0);
    exitRealtime(); CHECK(!strip.hasRealtimeRgb16() && !realtimeHasWhite);
  }});
  cases.push_back({"realtime dither refresh re-presents at 8ms without delaying DDP PUSH or extending timeout", [] {
    strip.frameTime=11; fakeTime=100; BusManager::ditherRefreshNeeded=true;
    auto p1=packet(0,false,{11,22,33}); handleDDPPacket(&p1,DDP_HEADER_LEN+3);
    const uint32_t expectedTimeout=realtimeTimeout;
    checkRealtimeMaintenance(); CHECK(strip.shows==1 && strip.lastShow==100);
    fakeTime=107; checkRealtimeMaintenance(); CHECK(strip.shows==1); // < 8ms: wait
    fakeTime=108; checkRealtimeMaintenance(); CHECK(strip.shows==2 && strip.lastShow==108 && realtimeTimeout==expectedTimeout);
    // Arriving DDP PUSH at t=111 (11ms after packet show at t=100, only 3ms after dither refresh at t=108) must NOT be delayed!
    auto p2=packet(0,false,{44,55,66}); handleDDPPacket(&p2,DDP_HEADER_LEN+3);
    fakeTime=111; checkRealtimeMaintenance();
    CHECK(strip.shows==3 && strip.shown[0]==RGBW32(44,55,66,0));
  }});
  cases.push_back({"timeout fade-out and resume work smoothly when WLED is off and arlsForceMaxBri is false", [] {
    fakeTime=100; bri=0; briT16=0; briLast=180; arlsForceMaxBri=false; transitionDelay=700;
    auto p=packet(0,false,{80,40,20}); handleDDPPacket(&p,DDP_HEADER_LEN+3);
    fakeTime=400; checkRealtimeMaintenance(); // bloom finished at briLast=180
    CHECK(realtimeFadeDir==RealtimeFadeDir::None && strip.lastBri16==(180U<<8));
    fakeTime=2601; checkRealtimeMaintenance(); // timeout starts fade-out from briLast (180), not 0!
    CHECK(realtimeFadeDir==RealtimeFadeDir::Out && realtimeFadeFromBri16==(180U<<8));
    fakeTime=2951; checkRealtimeMaintenance(); // halfway through fade-out
    CHECK(strip.lastBri16>(70U<<8) && strip.lastBri16<(110U<<8));
    auto p2=packet(0,false,{90,50,30}); handleDDPPacket(&p2,DDP_HEADER_LEN+3); // resume reverses cleanly toward briLast!
    CHECK(realtimeFadeDir==RealtimeFadeDir::In && realtimeFadeToBri16==(180U<<8));
    fakeTime=3251; checkRealtimeMaintenance();
    CHECK(realtimeFadeDir==RealtimeFadeDir::None && strip.lastBri16==(180U<<8));
  }});
  cases.push_back({"parseNotifyPacket rejects short packets without out-of-bounds reads", [] {
    fakeTime=5000; // past 1000ms self-notification debounce
    // Exact heap-sized buffers so ASan catches any 1-byte overread
    for (size_t sz : {0u, 1u, 11u}) {
      std::vector<uint8_t> pkt(sz, 0);
      if (sz > 2) pkt[2]=200;
      parseNotifyPacket(pkt.data(), pkt.size());
      CHECK(stateUpdatedCalls==0 && bri==77);
    }
    // Version 9+ with len < 37 cannot read sync group byte udpIn[36]
    std::vector<uint8_t> shortV9(36, 0);
    shortV9[1]=1; shortV9[2]=200; shortV9[11]=9;
    parseNotifyPacket(shortV9.data(), shortV9.size());
    CHECK(stateUpdatedCalls==0 && bri==77);
    // Exact #5942 reproducer: v12 claiming 1 segment (stride=36) in a 42-byte packet
    std::vector<uint8_t> truncV12(42, 0);
    truncV12[1]=1; truncV12[2]=150; truncV12[11]=12; truncV12[36]=1;
    truncV12[39]=1; truncV12[40]=36; truncV12[41]=0;
    parseNotifyPacket(truncV12.data(), truncV12.size());
    CHECK(stateUpdatedCalls==1 && bri==150 && strip.main.isActive() && strip.main.stop==8);
    // Stride smaller than segMinSize (including stride=0) must not read or deactivate segments
    reset(); fakeTime=5000;
    std::vector<uint8_t> badStride(77, 0);
    badStride[1]=1; badStride[2]=160; badStride[11]=12; badStride[36]=1;
    badStride[39]=2; badStride[40]=0;
    parseNotifyPacket(badStride.data(), badStride.size());
    CHECK(stateUpdatedCalls==1 && bri==160 && strip.main.isActive());
    // Valid v12 packet with 1 full 36-byte segment applies cleanly (including high-bit timebase/Toki shifts)
    reset(); fakeTime=5000;
    std::vector<uint8_t> fullV12(41 + 36, 0);
    fullV12[1]=1; fullV12[2]=210; fullV12[11]=12; fullV12[25]=0x80; fullV12[29]=100; fullV12[30]=0x80;
    fullV12[36]=1; fullV12[39]=1; fullV12[40]=36;
    fullV12[41+0]=0; // seg id
    fullV12[41+1]=0; fullV12[41+2]=2; // start=2
    fullV12[41+3]=0; fullV12[41+4]=10; // stop=10
    fullV12[41+5]=1; fullV12[41+6]=0; // grouping, spacing
    fullV12[41+11]=42; // mode
    fullV12[41+15]=11; fullV12[41+16]=22; fullV12[41+17]=33; fullV12[41+18]=44; // primary RGBW
    fullV12[41+35]=1; // stopY=1
    parseNotifyPacket(fullV12.data(), fullV12.size());
    CHECK(stateUpdatedCalls==1 && bri==210 && strip.main.start==2 && strip.main.stop==10);
    CHECK(strip.main.mode==42 && strip.main.segColors[0]==RGBW32(11,22,33,44));
    CHECK(toki.now.sec==0x80000000U);
  }});
  cases.push_back({"all 16-bit RGB48 and RGBW64 samples match the original Q8.8 conversion", [] {
    for (unsigned channels : {3U, 4U}) {
      auto p = packet(0, channels == 4, std::vector<byte>(channels * 2));
      p.dataType = channels == 4 ? 0x1C : 0x0C;
      for (unsigned value = 0; value <= 65535U; ++value) {
        for (unsigned ch = 0; ch < channels; ++ch) {
          const uint16_t word = value + ch * 257U;
          p.data[2 * ch] = word >> 8;
          p.data[2 * ch + 1] = word;
        }
        handleDDPPacket(&p, DDP_HEADER_LEN + channels * 2);
        CHECK(strip.hasRealtimeRgb16());
        for (unsigned ch = 0; ch < channels; ++ch) {
          const uint16_t word = value + ch * 257U;
          CHECK(strip._realtimeRgb16[ch] == (uint32_t(word) * 65280U + 32768U) / 65535U);
        }
        if (channels == 3) CHECK(!strip._realtimeRgb16[3]);
        fakeTime += 8;
      }
    }
  }});
  cases.push_back({"DDP replacement, empty PUSH and dither count one fresh bus submission", [] {
    strip.frameTime = 2;
    BusManager::busesReady = false;
    BusManager::ditherRefreshNeeded = true;
    auto p = packet(0, false, {10,20,30});
    auto empty = packet(0, false, {});
    for (byte i = 1; i <= 4; ++i) {
      p.data[0] = i;
      handleDDPPacket(&p, 13);
      checkRealtimeMaintenance();
      ++fakeTime;
    }
    handleDDPPacket(&empty, 10);
    CHECK(ddpDelivery.pending && ddpDelivery.ready == 4 && ddpDelivery.coalesced == 3);
    CHECK(ddpDelivery.shown == 0 && ddpDelivery.cleared == 0);
    BusManager::busesReady = true;
    fakeTime = 112;
    checkRealtimeMaintenance();
    CHECK(R(strip.shown[0]) == 4 && !ddpDelivery.pending && ddpDelivery.shown == 1);
    CHECK(ddpDelivery.lastAge == 9 && ddpDelivery.maxAge == 9);
    CHECK(ddpDelivery.ageBins[6] == 1 && DDP_BOUNDS[6] == 10);
    fakeTime += 8;
    checkRealtimeMaintenance();
    CHECK(strip.shows == 2 && ddpDelivery.shown == 1);
    fakeTime += 8;
    handleDDPPacket(&p, 13);
    checkRealtimeMaintenance();
    CHECK(ddpDelivery.shown == 2 && ddpDelivery.ageBins[0] == 1);
    CHECK(ddpDelivery.maxAge == 9 && ddpDelivery.lastAge == 0);
  }});
  cases.push_back({"DDP pending update cleared on exit and sender change", [] {
    auto p = packet(0, false, {10,20,30});
    handleDDPPacket(&p, 13, 1);
    handleDDPPacket(&p, 13, 2);
    CHECK(ddpDelivery.pending && ddpDelivery.ready == 2 && ddpDelivery.cleared == 1);
    exitRealtime();
    CHECK(ddpDelivery.cleared == 2 && !ddpDelivery.pending && !ddpDelivery.shown);
    clearDdpPending();
    CHECK(ddpDelivery.cleared == 2 && !ddpDelivery.coalesced);
    realtimeOverride = 1;
    handleDDPPacket(&p, 13, 2);
    CHECK(!ddpDelivery.pending && ddpDelivery.ready == 2);
  }});
  cases.push_back({"DDP delay uses the latest PUSH across clock rollover and staged chunks", [] {
    fakeTime = UINT32_MAX - 15;
    auto p = packet(0, false, {10,20,30});
    handleDDPPacket(&p, 13);
    checkRealtimeMaintenance();
    p.flags &= ~DDP_FLAGS_PUSH;
    fakeTime += 4;
    handleDDPPacket(&p, 13);
    CHECK(!ddpDelivery.pending && ddpDelivery.ready == 1);
    fakeTime = UINT32_MAX - 4;
    auto end = packet(3, false, {40,50,60});
    handleDDPPacket(&end, 13);
    fakeTime = 3;
    checkRealtimeMaintenance();
    CHECK(ddpDelivery.ready == 2 && ddpDelivery.shown == 2 && ddpDelivery.lastAge == 8);
    CHECK(ddpDelivery.ageBins[5] == 1 && !ddpDelivery.pending);
  }});
  cases.push_back({"DDP delivery accounting remains balanced over mixed bursts and pauses", [] {
    strip.frameTime = 2;
    BusManager::ditherRefreshNeeded = true;
    auto p = packet(0, false, {10,20,30});
    for (unsigned n = 1; n <= 10000; ++n) {
      fakeTime += (n * 7U) % 13U;
      BusManager::busesReady = n % 5U != 0;
      if (n % 3U) handleDDPPacket(&p, 13);
      if (n % 13U == 0) handleDDPPacket(&p, 13);
      if (n % 401U == 0) exitRealtime();
      checkRealtimeMaintenance();
      CHECK(ddpDelivery.ready == ddpDelivery.shown + ddpDelivery.coalesced + ddpDelivery.cleared + ddpDelivery.pending);
    }
    uint32_t count = 0;
    for (uint32_t b : ddpDelivery.ageBins) count += b;
    CHECK(count == ddpDelivery.shown && count > 1000);
  }});
  unsigned failures=0;
  for (const auto& entry : cases) {
    reset();
    try { entry.second(); std::cout<<"PASS "<<entry.first<<'\n'; }
    catch(const std::exception& e) { failures++; std::cout<<"FAIL "<<entry.first<<": "<<e.what()<<'\n'; }
  }
  std::cout<<cases.size()-failures<<'/'<<cases.size()<<" realtime cases passed\n";
  return failures ? 1 : 0;
}
