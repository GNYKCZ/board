// Included inside RadioProbe's private namespace. Only the Arduino loop owns
// radio state. The SPI task exchanges complete messages through bounded queues.
constexpr uint8_t BenchMagic=0xe4, Wake=255;
constexpr unsigned Envelope=18;
unsigned radioChannel();
std::atomic<bool> ackTimer{false};
std::atomic<bool> bridging{false};
std::atomic<unsigned> benchFault{0}, spiCells{0};
std::atomic<bool> spiOnline{false};
std::atomic<unsigned> maxCellUs{0};
QueueHandle_t toSpi, toRadio[Roles];
uint32_t runId, retries, duplicates, accepted, sentPackets;
struct Direction {
  uint32_t tx,rx,started;
  uint32_t retryUs=1600;
  unsigned length;
  bool retried,ackPending;
  uint32_t ackSince;
  uint8_t bytes[Envelope+BL_MAX];
};
Direction lanes[Roles];

void failBench(unsigned reason) {
  unsigned clear=0;
  benchFault.compare_exchange_strong(clear,reason);
}

void benchStatus() {
  if (!bridging.load()) return;
  Serial.printf("bridge run=%08lx rate=24M fault=%u cells=%u tx=%lu rx=%lu retries=%lu duplicates=%lu\n",
      (unsigned long)runId,benchFault.load(),spiCells.load(),(unsigned long)sentPackets,
      (unsigned long)accepted,(unsigned long)retries,(unsigned long)duplicates);
  Serial.printf("spi_online=%u max_cell_us=%u\n",spiOnline.load() && !benchFault.load()?1U:0U,maxCellUs.load());
}

void startBench(const char *id) {
#if ESP_IDF_VERSION_MAJOR >= 5 && defined(ESP_NOW_MAX_DATA_LEN_V2)
  uint8_t token[4];
  if (benchFault.load() || radioChannel()!=Channel) {
    Serial.printf("Bridge unavailable: SPI fault=%u or wrong Wi-Fi channel\n",benchFault.load());
    return;
  }
  if (!running || role>=Roles || outstanding!=Unassigned || !hexBytes(id,token,4,false) ||
      !bl32(token)) {
    Serial.println("Set role and peers, finish ping, then bridge <8 nonzero hex digits>");
    return;
  }
  // Display and encode the number in the same order as the serial command.
  runId=(uint32_t)strtoul(id,nullptr,16);
  for (unsigned i=0;i<Roles;++i) if (i!=role && !paired[i]) {
    Serial.println("Configure both peers first"); return;
  }
  for (unsigned i=0;i<Roles;++i) if (i!=role) {
    esp_now_rate_config_t config={};
    config.phymode=WIFI_PHY_MODE_11G;
    config.rate=WIFI_PHY_RATE_24M;
    if (esp_now_set_peer_rate_config(peers[i].mac,&config)!=ESP_OK) {
      Serial.printf("Rate configuration failed for %s\n",names[i]); return;
    }
  }
  if (!toSpi) toSpi=xQueueCreate(6,sizeof(BLMessage));
  if (!toSpi) { Serial.println("SPI queue allocation failed"); return; }
  for (unsigned i=0;i<Roles;++i) if (i!=role) {
    if (!toRadio[i]) toRadio[i]=xQueueCreate(4,sizeof(BLMessage));
    if (!toRadio[i]) { Serial.println("Radio queue allocation failed"); return; }
  }
  bridging.store(true);
  benchStatus();
#else
  (void)id;
  Serial.println("Bridge requires Arduino ESP32 3.3.12 with ESP-NOW v2");
#endif
}

void envelope(uint8_t *p,unsigned dest,unsigned kind,uint32_t number,unsigned size) {
  p[0]=BenchMagic; p[1]=role; p[2]=dest; p[3]=kind;
  blPut32(p+4,runId); blPut32(p+8,number); blPut16(p+12,size);
  blPut32(p+14,lanes[dest].rx);
}

void acknowledge(Direction &lane,uint32_t number,uint32_t receivedAt) {
  if (!lane.length || number!=lane.tx) return;
  // A retransmission makes the RTT ambiguous. Otherwise track a decaying
  // upper bound per peer, including a guard for callback/scheduler jitter.
  uint32_t estimate=lane.retryUs;
  if (!lane.retried) {
    const uint32_t sample=receivedAt-lane.started;
    if (sample<16000U) {
      estimate-= (estimate-1600U)/32U;
      if (estimate<sample+400U) estimate=sample+400U;
    }
  } else {
    estimate+=400U;
  }
  lane.retryUs=estimate>3200U?3200U:estimate;
  lane.length=0;
}

void radioInput(const Datagram &packet) {
  const uint8_t *p=packet.bytes;
  if (benchFault.load() || packet.size<Envelope || p[0]!=BenchMagic || p[2]!=role ||
      bl32(p+4)!=runId) return;
  unsigned src=p[1],kind=p[3],n=bl16(p+12);
  uint32_t number=bl32(p+8);
  if (src>=Roles || src==role || !paired[src] || memcmp(packet.mac,peers[src].mac,6) ||
      !number || n+Envelope!=packet.size) return;
  Direction &lane=lanes[src];
  if (!kind) {
    if (!n) acknowledge(lane,number,packet.receivedAt);
    return;
  }
  if (blOther(role,kind)!=src || !n || n>(kind==BL_PEER?BL_MAX:BL_SMALL)) return;
  acknowledge(lane,bl32(p+14),packet.receivedAt);
  if (number==lane.rx) ++duplicates;
  else {
    if (number!=lane.rx+1U) return;
    static BLMessage message;
    message.kind=kind; message.size=n;
    memcpy(message.data,p+Envelope,n);
    if (xQueueSend(toSpi,&message,0)!=pdTRUE) return; // No ACK until admitted.
    lane.rx=number; ++accepted;
  }
  // Give the return message a short opportunity to carry this ACK.
  lane.ackPending=true;
  lane.ackSince=micros();
}

void radioOutput() {
  if (!bridging.load() || benchFault.load()) return;
  bool waiting=false;
  for (unsigned i=0;i<Roles;++i) if (i!=role) {
    Direction &lane=lanes[i];
    bool send=false;
    if (lane.length) {
      uint32_t age=micros()-lane.started;
      if (age>=16000U) { failBench(51); return; }
      if (age>=lane.retryUs && !lane.retried) {
        lane.retried=true; ++retries; send=true;
      }
    } else {
      static BLMessage message;
      if (xQueueReceive(toRadio[i],&message,0)==pdTRUE) {
        if (!++lane.tx) { failBench(52); return; }
        envelope(lane.bytes,i,message.kind,lane.tx,message.size);
        memcpy(lane.bytes+Envelope,message.data,message.size);
        lane.length=Envelope+message.size; lane.retried=false; lane.started=micros();
        ++sentPackets; send=true;
      }
    }
    if (send) {
      blPut32(lane.bytes+14,lane.rx);
      if (esp_now_send(peers[i].mac,lane.bytes,lane.length)==ESP_OK) lane.ackPending=false;
    }
    if (lane.ackPending && (lane.length || micros()-lane.ackSince>=550U)) {
      uint8_t ack[Envelope];
      envelope(ack,i,0,lane.rx,0);
      if (esp_now_send(peers[i].mac,ack,sizeof(ack))==ESP_OK) lane.ackPending=false;
    }
    waiting|=lane.ackPending;
  }
  ackTimer.store(waiting);
}

void spiInput(uint8_t *tx,const uint8_t *rx,size_t bits) {
  static BLMessage in,out;
  static unsigned received=0,offset=0;
  static uint16_t rxSeq=0,txSeq=0;
  static bool synced=false,started=false;
  static uint32_t last=0;
  const uint32_t now=micros();
  if (started && now-last>maxCellUs.load()) maxCellUs.store(now-last);
  last=now;
  ++spiCells;
  if (ackTimer.load() && !(spiCells.load()&1U)) xQueueSend(incoming,&Wake,0);
  if (bits!=BL_CELL*8 || !blValid(rx,role)) {
    if (!synced) { memset(tx,0,BL_CELL); return; }
    failBench(61);
  }
  if (!benchFault.load() && rx[2]==BL_SYNC && !started) {
    synced=true;
    blCell(tx,role,BL_READY,0,nullptr,0,0);
    return;
  }
  if (!synced || rx[2]>BL_PEER || bl16(rx+4)!=rxSeq++) failBench(62);
  if (!benchFault.load()) {
    const unsigned kind=rx[2],n=bl16(rx+6),off=bl16(rx+8);
    if (off!=received || (received && (in.kind!=kind || in.size!=n))) failBench(63);
    else if (kind) {
      in.kind=kind; in.size=n;
      unsigned count=blPart(n,off);
      memcpy(in.data+off,rx+10,count); received+=count;
      if (received==n) {
        if (xQueueSend(toRadio[blOther(role,kind)],&in,0)!=pdTRUE) failBench(64);
        received=0;
        // If full, pending radio input already wakes the consumer.
        xQueueSend(incoming,&Wake,0);
      }
    }
  }
  if (benchFault.load()) { blCell(tx,role,BL_FAULT,0,nullptr,0,0); return; }
  if (!started) {
    started=true;
    spiOnline.store(true);
  }
  if (!out.size && xQueueReceive(toSpi,&out,0)!=pdTRUE) out.kind=BL_IDLE;
  blCell(tx,role,out.kind,txSeq++,out.data,out.size,offset);
  if (out.size) {
    offset+=blPart(out.size,offset);
    if (offset==out.size) { offset=0; out.size=0; out.kind=BL_IDLE; }
  }
}
