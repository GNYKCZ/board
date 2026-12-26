// Included inside RadioProbe's private namespace. Only the radio worker owns
// radio state. The SPI task exchanges complete messages through bounded queues.
#if WIFI_IRQ && !WIFI_BURST
#error IRQ v4 requires cumulative ACKs and paced encrypted unicast
#endif
#if WIFI_BURST
#if !WIFI_PACED || WIFI_PRELOAD
#error Burst requires paced single-buffer transport
#endif
#if IP570_HYBRID
#if HYBRID_REPLICA
constexpr uint8_t BenchMagic=0xea, Wake=255;
#else
constexpr uint8_t BenchMagic=0xe8, Wake=255;
#endif
#elif IP570_FOUR_CHIP
constexpr uint8_t BenchMagic=0xe7, Wake=255;
#else
constexpr uint8_t BenchMagic=BL_VERSION==2?0xe6:0xe5, Wake=255;
#endif
constexpr unsigned BatchSize=4U*99U+19U;
constexpr uint32_t MeasureLimit=160000U;
static std::atomic<unsigned> boardProfile{0}, recentMac[Roles];
static unsigned sessionProfile;
static unsigned packedTx, packedRx;
static void burstStats();
#else
constexpr uint8_t BenchMagic=0xe4, Wake=255;
#endif
constexpr unsigned Envelope=18;
constexpr uint32_t AckLimitUs=16000;
// G's boot_poll() allows 500 ms per request/response. Leave room for both
// directions. A control frame can also be 75 bytes, so check the boot header.
constexpr uint32_t BootAckLimitUs=160000;
bool bootHandshake(const BLMessage &message,unsigned from,unsigned dest) {
  const uint8_t *p=message.data;
  return message.size==75 && (message.kind==BL_UART || message.kind==BL_P2) &&
         p[0]==(from==0?0xb0:0xb1) && p[2]>=1 && p[2]<=4 &&
         p[3]==(from==0?dest:from) && blCrc(p,73)==((unsigned)p[73]<<8 | p[74]);
}
unsigned radioChannel();
std::atomic<bool> ackTimer{false};
std::atomic<bool> bridging{false};
std::atomic<unsigned> benchFault{0}, spiCells{0};
std::atomic<bool> spiOnline{false};
std::atomic<unsigned> maxCellUs{0};
QueueHandle_t toSpi, toRadio[BL_PEER+1];
// One producer and one FIFO consumer. In addition to the queued slots, the
// consumer can hold one fragmented message and the producer can fill one.
constexpr unsigned SpiQueueDepth=6;
BLMessage spiMessages[SpiQueueDepth+2];
uint8_t spiWriteSlot=0;
uint32_t runId, retries, duplicates, accepted, sentPackets;
#if WIFI_PIPELINE
// Four queued entries, one in use and a free producer slot per link.
struct AirSlot { BLMessage message; uint32_t queued; };
AirSlot airSlots[BL_PEER+1][6];
uint8_t airWrite[BL_PEER+1];
constexpr uint32_t AckDelay=200U, RetryFloor=3200U;
#else
constexpr uint32_t AckDelay=550U, RetryFloor=1600U;
#endif
inline uint32_t ackWindow(unsigned peer) {
#if WIFI_PIPELINE
  // G requests a short P2 response. Allow it to carry the radio ACK;
  // a duplicate or an already occupied lane still needs an immediate ACK.
  if (role==2 && peer==0) return 1100U;
#else
  (void)peer;
#endif
  return AckDelay;
}
struct Direction {
  uint32_t tx,rx,started,lastAttempt;
  uint32_t retryUs=RetryFloor;
#if WIFI_PIPELINE
  uint32_t resend,dup,full,rttMax,queueMax,dispatchMax,slow,ackOnly;
#endif
  uint32_t limitUs=AckLimitUs;
  unsigned length;
  bool retried,ackPending;
  uint32_t ackSince;
#if WIFI_BURST
  uint32_t expiredSeq;
#else
  uint8_t bytes[Envelope+BL_MAX];
#endif
};
Direction lanes[Roles];
unsigned ackExpired=Roles;
std::atomic<int> lastRssi[Roles];
std::atomic<unsigned> airOk[Roles],airFail[Roles];
unsigned rejected[Roles];
#if WIFI_PACED
#if !WIFI_REFILL_WINDOW || !WIFI_PIPELINE
#error Paced transport requires Window
#endif
// One producer in the radio task. Only the completion callback releases
// the slot. Never infer application delivery from a MAC success.
bool pacingEnabled=false;
std::atomic<unsigned> inflight{Roles}, submittedAt{0};
std::atomic<unsigned> macPeak[Roles],macSlow[Roles],macCount[Roles],macSum[Roles];
#if IP570_HYBRID
static std::atomic<unsigned> bridgeMacPeak[Roles];
// A completion identifies the destination, not the individual send.
// Limit to one outstanding ESP-NOW frame per destination, including discovery.
static std::atomic<unsigned> busyMask{0}, startedUs[Roles], sentSeq[Roles];
#endif
static void finishFrame(unsigned peer) {
#if WIFI_AIR_LAB
  if (!(airBusy.load()&(1U<<peer))) return;
  unsigned dt=micros()-airStarted[peer].load();
#else
#if IP570_HYBRID
  if (!(busyMask.load()&(1U<<peer))) return;
  unsigned dt=micros()-startedUs[peer].load();
#else
  if (inflight.load()!=peer) return;
  unsigned dt=micros()-submittedAt.load();
#endif
#endif
#if WIFI_BURST
  recentMac[peer].store(dt);
#if WIFI_AIR_LAB
  unsigned row=airFlightRow[peer].load();
  if (row && row<=4096 && airTimes && dt>airTimes[row-1].mac) {
    airTimes[row-1].mac=dt; airTimes[row-1].op=airFlightOp[peer].load();
  }
#endif
#endif
  if (dt>macPeak[peer].load()) macPeak[peer].store(dt);
#if IP570_HYBRID
  if (bridging.load() && dt>bridgeMacPeak[peer].load()) bridgeMacPeak[peer].store(dt);
#endif
  if (dt>=1600U) ++macSlow[peer];
  ++macCount[peer];
  macSum[peer].fetch_add(dt);
#if WIFI_AIR_LAB
  airBusy.fetch_and(~(1U<<peer));
#elif IP570_HYBRID
  busyMask.fetch_and(~(1U<<peer));
#else
  inflight.store(Roles);
#endif
#if RADIO_TASK_IRQ
  if (bridging.load()) notifyRadio();
#else
  if (bridging.load()) xQueueSend(incoming,&Wake,0);
#endif
}
#endif
#if HYBRID_UDP
#include "../Hybrid/udp.h"
#endif
#if HYBRID_REPLICA
#include "../Hybrid/replica_wire.h"
#endif
#if HTRACE
#include "../Hybrid/trace.h"
#endif
#if HYBRID_REPLICA
#include "../Hybrid/replica.h"
#endif
static esp_err_t submitFrame(unsigned dest,const uint8_t *data,unsigned size,uint32_t queued=0) {
#if HYBRID_UDP
  return sendReplayUdp(dest,data,size);
#endif
#if WIFI_AIR_LAB
  if (udpFd>=0) {
    auto *sample=data[3]?stamp(data[Envelope],bl32(data+Envelope+1)):nullptr;
    if (sample && sample->attempts++) sample=nullptr;
    if (sample) sample->submit=micros();
    esp_err_t err=udpSubmit(dest,data,size);
    if (sample) {
      sample->returned=micros();
      // No Wi-Fi TX completion timestamp in the UDP socket API.
      sample->failed=err==ESP_OK?0:2;
    }
    if (err==ESP_OK) notifyRadio();
    return err;
  }
#endif
#if WIFI_PACED
  if (pacingEnabled) {
#if WIFI_AIR_LAB
    // A completion identifies only the destination. Never put two frames
    // to the same peer in the driver, even in the two-destination trial.
    if (airBusy.load() & (1U<<dest)) return -1;
    airSeq[dest].store(data[3]?bl32(data+8):0);
    airFlightRow[dest].store(data[3]?bl32(data+Envelope+1):0);
    airFlightOp[dest].store(data[3]?data[Envelope]:0);
    airStarted[dest].store(micros());
    airBusy.fetch_or(1U<<dest);
#elif IP570_HYBRID
    if (busyMask.load()&(1U<<dest)) return ESP_FAIL;
    sentSeq[dest].store(size>Envelope && data[0]==BenchMagic && data[3]?bl32(data+8):0);
    startedUs[dest].store(micros());
    busyMask.fetch_or(1U<<dest);
#else
    if (inflight.load()!=Roles) return -1;
#if WIFI_AIR5
    activeFrame.store(size>Envelope && data[0]==BenchMagic && data[3]?bl32(data+8):0);
#endif
    submittedAt.store(micros());
    inflight.store(dest);
#endif
  }
#endif
#if WIFI_AIR_LAB
  auto *sample=data[3]?stamp(data[Envelope],bl32(data+Envelope+1)):nullptr;
  if (sample && sample->attempts++) sample=nullptr;
  traceFlight[dest].store(sample);
  if (sample) sample->submit=micros();
#endif
#if HTRACE
  HEvent *t=hstart(dest,data,size,queued);
  if (t) t->b=micros();
#endif
  const esp_err_t status=esp_now_send(peers[dest].mac,data,size);
#if HTRACE
  if (t) {
    t->c=micros();
    if (status!=ESP_OK) { pendingTx[dest].store(nullptr); t->event=3; }
  }
#endif
#if WIFI_AIR_LAB
  if (sample) {
    sample->returned=micros();
    if (status!=ESP_OK) sample->failed=2;
  }
#endif
#if WIFI_PACED
#if WIFI_AIR_LAB
  if (pacingEnabled && status!=ESP_OK) airBusy.fetch_and(~(1U<<dest));
#else
#if IP570_HYBRID
  if (pacingEnabled && status!=ESP_OK) busyMask.fetch_and(~(1U<<dest));
#else
  if (pacingEnabled && status!=ESP_OK) inflight.store(Roles);
#endif
#endif
#endif
  return status;
}

void failBench(unsigned reason) {
  unsigned clear=0;
  benchFault.compare_exchange_strong(clear,reason);
}

void benchStatus() {
  if (!bridging.load()) return;
#if WIFI_PIPELINE
#if WIFI_REFILL_WINDOW
#if WIFI_BURST
#if WIFI_IRQ
  Serial.printf("irq=1 cell=%u\n",(unsigned)BL_CELL);
#endif
  Serial.println("refill_window=5");
#else
  Serial.println("refill_window=4");
#endif
#endif
  Serial.printf("pipeline=1 preload=%u\n",(unsigned)WIFI_PRELOAD);
  for (unsigned i=0;i<Roles;++i) if (i!=role) {
    const Direction &d=lanes[i];
    Serial.printf("path=%s tx=%u rx=%u retry=%u dup=%u full=%u slow=%u ackonly=%u\n",names[i],
        (unsigned)d.tx,(unsigned)d.rx,(unsigned)d.resend,(unsigned)d.dup,(unsigned)d.full,(unsigned)d.slow,(unsigned)d.ackOnly);
    Serial.printf("peak=%s ack_us=%u txq_us=%u rxq_us=%u retry_us=%u\n",names[i],
        (unsigned)d.rttMax,(unsigned)d.queueMax,(unsigned)d.dispatchMax,(unsigned)d.retryUs);
  }
#endif
#if WIFI_PACED
  for (unsigned i=0;i<Roles;i++) if (i!=role)
    Serial.printf("mac=%s n=%u sum=%u peak=%u slow=%u\n",names[i],macCount[i].load(),macSum[i].load(),macPeak[i].load(),macSlow[i].load());
#if WIFI_AIR5
  const char *rateLabel="65M";
#else
  const char *rateLabel="24M";
#endif
#else
  const char *rateLabel="6M/24M";
#endif
  Serial.printf("bridge run=%08lx rate=%s fault=%u cells=%u tx=%lu rx=%lu retries=%lu duplicates=%lu\n",
      (unsigned long)runId,rateLabel,benchFault.load(),spiCells.load(),(unsigned long)sentPackets,
      (unsigned long)accepted,(unsigned long)retries,(unsigned long)duplicates);
  Serial.printf("spi_online=%u max_cell_us=%u\n",spiOnline.load() && !benchFault.load()?1U:0U,maxCellUs.load());
  for (unsigned i=0;i<Roles;i++) if (i!=role)
    Serial.printf("air=%s mbps=%u rssi=%d ack=%u fail=%u rejected=%u\n", names[i],
#if WIFI_AIR5
      65U,
#elif WIFI_PACED
      24U,
#else
      role && i ? 24U:6U,
#endif
      lastRssi[i].load(),airOk[i].load(),airFail[i].load(),rejected[i]);
#if WIFI_BURST
  burstStats();
  Serial.printf("burst=1 mode=%u limit_us=%u bundles_tx=%u bundles_rx=%u\n",sessionProfile,
    sessionProfile==2?MeasureLimit:AckLimitUs,packedTx,packedRx);
#endif
  if (benchFault.load()==51 && ackExpired<Roles) {
    const unsigned i=ackExpired;
    const Direction &lane=lanes[i];
    if (lane.length) Serial.printf("pending=%s seq=%lu bytes=%u limit_us=%lu\n",names[i],
#if WIFI_BURST
      (unsigned long)lane.expiredSeq,
#else
      (unsigned long)lane.tx,
#endif
      lane.length-Envelope,(unsigned long)lane.limitUs);
  }
}

void startBench(const char *id, bool announce=true) {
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
  #if !HYBRID_UDP
  for (unsigned i=0;i<Roles;++i) if (i!=role) {
    esp_now_rate_config_t config={};
    config.phymode=WIFI_PHY_MODE_11G;
#if WIFI_PACED
    config.rate=WIFI_PHY_RATE_24M;
#if WIFI_AIR5
    airRate(config);
#endif
#else
    config.rate=role && i ? WIFI_PHY_RATE_24M : WIFI_PHY_RATE_6M;
#endif
    const auto rateResult=esp_now_set_peer_rate_config(peers[i].mac,&config);
    if (rateResult!=ESP_OK) {
      failBench(53);
      Serial.printf("Rate configuration failed for %s\n",names[i]); return;
    }
  }
  #endif
  if (!toSpi) toSpi=xQueueCreate(SpiQueueDepth,sizeof(uint8_t));
  if (!toSpi) { failBench(54); Serial.println("SPI queue allocation failed"); return; }
  for (unsigned kind=BL_UART;kind<=BL_PEER;++kind) {
    if (blOther(role,kind)>=Roles) continue;
    // blValid bounds each fragment's total size before the SPI task enqueues it.
#if WIFI_PIPELINE
    size_t bytes=sizeof(uint8_t);
#else
    size_t bytes=offsetof(BLMessage,data)+(kind==BL_PEER ? BL_MAX : BL_SMALL);
#endif
    if (!toRadio[kind]) toRadio[kind]=xQueueCreate(4,bytes);
    if (!toRadio[kind]) { failBench(55); Serial.println("Radio queue allocation failed"); return; }
  }
  bridging.store(true);
  if (announce) benchStatus();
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

#if WIFI_BURST
#include "Burst.h"
#else
void acknowledge(Direction &lane,uint32_t number,uint32_t receivedAt) {
  if (!lane.length || number!=lane.tx) return;
  if (lane.limitUs==BootAckLimitUs) { lane.length=0; return; }
  // A retransmission makes the RTT ambiguous. Otherwise track a decaying
  // upper bound per peer, including a guard for callback/scheduler jitter.
  uint32_t estimate=lane.retryUs;
#if WIFI_PIPELINE
  const uint32_t age=receivedAt-lane.started;
  if (age>lane.rttMax) lane.rttMax=age;
  if (age>=1600U) ++lane.slow;
#endif
  if (!lane.retried) {
    const uint32_t sample=receivedAt-lane.started;
    if (sample<AckLimitUs) {
      estimate-= (estimate-RetryFloor)/32U;
      if (estimate<sample+400U) estimate=sample+400U;
    }
  } else {
    estimate+=400U;
  }
  lane.retryUs=estimate>2U*RetryFloor?2U*RetryFloor:estimate;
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
#if WIFI_PIPELINE
  const uint32_t dispatch=micros()-packet.receivedAt;
  if (dispatch>lane.dispatchMax) lane.dispatchMax=dispatch;
#endif
  if (!kind) {
    if (!n) acknowledge(lane,number,packet.receivedAt);
    return;
  }
  if (blOther(role,kind)!=src || !n || n>(kind==BL_PEER?BL_MAX:BL_SMALL)) return;
  acknowledge(lane,bl32(p+14),packet.receivedAt);
  const bool duplicate=number==lane.rx;
  if (duplicate) {
    ++duplicates;
#if WIFI_PIPELINE
    ++lane.dup;
#endif
  }
  else {
    if (number!=lane.rx+1U) return;
    BLMessage &message=spiMessages[spiWriteSlot];
    message.kind=kind; message.size=n;
    memcpy(message.data,p+Envelope,n);
    if (xQueueSend(toSpi,&spiWriteSlot,0)!=pdTRUE) {
#if WIFI_PIPELINE
      ++lane.full;
#endif
      return; // No ACK until admitted.
    }
    spiWriteSlot=(spiWriteSlot+1U) % (SpiQueueDepth+2U);
    lane.rx=number; ++accepted;
  }
  // Give the return message a short opportunity to carry this ACK.
  lane.ackPending=true;
  // A repeated data frame requests another ACK. Do not defer it again.
  bool immediate=duplicate;
#if WIFI_REFILL_WINDOW
  // Neither PERMIT nor the first three fragments has a short SPI receipt to
  // piggyback on. ACK immediately after admission, never on queue failure.
  if (role==2 && src==0 && kind==BL_P2 && n==19U && p[Envelope]==0x36) immediate=true;
  if (role==2 && src==0 && kind==BL_P2 && n==99U &&
      p[Envelope]>=0x30 && p[Envelope]<=0x32) immediate=true;
#endif
  lane.ackSince=immediate ? micros()-ackWindow(src) : packet.receivedAt;
}

void radioOutput() {
  if (!bridging.load() || benchFault.load()) return;
  bool waiting=false;
#if WIFI_PACED
  static unsigned next=0;
  const unsigned first=next;
  if (inflight.load()!=Roles && micros()-submittedAt.load()>=BootAckLimitUs) { failBench(56); return; }
  for (unsigned k=0;k<3;++k) {
    unsigned kind=BL_UART+(first+k)%3;
#else
  for (unsigned kind=BL_UART;kind<=BL_PEER;++kind) {
#endif
    unsigned i=blOther(role,kind);
    if (i>=Roles) continue;
    Direction &lane=lanes[i];
#if WIFI_PACED
    if (inflight.load()!=Roles) {
      if (lane.length && micros()-lane.started>=lane.limitUs) { ackExpired=i; failBench(51); return; }
      waiting|=lane.ackPending;
      continue;
    }
#endif
    bool send=false;
    if (lane.length) {
      const uint32_t now=micros();
      if (now-lane.started>=lane.limitUs) { ackExpired=i; failBench(51); return; }
      // Keep the original deadline and sequence. Space retries from the last
      // attempt, so a delayed task never submits a burst of overdue packets.
      uint32_t interval=lane.limitUs==BootAckLimitUs ?
          4000U+role*700U+(lane.lastAttempt%601U) : lane.retryUs;
#if WIFI_REFILL_WINDOW && !WIFI_PACED
      // A single early retry for the two frames that start a control round.
      // The original sequence, per-peer adaptive backoff for further attempts,
      // and absolute timeout remain unchanged. Never accelerate boot traffic.
      if (role==0 && !lane.retried && lane.limitUs==AckLimitUs &&
          ((kind==BL_UART && lane.length==Envelope+75U && lane.bytes[Envelope]==1U) ||
           (kind==BL_P2 && lane.length==Envelope+19U && lane.bytes[Envelope]==0x36))) interval=2100U;
#endif
      if (now-lane.lastAttempt>=interval) {
#if WIFI_PIPELINE
        ++lane.resend;
#endif
        lane.retried=true; ++retries; send=true;
      }
    } else {
#if WIFI_PIPELINE
      uint8_t slot;
      if (xQueueReceive(toRadio[kind],&slot,0)==pdTRUE) {
        const AirSlot &item=airSlots[kind][slot];
        const BLMessage &message=item.message;
        const uint32_t wait=micros()-item.queued;
        if (wait>lane.queueMax) lane.queueMax=wait;
#else
      static BLMessage message;
      if (xQueueReceive(toRadio[kind],&message,0)==pdTRUE) {
#endif
        if (!++lane.tx) { failBench(52); return; }
        envelope(lane.bytes,i,message.kind,lane.tx,message.size);
        memcpy(lane.bytes+Envelope,message.data,message.size);
        lane.limitUs=bootHandshake(message,role,i)?BootAckLimitUs:AckLimitUs;
        lane.length=Envelope+message.size; lane.retried=false; lane.started=micros();
        ++sentPackets; send=true;
      }
    }
    if (send) {
      lane.lastAttempt=micros();
      blPut32(lane.bytes+14,lane.rx);
      if (submitFrame(i,lane.bytes,lane.length)==ESP_OK) {
        lane.ackPending=false;
#if WIFI_PACED
        next=kind%3;
#endif
      }
      else ++rejected[i];
    }
    if (lane.ackPending && (lane.length || micros()-lane.ackSince>=ackWindow(i))) {
      uint8_t ack[Envelope];
      envelope(ack,i,0,lane.rx,0);
      if (submitFrame(i,ack,sizeof(ack))==ESP_OK) {
#if WIFI_PACED
        next=kind%3;
#endif
        lane.ackPending=false;
#if WIFI_PIPELINE
        ++lane.ackOnly;
#endif
      }
      else ++rejected[i];
    }
    waiting|=lane.ackPending;
  }
  ackTimer.store(waiting);
}

#endif
void spiOutput(uint8_t *tx) {
  static uint8_t readSlot;
  static const BLMessage *out=nullptr;
  static unsigned offset=0;
  static uint16_t txSeq=0;
#if HYBRID_REPLICA && IP570_PEER_WIRED
  if (!out && copyReady) {
    blCell(tx,role,localPair.kind,txSeq++,localPair.data+(role-1)*CopyBytes,CopyBytes,0);
    copyReady=false;
    return;
  }
#endif
  if (!out) {
    if (xQueueReceive(toSpi,&readSlot,0)!=pdTRUE) {
      blCell(tx,role,BL_IDLE,txSeq++,nullptr,0,0);
      return;
    }
    out=&spiMessages[readSlot];
  }
#if WIFI_BURST
#if IP570_HYBRID
  if (out->kind==BL_P2 && out->size==115+BatchSize) {
    const unsigned base=offset ? 115+((offset-115)/99)*99 : 0;
    const unsigned n=base==0?115:base==511?19:99;
    blCell(tx,role,BL_P2,txSeq++,out->data+base,n,offset-base);
    offset+=blPart(n,offset-base);
    if (offset==out->size) { offset=0; out=nullptr; }
    return;
  }
#endif
  if (out->kind==BL_P2 && out->size==BatchSize) {
    // The full bundle occupies one queue slot until its very last SPI cell.
    unsigned base=(offset/99U)*99U;
    unsigned n=base==396U?19U:99U;
    blCell(tx,role,BL_P2,txSeq++,out->data+base,n,offset-base);
    offset+=blPart(n,offset-base);
    if (offset==BatchSize) { offset=0; out=nullptr; }
    return;
  }
#endif
  blCell(tx,role,out->kind,txSeq++,out->data,out->size,offset);
  offset+=blPart(out->size,offset);
  if (offset==out->size) { offset=0; out=nullptr; }
}

void spiInput(uint8_t *tx,const uint8_t *rx,size_t bits) {
  static BLMessage in;
  static unsigned received=0;
  static uint16_t rxSeq=0;
  static bool synced=false,started=false;
  static uint32_t last=0;
  const uint32_t now=micros();
  if (started && now-last>maxCellUs.load()) maxCellUs.store(now-last);
  last=now;
#if RADIO_TASK_IRQ
  ++spiCells;
#else
  const unsigned cells=++spiCells;
  // A delayed radio task needs only one wake. It rearms the timer in
  // radioOutput if an ACK is still pending after it drains the queue.
  if (!(cells&1U) && ackTimer.load()) {
    ackTimer.store(false);
    xQueueSend(incoming,&Wake,0);
  }
#endif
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
#if WIFI_BURST
#if HYBRID_REPLICA && IP570_PEER_WIRED
        if (n==CopyBytes) {
          if (!finishCopy(in)) failBench(86);
          else enqueueBurst(localPair,now);
        } else if ((role==1 && n==62) || (role==2 && n==51)) {
          if (!startCopy(in)) failBench(85);
        } else
#endif
        enqueueBurst(in,now);
#elif WIFI_PIPELINE
        uint8_t &slot=airWrite[kind];
        AirSlot &item=airSlots[kind][slot];
        memcpy(&item.message,&in,offsetof(BLMessage,data)+n);
        item.queued=now;
        if (xQueueSend(toRadio[kind],&slot,0)!=pdTRUE) failBench(64);
        else slot=(slot+1U)%6U;
#else
        if (xQueueSend(toRadio[kind],&in,0)!=pdTRUE) failBench(64);
#endif
        received=0;
#if RADIO_TASK_IRQ
        notifyRadio();
#else
        // If full, pending radio input already wakes the consumer.
        xQueueSend(incoming,&Wake,0);
#endif
      }
    }
  }
  if (benchFault.load()) { blCell(tx,role,BL_FAULT,0,nullptr,0,0); return; }
  if (!started) {
    started=true;
    spiOnline.store(true);
  }
  spiOutput(tx);
}
