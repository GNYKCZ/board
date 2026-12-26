// Included inside the radio task namespace. SPI is the only producer of
// airSlots. Radio owns the sliding windows and is the only SPI FIFO writer.
static bool sealed(const uint8_t *p,unsigned n) {
  return n>=2 && blCrc(p,n-2)==((unsigned)p[n-2]<<8 | p[n-1]);
}

static bool validBatch(const uint8_t *p) {
  for (unsigned j=0;j<4;j++) {
    const uint8_t *f=p+99*j;
    if (f[0]!=0x30+j || memcmp(f+1,p+1,16) || !sealed(f,99)) return false;
  }
  return p[396]==0x34 && !memcmp(p+397,p+1,8) && sealed(p+396,19);
}

#if WIFI_AIR5
static std::atomic<uint32_t> resultQueued;
static std::atomic<bool> guardPrefix;
#endif
static void enqueueBurst(const BLMessage &in,uint32_t now) {
  const unsigned k=in.kind;
  uint8_t &slot=airWrite[k];
  AirSlot &item=airSlots[k][slot];
  static unsigned fragments=0;
#if WIFI_AIR5
  if (role==1 && k==BL_UART && in.size==62) {
    resultQueued.store(now);
    guardPrefix.store(true);
  }
#endif
  if (role==0 && k==BL_P2 && (fragments || (in.size==99 && in.data[0]==0x30))) {
    if (fragments<4) {
      if (in.size!=99 || in.data[0]!=0x30+fragments || !sealed(in.data,99)) {
        failBench(66); return;
      }
      memcpy(item.message.data+99*fragments,in.data,99);
      ++fragments;
      return;
    }
    if (in.size!=19) { failBench(66); return; }
    memcpy(item.message.data+396,in.data,19);
    if (!validBatch(item.message.data)) { failBench(66); return; }
    item.message.size=BatchSize;
    item.message.kind=k;
    fragments=0;
  } else memcpy(&item.message,&in,offsetof(BLMessage,data)+in.size);
  item.queued=now;
#if WIFI_AIR_LAB
  if (auto *s=stamp(in.data[0],bl32(in.data+1))) s->queued=now;
#endif
  if (xQueueSend(toRadio[k],&slot,0)!=pdTRUE) failBench(64);
  else slot=(slot+1U)%6U;
}

constexpr unsigned FlightCount=3;
struct Flight {
  uint8_t bytes[Envelope+BL_MAX];
  unsigned size,attempts;
  uint32_t start,last,limit;
};
struct Stream {
  Flight flight[FlightCount];
  unsigned head,count;
  bool urgent;
  uint32_t macAvg,hold;
  uint32_t carried,covered,gaps;
};
static Stream streams[Roles];
#if IP570_HYBRID
// Published by the radio worker; USB readers never touch live window state.
struct HybridCounters {
  std::atomic<unsigned> queueUs{0}, dispatchUs{0}, ackUs{0}, retries{0};
};
static HybridCounters linkPeaks[Roles];
static std::atomic<unsigned> bundled{0};
static uint32_t bundleSince;
static bool bundleWaiting;
// G can acknowledge a P2 result in the maintenance data and an inventory
// reply in the next permit. A silent link still has a bounded fallback.
#ifndef HYBRID_UDP
#define HYBRID_UDP 0
#endif
constexpr unsigned BundleWaitUs=HYBRID_UDP?280:700;
static void hybridStatus(char *dst,size_t capacity,unsigned peer) {
  const auto &c=linkPeaks[peer];
  snprintf(dst,capacity," q%u_us=%u dispatch%u_us=%u mac%u_us=%u ack%u_us=%u retry%u=%u fail%u=%u udp%u=%u join%u=%u",
           peer,c.queueUs.load(),peer,c.dispatchUs.load(),peer,bridgeMacPeak[peer].load(),
           peer,c.ackUs.load(),peer,c.retries.load(),peer,airFail[peer].load(),peer,HYBRID_UDP,peer,bundled.load());
}
#endif

static void burstStats() {
  for (unsigned i=0;i<Roles;i++) if (i!=role) {
    const Stream &s=streams[i];
    Serial.printf("flow=%s carry=%u extra=%u gap=%u pending=%u\n",
                  names[i],s.carried,s.covered,s.gaps,s.count);
  }
}

static Flight &at(Stream &s,unsigned offset) {
  return s.flight[(s.head+offset)%FlightCount];
}
static void expireStream(unsigned peer,const Flight &f) {
  Direction &l=lanes[peer];
  l.expiredSeq=bl32(f.bytes+8);
  l.length=f.size;
  l.limitUs=f.limit;
  ackExpired=peer;
  failBench(51);
}
static void confirmThrough(unsigned peer,uint32_t number,uint32_t now) {
  Stream &s=streams[peer];
  Direction &l=lanes[peer];
  if (!s.count || !number || number>l.tx) return;
  unsigned done=0;
  while (s.count) {
    const Flight &f=at(s,0);
    if (bl32(f.bytes+8)>number) break;
    const uint32_t age=now-f.start;
    if (age>=f.limit) { expireStream(peer,f); return; }
    if (age>l.rttMax) {
      l.rttMax=age;
#if IP570_HYBRID
      linkPeaks[peer].ackUs.store(age);
#endif
    }
    if (age>=1600) ++l.slow;
    if (f.attempts==1) {
      const unsigned cap=sessionProfile==2?36000U:10500U;
      unsigned estimate=age+700U;
      if (estimate>cap) estimate=cap;
      l.retryUs=(7U*l.retryUs+estimate)/8U;
      if (l.retryUs<RetryFloor) l.retryUs=RetryFloor;
    }
    ++done; --s.count;
    s.head=(s.head+1U)%FlightCount;
  }
  if (done>1) s.covered+=done-1;
}

static void radioInput(const Datagram &packet) {
  const uint8_t *p=packet.bytes;
  if (benchFault.load() || packet.size<Envelope || p[0]!=BenchMagic ||
      p[2]!=role || bl32(p+4)!=runId) return;
  unsigned src=p[1],kind=p[3],n=bl16(p+12);
#if IP570_FOUR_CHIP || IP570_HYBRID
  // After discovery there is no radio path between the computing parties.
  if ((src && role) || kind==BL_PEER) return;
#endif
  uint32_t number=bl32(p+8);
  if (src>=Roles || src==role || !paired[src] || memcmp(packet.mac,peers[src].mac,6) ||
      !number || n+Envelope!=packet.size) return;
  Direction &l=lanes[src];
  Stream &s=streams[src];
  unsigned delay=micros()-packet.receivedAt;
  if (delay>l.dispatchMax) {
    l.dispatchMax=delay;
#if IP570_HYBRID
    linkPeaks[src].dispatchUs.store(delay);
#endif
  }
  if (!kind) {
#if HTRACE
    if (!n) hrx(packet,src,number,n,7);
#endif
    if (!n && bl32(p+14)==number) confirmThrough(src,number,packet.receivedAt);
    return;
  }
  const bool batch=src==0 && role==2 && kind==BL_P2 && n==BatchSize;
#if WIFI_AIR_LAB
  const bool lateBatch=airPolicy&4096;
  const unsigned head=lateBatch?115:19;
  const bool joined=(airPolicy&(128|4096)) && src==0 && role==2 && kind==BL_P2 &&
                    n==head+BatchSize && p[Envelope]==(lateBatch?8:2) &&
                    sealed(p+Envelope,head) && validBatch(p+Envelope+head);
#else
#if IP570_HYBRID
  const bool joined=src==0 && role==2 && kind==BL_P2 && n==115+BatchSize &&
      p[Envelope]==0xba && sealed(p+Envelope,115) && validBatch(p+Envelope+115);
#else
  constexpr bool joined=false;
#endif
#endif
#if HYBRID_REPLICA
  const bool pair=!role && src && n==PairBytes && p[Envelope]==CopyTag;
  if (!role && ((src==1 && n==62) || (src==2 && n==51))) return;
#else
  constexpr bool pair=false;
#endif
  if (blOther(role,kind)!=src || !n || n>BL_MAX ||
      (kind!=BL_PEER && n>BL_SMALL && !batch && !joined && !pair) || (batch && !validBatch(p+Envelope))) return;
  confirmThrough(src,bl32(p+14),packet.receivedAt);
  if (benchFault.load()) return;
  // Cumulative ACK only for the contiguous prefix admitted to the SPI queue.
  // A gap never advances the receive cursor. Retries use the original sequence.
  if (number<=l.rx) {
#if HTRACE
    hrx(packet,src,number,n,5);
#endif
    ++duplicates; ++l.dup; s.urgent=true;
  } else if (number!=l.rx+1U) {
#if HTRACE
    hrx(packet,src,number,n,6);
#endif
    ++s.gaps;
    if (!l.rx) return;
    s.urgent=true;
  } else {
    BLMessage &item=spiMessages[spiWriteSlot];
    item.kind=kind; item.size=n;
    memcpy(item.data,p+Envelope,n);
    if (xQueueSend(toSpi,&spiWriteSlot,0)!=pdTRUE) { ++l.full; return; }
#if IP570_FOUR_CHIP
    fc_wake();
#endif
    spiWriteSlot=(spiWriteSlot+1U)%(SpiQueueDepth+2U);
#if WIFI_AIR_LAB
    if (n>=5) if (auto *t=stamp(item.data[0],bl32(item.data+1))) {
      t->queued=packet.receivedAt; t->submit=micros(); t->returned=packet.rxTime;
    }
#endif
#if HTRACE
    hrx(packet,src,number,n,4);
#endif
    l.rx=number; ++accepted;
    if (batch) ++packedRx;
#if IP570_HYBRID
    if (joined) ++bundled;
#endif
  }
  const bool newlyPending=!l.ackPending;
  if (newlyPending) {
    l.ackSince=packet.receivedAt;
    // Holding a fallback ACK never delays a reverse data frame. Bound
    // the wait even if no return traffic arrives and do not reset on bursts.
    const unsigned observed=s.macAvg>2000U?2000U:s.macAvg;
    s.hold=sessionProfile==2?9000U+5U*observed:4100U;
#if IP570_HYBRID
    // Same scheduling policy in both modes. A reverse data packet always
    // carries the ACK immediately. This timer only covers a silent peer.
    // The two computing peers now reply only after the wired exchange.
    // Allow those replies to carry the ACK. G can acknowledge final replies
    // earlier, since the next sample is a full period away.
    s.hold=role==0 ? 3600U : 7800U;
#if !HYBRID_UDP
    // The reverse packet is sent immediately when ready. Only defer
    // the standalone ACK, below the 11200 us first retry floor.
    if (!role && src==2 && (n==31 || n==51)) s.hold=9300U;
#endif
#elif WIFI_AIR_LAB
    if (airHold) s.hold=airHold;
#elif WIFI_AIR5
    if (sessionProfile==2) s.hold=18000U;
#endif
  }
#if HYBRID_REPLICA
  // Each result carries only the cumulative ACK of its actual sender.
  // Let the P2 maintenance transaction cover the returned pair. Avoid
  // sending an independent receipt just before the next sample.
  if (!role && pair && newlyPending) s.hold=src==2?7800U:3400U;
  // Late duplicates on P2 often precede STATUS and the next permit.
  // Give the outgoing frame a short opportunity to carry this ACK.
  // Never suppress a gap report or restart an existing deadline.
  if (!role && src==2 && newlyPending && number<=l.rx && s.urgent &&
      (pair || n==31)) {
    s.urgent=false;
    s.hold=1800U;
  }
  if (role && !src && ((n==75 && p[Envelope]==1) || (n==19 && p[Envelope]==0x36)))
    s.hold=6800U;
#endif
  l.ackPending=true;
}

static unsigned retryDelay(unsigned i,const Flight &f) {
#if HYBRID_REPLICA
  if (!role && ((f.size==Envelope+75 && f.bytes[Envelope]==1) ||
                (f.size==Envelope+19 && f.bytes[Envelope]==0x36)))
    return f.attempts==1?10200U:11400U;
#endif
#if WIFI_AIR_LAB
  if (airRetry && f.attempts==1) return airRetry;
#elif WIFI_AIR5 && !IP570_HYBRID
  if (sessionProfile==2 && f.attempts==1) return 28000U;
#endif
  const Stream &s=streams[i];
  unsigned mac=recentMac[i].load();
  if (mac<s.macAvg) mac=s.macAvg;
  if (mac>15000U) mac=15000U;
#if IP570_HYBRID
  // A confirmed MAC failure is retried immediately by radioOutput. With
  // no failure reported, avoid retransmitting while the peer computes.
  const unsigned floor=f.attempts==1?11200U:12500U;
  const unsigned cap=13000U;
#else
  const bool diagnostic=sessionProfile==2;
  const unsigned floor=diagnostic?24000U:7000U;
  const unsigned cap=diagnostic?44000U:11000U;
#endif
  unsigned d=lanes[i].retryUs+2U*mac+500U;
  if (d<floor) d=floor;
  if (f.attempts>1) d+=d/2;
  return d>cap?cap:d;
}

static void radioOutput() {
  if (!bridging.load() || benchFault.load()) return;
  const uint32_t now=micros();
  static unsigned next=0;
  bool wake=false;
  for (unsigned i=0;i<Roles;++i) if (i!=role) {
    Stream &s=streams[i];
    wake|=lanes[i].ackPending;
    for (unsigned j=0;j<s.count;j++) {
      Flight &f=at(s,j);
      if (now-f.start>=f.limit) { expireStream(i,f); return; }
    }
  }
  ackTimer.store(wake);
#if WIFI_AIR_LAB
  const unsigned busy=airBusy.load();
  for (unsigned i=0;i<Roles;i++) if ((busy&(1U<<i)) && now-airStarted[i].load()>=BootAckLimitUs) {
    failBench(56); return;
  }
  if (busy && !airParallel()) return;
#elif IP570_HYBRID
  const unsigned busy=busyMask.load();
  for (unsigned i=0;i<Roles;i++) if ((busy&(1U<<i)) && now-startedUs[i].load()>=BootAckLimitUs) {
    failBench(56); return;
  }
#else
  if (inflight.load()!=Roles) {
    if (now-submittedAt.load()>=BootAckLimitUs) failBench(56);
    return;
  }
#endif
  // Pick one transmission. An urgent/overdue ACK can ride fresh data.
  // Refill packets yield to control data. Rotate ties between the two peers.
  static BLMessage staged[Roles];
  static uint32_t queued[Roles];
  int best=-1;
  unsigned chosen=0,action=0;
  for (unsigned j=0;j<Roles;j++) {
    unsigned i=(next+j)%Roles;
    if (i==role) continue;
#if WIFI_AIR_LAB || IP570_HYBRID
    if (busy&(1U<<i)) continue;
#endif

    // BL_UART = G/P1, BL_P2 = G/P2, BL_PEER = P1/P2.
    const unsigned k=role+i;
    Direction &l=lanes[i];
    Stream &s=streams[i];
    BLMessage &msg=staged[i];
    if (!msg.size) {
      uint8_t slot;
      if (xQueueReceive(toRadio[k],&slot,0)==pdTRUE) {
        const AirSlot &item=airSlots[k][slot];
        memcpy(&msg,&item.message,offsetof(BLMessage,data)+item.message.size);
        queued[i]=item.queued;
      }
    }
#if IP570_HYBRID
    // Join adjacent maintenance frames only. Preserve the FIFO sequence and
    // let a standalone correction leave even when the last refill is over.
    bool collecting=false;
    if (role==0 && i==2 && msg.size==115 && msg.data[0]==0xba) {
      uint8_t slot;
      bundleWaiting=false;
      if (xQueuePeek(toRadio[k],&slot,0)==pdTRUE) {
        const BLMessage &tail=airSlots[k][slot].message;
        if (tail.size==BatchSize && tail.kind==BL_P2) {
          memcpy(msg.data+115,tail.data,BatchSize);
          msg.size+=BatchSize;
          if (xQueueReceive(toRadio[k],&slot,0)!=pdTRUE) { failBench(66); return; }
        }
      } else if (uint32_t(micros()-queued[i])<BundleWaitUs) {
        bundleSince=queued[i];
        bundleWaiting=collecting=true;
      }
    }
#endif
    const bool due=l.ackPending && (s.urgent || now-l.ackSince>=s.hold);
    bool retry=s.count && now-at(s,0).last>=retryDelay(i,at(s,0));
#if WIFI_AIR_LAB
    if (airRetry && s.count && at(s,0).attempts==1 &&
        airFailedSeq[i].load()==bl32(at(s,0).bytes+8)) retry=true;
#elif WIFI_AIR5
    if (
#if !IP570_HYBRID
        sessionProfile==2 &&
#endif
        s.count && at(s,0).attempts==1 &&
        failedFrame[i].load()==bl32(at(s,0).bytes+8)) retry=true;
#endif
    bool fresh=msg.size && s.count<FlightCount;
#if IP570_HYBRID
    if (collecting) fresh=false;
#endif
#if WIFI_AIR5
    // Guard only the next P1 prefix. ACKs, retries and application checks
    // remain active. Use the SPI receive timestamp even if queuing was slow.
    if (fresh && sessionProfile==2 && role==1 && i==2 && msg.size==BL_MAX && guardPrefix.load()) {
      if (uint32_t(micros()-resultQueued.load())<2600U) fresh=false;
      else guardPrefix.store(false);
    }
#endif
    int score=-1;
    unsigned op=0;
#if WIFI_IRQ
    // Only public direction, frame length and queue age influence arbitration.
    // Never skip an earlier frame to the same recipient or change ACK deadlines.
    if (retry) { score=12; op=2; }
    else if (fresh) {
      op=1;
      // Current input, permit, suffix/truncation, ready and output come first.
      score=msg.size==BatchSize?1:(msg.size==BL_MAX || msg.size==115 || msg.size==31)?4:7;
      if (uint32_t(micros()-queued[i])>=2000U) score=8;
#if WIFI_AIR_LAB
      // Grant input the first submission slot, and return credit before
      // the bulky next prefix. No bypass of older traffic on the same link.
      if ((airPolicy&2048) && role==0 && i==1 && msg.size==75) score=19;
      if ((airPolicy&2048) && role==2 && i==0 && msg.size==31) score=9;
      if ((airPolicy&1) && role==0 && i==2 && msg.data[0]==2) score=19;
      if ((airPolicy&1024) && role==2 && i==1 && msg.size==193) score=19;
      if ((airPolicy&2) && role==1 && i==2 && msg.size==11) score=19;
#elif WIFI_AIR5
      if (sessionProfile==2 && role==1 && i==2 && msg.size==11) score=19;
#endif
    } else if (due) { score=10; op=3; }
    if (due && op!=3) score+=10;
#if IP570_HYBRID
#if HYBRID_REPLICA
    if (op==1 && role && msg.size==PairBytes) score=25;
#endif
    if (op==1 && ((role==0 && (msg.size==75 || msg.size==19)) ||
                  (role && (msg.size==62 || msg.size==51)))) score=25;
#if !HYBRID_UDP
    if (!role && op==1 && i==2 && msg.size==19 && msg.data[0]==0x36) score=26;
#endif
#endif
#else
    if (retry) { score=6; op=2; }
    else if (fresh) { score=msg.size==BatchSize?1:4; op=1; }
    else if (due) { score=5; op=3; }
    if (due && score>=0) score+=3;
#endif
    if (score>best) { chosen=i; best=score; action=op; }
  }
  if (best<0) return;
  unsigned i=chosen;
  next=(i+1)%Roles;
  Direction &l=lanes[i];
  Stream &s=streams[i];
  s.macAvg=(7U*s.macAvg+recentMac[i].load())/8U;
  if (action==3) {
    uint8_t ack[Envelope];
    envelope(ack,i,0,l.rx,0);
    if (submitFrame(i,ack,sizeof(ack))!=ESP_OK) { ++rejected[i]; return; }
    ++l.ackOnly;
  } else {
    Flight &f=at(s,action==1?s.count:0);
    if (action==1) {
      if (l.tx==0xffffffffU) { failBench(52); return; }
      const BLMessage &msg=staged[i];
      envelope(f.bytes,i,msg.kind,l.tx+1U,msg.size);
      memcpy(f.bytes+Envelope,msg.data,msg.size);
      f.limit=(sessionProfile==2 || bootHandshake(msg,role,i))?MeasureLimit:AckLimitUs;
      f.size=Envelope+msg.size;
      f.attempts=0;
      f.start=micros();
    }
    blPut32(f.bytes+14,l.rx);
    f.last=micros();
    if (submitFrame(i,f.bytes,f.size,action==1?queued[i]:f.last)!=ESP_OK) {
      ++rejected[i];
      // Refusal is not delivery. Bound a permanently stuck submission.
      if (action==1 && micros()-queued[i]>=f.limit) failBench(67);
      return;
    }
    ++f.attempts;
    if (action==1) {
      unsigned age=f.start-queued[i];
      if (age>l.queueMax) {
        l.queueMax=age;
#if IP570_HYBRID
        linkPeaks[i].queueUs.store(age);
#endif
      }
#if WIFI_AIR_LAB
      unsigned row=bl32(staged[i].data+1);
      if (row && row<=4096 && age>airTimes[row-1].queue) {
        airTimes[row-1].queue=age; airTimes[row-1].qop=staged[i].data[0];
      }
#endif
      if (staged[i].size==BatchSize) ++packedTx;
#if IP570_HYBRID
      if (staged[i].size==115+BatchSize) ++bundled;
#endif
#if HTRACE
#if HYBRID_REPLICA
      if (role && staged[i].size==PairBytes) ++hresults;
#else
      if ((role==1 && staged[i].size==62 && staged[i].data[0]==6) ||
          (role==2 && staged[i].size==51 && staged[i].data[0]==0x38)) ++hresults;
#endif
#endif
      staged[i].size=0;
      ++s.count; ++l.tx; ++sentPackets;
    } else {
      l.retried=true; ++l.resend; ++retries;
#if IP570_HYBRID
      linkPeaks[i].retries.store(l.resend);
#endif
    }
    if (l.ackPending) ++s.carried;
  }
  l.ackPending=false; s.urgent=false;
}

