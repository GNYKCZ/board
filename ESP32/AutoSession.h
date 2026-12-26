// The radio loop owns discovery. No SPI bridge is enabled until G has heard
// the same three boot tickets and recent local SYNC traffic from all boards.
#if IP570_HYBRID
// Distinct discovery magic prevents binding a legacy, non-bundling bridge.
constexpr uint8_t StartupMagic=HYBRID_UDP?0xd4:0xd3, SyncVersion=0xb7;
#elif IP570_FOUR_CHIP
// Never bind a direct-compute board to a bridge or an AirLab image.
constexpr uint8_t StartupMagic=0xcd, SyncVersion=0xb5;
#elif WIFI_IRQ
constexpr uint8_t StartupMagic=0xcc, SyncVersion=0xb4;
#elif WIFI_BURST
constexpr uint8_t StartupMagic=0xcb, SyncVersion=0xb3;
#else
constexpr uint8_t StartupMagic=0xca;
#endif
enum StartupOp { Hello=0x21, Commit, Online };
constexpr unsigned StartupBytes=20, FreshUs=1500000;
bool automatic=false;
uint32_t ticket, peerTicket[Roles], heardAt[Roles], lastStartup, nextStartup;
uint32_t confirmedAt[Roles], readyAt[Roles], stableSince;
bool echoed[Roles], prepared[Roles], online[Roles], stable, committing;
unsigned lastReportedCells, startupRx;
int startupLastError;
uint8_t nextDest, commitTurn;
std::atomic<unsigned> syncCount[Roles], wireCount{0};
unsigned syncSnapshot;
uint32_t lastSync;
bool syncSeen;

// Separate MAC confirmations for discovery and bridge traffic.
#if ESP_IDF_VERSION_MAJOR > 5 || (ESP_IDF_VERSION_MAJOR == 5 && ESP_IDF_VERSION_MINOR >= 5)
#define JOIN_STATS 1
std::atomic<unsigned> macOK[Roles],macFail[Roles],rawRx[Roles],otherRx{0};
std::atomic<bool> observing{false};
unsigned attempts[Roles],validRx[Roles];
uint8_t observedMac[Roles][6];
unsigned observedIndex(const uint8_t *mac) {
  if (mac) for (unsigned i=0;i<Roles;++i)
    if (!memcmp(mac,observedMac[i],6)) return i;
  return Roles;
}
void onDiscoveryTx(const esp_now_send_info_t *info,esp_now_send_status_t status) {
  if (!info || !observing.load()) return;
  unsigned i=observedIndex(info->des_addr);
  if (i<Roles) {
#if WIFI_PACED
#if WIFI_AIR_LAB
    if (auto *s=traceFlight[i].exchange(nullptr)) {
      s->callback=micros(); s->failed=(status!=ESP_NOW_SEND_SUCCESS);
    }
    airPhy[i].store(info->rate);
    if (status!=ESP_NOW_SEND_SUCCESS) airFailedSeq[i].store(airSeq[i].load());
#endif
#if WIFI_AIR5
#if IP570_HYBRID
    if (status!=ESP_NOW_SEND_SUCCESS && (busyMask.load()&(1U<<i))) failedFrame[i].store(sentSeq[i].load());
#else
    if (status!=ESP_NOW_SEND_SUCCESS && inflight.load()==i) failedFrame[i].store(activeFrame.load());
#endif
#endif
#if HTRACE
    hfinish(i,status==ESP_NOW_SEND_SUCCESS,info->rate);
#endif
    finishFrame(i);
#endif
    if (bridging.load()) {
      if (status==ESP_NOW_SEND_SUCCESS) ++airOk[i]; else ++airFail[i];
    } else if (status==ESP_NOW_SEND_SUCCESS) ++macOK[i];
    else ++macFail[i];
  }
}
void observeDiscovery() {
  for (unsigned i=0;i<Roles;++i) memcpy(observedMac[i],peers[i].mac,6);
  if (esp_now_register_send_cb(onDiscoveryTx)==ESP_OK) observing.store(true);
}
#endif

// Before the bridge starts, the STM32 repeats SYNC. Never respond READY here:
// a missing board can arrive minutes later without starting business timers.
void watchSync(const uint8_t *p,size_t bits) {
  ++wireCount;
  if (bits==BL_CELL*8 && p[1]<Roles && p[2]==BL_SYNC && blValid(p,p[1]))
  {
#if WIFI_BURST
    if ((BL_VERSION>=2 || p[1]!=1) && (p[10]!=SyncVersion || (p[11]!=1 && p[11]!=2))) return;
    if (p[1]==0) boardProfile.store(p[11]);
#endif
    ++syncCount[p[1]];
  }
}

bool localSync(uint32_t now) {
#if IP570_FOUR_CHIP
  // The task starts discovery only after the local application self-tests.
  (void)now;
  return true;
#else
  unsigned n=syncCount[role].load();
  if (n!=syncSnapshot) { syncSnapshot=n; lastSync=now; syncSeen=true; }
  if (now-lastSync>350000U) syncSeen=false;
  return syncSeen;
#endif
}

unsigned freshMask(uint32_t now,bool requireEcho) {
  unsigned mask=0;
  for (unsigned i=0;i<Roles;++i) if (i!=role && peerTicket[i] &&
      now-heardAt[i]<FreshUs && (!requireEcho || echoed[i])) mask|=1U<<i;
  return mask;
}

void startupStatus() {
  if (!automatic || bridging.load()) return;
  uint32_t now=micros();
  Serial.printf("join=2 heard=%u echo=%u sync=%u wire=%u fault=%u senderr=%d rx=%u\n",
      freshMask(now,false),freshMask(now,true),localSync(now)?1U:0U,
      wireCount.load(),benchFault.load(),startupLastError,startupRx);
#if JOIN_STATS
  Serial.printf("radio_diag=%u other_rx=%u\n",observing.load()?1U:0U,otherRx.load());
  for (unsigned i=0;i<Roles;++i) if (i!=role) {
    const uint8_t *a=observedMac[i];
    Serial.printf("link=%s dst=%02x:%02x:%02x:%02x:%02x:%02x tx=%u ack=%u fail=%u raw=%u valid=%u\n",
        names[i],a[0],a[1],a[2],a[3],a[4],a[5],attempts[i],macOK[i].load(),
        macFail[i].load(),rawRx[i].load(),validRx[i]);
  }
#endif
}

void startupSend(unsigned dest, StartupOp op, bool ready) {
  uint8_t p[StartupBytes]={StartupMagic,static_cast<uint8_t>(op),role,static_cast<uint8_t>(dest)};
  for (unsigned i=0;i<Roles;++i) blPut32(p+4+4*i,i==role?ticket:peerTicket[i]);
  p[16]=ready?1:0;
  p[17]=bridging.load()?1:0;
#if WIFI_BURST
  p[18]=SyncVersion;
  p[19]=role==0?boardProfile.load():sessionProfile;
#endif
#if JOIN_STATS
  ++attempts[dest];
#endif
  startupLastError=submitFrame(dest,p,sizeof(p));
}

void startAutomaticBridge(uint32_t session) {
  char id[9];
  snprintf(id,sizeof(id),"%08lx",(unsigned long)session);
  startBench(id,false);
}

void startupInput(const Datagram &packet) {
  if (!automatic || benchFault.load() || packet.size!=StartupBytes) return;
  const uint8_t *p=packet.bytes;
  const unsigned src=p[2],op=p[1];
  if (src>=Roles || src==role || p[3]!=role || !paired[src] ||
      memcmp(packet.mac,peers[src].mac,6) || op<Hello || op>Online) return;
#if WIFI_BURST
  if (p[18]!=SyncVersion) return;
#endif
  const uint32_t remote=bl32(p+4+4*src), now=micros();
  if (!remote) return;
  const unsigned third=3-role-src;
  ++startupRx;
#if JOIN_STATS
  ++validRx[src];
#endif
  if (op==Hello) {
    // G may lose power or a participant may reboot halfway through Commit.
    // An idle participant can repeat discovery without restarting its SPI.
    // Once application traffic has crossed either direction, never rebind.
    if (bridging.load()) {
      if (role==0 || p[17] || accepted || sentPackets || !spiOnline.load()) return;
      peerTicket[src]=remote;
      startupSend(src,Hello,true);
      return;
    }
    if (remote!=peerTicket[src]) {
      peerTicket[src]=remote;
      stable=committing=false;
      for (unsigned i=0;i<Roles;++i) prepared[i]=online[i]=false;
    }
    heardAt[src]=now;
    echoed[src]=bl32(p+4+4*role)==ticket;
    prepared[src]=echoed[src] && p[16]==1 && peerTicket[third] &&
                  bl32(p+4+4*third)==peerTicket[third];
    confirmedAt[src]=now;
    return;
  }
  if (!peerTicket[third] || remote!=peerTicket[src] || bl32(p+4+4*role)!=ticket ||
      bl32(p+4+4*third)!=peerTicket[third]) return;
  if (op==Commit && src==0 && role!=0) {
#if WIFI_BURST
    if (p[19]!=1 && p[19]!=2) return;
    if (!bridging.load() || (!accepted && !sentPackets)) sessionProfile=p[19];
    if (sessionProfile!=p[19]) return;
#endif
    if (!bridging.load() && localSync(now) && echoed[0]) startAutomaticBridge(remote);
    if (bridging.load() && !accepted && !sentPackets) runId=remote;
    unsigned cells=spiCells.load();
    if (bridging.load() && runId==remote && spiOnline.load() &&
        (cells!=lastReportedCells
#if IP570_FOUR_CHIP
         || !accepted
#endif
        )) {
      lastReportedCells=cells;
      startupSend(0,Online,true);
    }
  } else if (op==Online && role==0 && committing && !bridging.load()) {
#if WIFI_BURST
    if (p[19]!=boardProfile.load() || !p[19]) return;
#endif
    online[src]=true;
    readyAt[src]=now;
  }
}

void startupPoll() {
  if (!automatic || bridging.load() || benchFault.load()) return;
  const uint32_t now=micros();
  if (now-lastStartup<nextStartup) return;
  lastStartup=now;
  // One short encrypted unicast per tick. Offset peers and retries to avoid
  // repeated bursts on a shared channel, even with identical power-on times.
  nextStartup=55000U+role*7000U+((ticket^now)%13001U);
  const bool sync=localSync(now);
  const bool ready=sync && freshMask(now,true)==(7U^(1U<<role));
  for (unsigned i=0;i<Roles;++i) {
    if (now-readyAt[i]>=FreshUs) online[i]=false;
    if (now-confirmedAt[i]>=FreshUs) prepared[i]=false;
    if (now-heardAt[i]>=FreshUs) echoed[i]=false;
  }
  if (role==0) {
    if (!committing) {
      if (!ready || !prepared[1] || !prepared[2]) stable=false;
      else if (!stable) { stable=true; stableSince=now; }
      else if (now-stableSince>=550000U) committing=true;
    }
    if (committing && online[1] && online[2] && sync) {
#if WIFI_BURST
      sessionProfile=boardProfile.load();
      if (sessionProfile!=1 && sessionProfile!=2) return;
#endif
      startAutomaticBridge(ticket);
      return;
    }
  }
  nextDest=(nextDest+1)%Roles;
  if (nextDest==role) nextDest=(nextDest+1)%Roles;
  // Retain discovery during Commit, including after a prolonged packet loss.
  bool commit=committing && ((commitTurn++ & 3U)<2U);
  startupSend(nextDest,commit?Commit:Hello,ready);
}
