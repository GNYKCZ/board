#ifndef PEER_EXPORT_H
#define PEER_EXPORT_H
void PeerExport_Init(void);
void PeerExport_Poll(void);
#if LIVE52_INVENTORY_TRACE
void PeerExport_Enable(void);
int PeerExport_InventoryPoll(void);
#endif
#endif
