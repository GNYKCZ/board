#ifndef GATEWAY_PEER_MODEL_H
#define GATEWAY_PEER_MODEL_H
#include <stdint.h>
#include <stddef.h>
void Peers_Init(void);
void Peers_P1Write(const uint8_t *data, size_t length);
int Peers_P1Read(uint8_t *out, size_t length);
void Peers_P2Write(const uint8_t *data, size_t length);
int Peers_P2Read(uint8_t *out, size_t length);
unsigned Peers_Compared(void);
unsigned Peers_PassDisplayed(void);
#endif
