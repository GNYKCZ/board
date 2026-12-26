#pragma once
#include <stdint.h>
#include <stddef.h>

void RadioProbeBegin();
#if WIFI_IRQ
bool RadioStartTask();
#endif
void RadioProbePoll();
bool RadioBridgeSpi(uint8_t *tx,const uint8_t *rx,size_t bits);
void RadioBridgeSpiFailed();
#ifndef WIFI_PRELOAD
#define WIFI_PRELOAD 0
#endif
#if WIFI_PRELOAD
bool RadioBridgePreload(uint8_t *tx);
#endif
