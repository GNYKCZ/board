#pragma once
#include <stdint.h>
#include <stddef.h>

void RadioProbeBegin();
void RadioProbePoll();
bool RadioBridgeSpi(uint8_t *tx,const uint8_t *rx,size_t bits);
void RadioBridgeSpiFailed();
