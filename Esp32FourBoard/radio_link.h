#ifndef ESP32_FOURBOARD_RADIO_LINK_H
#define ESP32_FOURBOARD_RADIO_LINK_H
#include <stdint.h>
#include <stddef.h>
#include "fc_link.h"

void RadioLink_Begin(unsigned expected_role, uint32_t wire_profile);
bool RadioLink_StartTask(void);
void RadioLink_PollCli(void);
void RadioLink_GetStats(FcRadioStats *out);
void RadioLink_ResetStats(void);
unsigned RadioLink_Role(void);
bool RadioLink_PairedReady(void);
#endif
