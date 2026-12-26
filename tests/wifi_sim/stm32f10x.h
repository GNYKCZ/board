#ifndef WIFI_SIM_STM32F10X_H
#define WIFI_SIM_STM32F10X_H

#include <stdint.h>

struct MockBkp { unsigned DR2, DR3; };
extern struct MockBkp mock_bkp;
#define BKP (&mock_bkp)

#endif
