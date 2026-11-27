#ifndef INVENTORY_TRACE_H
#define INVENTORY_TRACE_H

#include <stdint.h>

#if LIVE52_INVENTORY_TRACE
void InventoryTrace_Begin(uint64_t first);
void InventoryTrace_Event(char event, uint64_t step);
void InventoryTrace_End(void);
unsigned InventoryTrace_Line(char *line);
#else
#define InventoryTrace_Begin(first) ((void)0)
#define InventoryTrace_Event(event, step) ((void)0)
#define InventoryTrace_End() ((void)0)
#endif

#define INVENTORY_LINE_BYTES 28U

#endif
