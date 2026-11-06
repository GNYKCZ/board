#ifndef GATEWAY_MATERIAL_TYPES_H
#define GATEWAY_MATERIAL_TYPES_H
#include "field.h"
#define SC_ROWS 5U
#define SC_STATE 4U
#define SC_INPUT 2U
#define SC_INNER (SC_STATE + SC_INPUT)
typedef struct {
    FieldElement w[SC_ROWS];
    FieldElement masks[SC_STATE][2];
} RuntimeCorrection;
#endif
