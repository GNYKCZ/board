#ifndef GATEWAY_MATERIAL_TYPES_H
#define GATEWAY_MATERIAL_TYPES_H
#include "field.h"
#include "../../Common/control_dimensions.h"
typedef struct {
    FieldElement w[SC_ROWS];
    FieldElement masks[SC_STATE][2];
} RuntimeCorrection;
#endif
