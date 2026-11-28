#ifndef SMARTCAR_INFRARED_H
#define SMARTCAR_INFRARED_H
#include "config.h"

typedef enum { IR_NORMAL, IR_LOST, IR_ALL_BLACK, IR_MULTIPLE, IR_FAULT } IrState;
typedef struct {
    uint8_t raw, black;
    float error;
    uint16_t turn_mv;
    IrState state;
    bool turn_valid;
} IrReading;

void Infrared_Init(const CarConfig *config);
void Infrared_Update(uint32_t now_ms);
const IrReading *Infrared_Read(void);
/* raw 以物理通道为位序。返回按车头从左到右整理的黑线位与无量纲偏差。 */
IrReading Infrared_Decode(uint8_t raw, const CarConfig *config);
const char *Infrared_StateName(IrState state);
#endif
