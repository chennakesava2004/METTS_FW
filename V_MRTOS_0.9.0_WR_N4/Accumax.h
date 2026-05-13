#ifndef ACCUMAX_H
#define ACCUMAX_H

#include <Arduino.h>
#include <ModbusMaster.h>
#include "handleRS485.h"

typedef struct WTMamax_s
{
  char* name;
  uint16_t address;
  DataType type;
} WTMamax_t;


extern WTMamax_t Accumax_register_details[MAX_AMAX_REGISTERS];

extern volatile float* wtm_amax_value;

void readWTMAMAX();

#endif