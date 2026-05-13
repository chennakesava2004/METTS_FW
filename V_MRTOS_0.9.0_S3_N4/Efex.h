#ifndef EFEX_H
#define EFEX_H

#include <Arduino.h>
#include <ModbusMaster.h>
#include "handleRS485.h"

typedef struct WTMefex_s
{
  char* name;
  uint16_t address;
  DataType type;
} WTMefex_t;


extern WTMefex_t Efex_register_details[MAX_EFEX_REGISTERS];

extern volatile float* wtm_efex_value;

void readWTMEFEX();

#endif